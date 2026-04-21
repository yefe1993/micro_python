from service.event_mesh import publish_sync
from service.device_info import get_device_id
from service.imu_motion_service import ImuMotionService
from service.report_queue import report_queue_refresh_quality
from service.vehicle_state_machine_service import VehicleStateMachineService
from usr.utils.logger import log_info, log_warn
from usr.utils.timeutil import rtc_unix_ts
from usr.utils.cbor_min import dumps as cbor_dumps


class VehicleMotionApp:
    """
    车辆活动业务应用层：
    - 对齐 PositioningApp 的应用层组织方式
    - 注册模式(Registration Model)下关闭运动检测
    - 非注册模式下开启并运行运动检测与车辆状态机
    """

    def __init__(self, mqtt_client=None):
        self.mqtt = mqtt_client
        self.motion_service = ImuMotionService(
            config={
                "impact_telemetry_cb": self._on_impact_telemetry,
                # Tune event gating so >50 m/s2 spikes are more likely
                # to surface as impact instead of being masked by cooldown/rearm.
                "harsh_lin_mag_threshold_mps2": 30.0,
                "harsh_burst_samples": 10,
                "harsh_sample_gap_ms": 4,
                "harsh_gravity_alpha": 0.96,
                "harsh_cooldown_ms": 4000,
                "harsh_rearm_quiet_mps2": 2.0,
                "impact_lin_mag_threshold_mps2": 48.0,
                "impact_burst_samples": 10,
                "impact_sample_gap_ms": 3,
                "impact_gravity_alpha": 0.96,
                "impact_cooldown_ms": 2500,
                "impact_rearm_quiet_mps2": 2.5,
            }
        )
        self.vehicle_state_service = VehicleStateMachineService()
        self._motion_enabled_by_mode = None

    def _on_impact_telemetry(self, event_payload):
        if not self.mqtt or not isinstance(event_payload, dict):
            return
        try:
            lin_mag = event_payload.get("lin_mag_mps2")
            if lin_mag is not None:
                lin_mag = round(float(lin_mag), 2)
            d = {
                "device_id": get_device_id(),
                "kind": event_payload.get("kind", "impact_collision"),
                "lin_mag_mps2": lin_mag,
                "imu_state": event_payload.get("state"),
            }
            payload = {"t": "impact", "d": d, "ts": rtc_unix_ts()}
            report_queue_refresh_quality(self.mqtt)
            self.mqtt.publish_telemetry(cbor_dumps(payload))
            log_info("[VehicleMotionApp] Impact hint published (MQTT data)")
        except Exception as e:
            log_warn("[VehicleMotionApp] Impact telemetry failed:", e)

    def _should_enable_motion(self):
        try:
            cur_mode = publish_sync("System/GetMode", None)
        except Exception:
            cur_mode = None
        return cur_mode != "Registration Model", cur_mode

    def run_cycle(self):
        should_enable_motion, cur_mode = self._should_enable_motion()
        if (
            self._motion_enabled_by_mode is None
            or self._motion_enabled_by_mode != should_enable_motion
        ):
            try:
                publish_sync("Motion/SetConfig", {"enabled": should_enable_motion})
            except Exception:
                pass
            self._motion_enabled_by_mode = should_enable_motion
            log_info(
                "[VehicleMotionApp] Motion detect {} by mode={}".format(
                    "enabled" if should_enable_motion else "disabled", cur_mode
                )
            )

        if not should_enable_motion:
            return
        self.motion_service.run_cycle()
        self.vehicle_state_service.run_cycle()
