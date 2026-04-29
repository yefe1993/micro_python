import utime

from service.event_mesh import publish_sync
from service.device_info import get_device_id
from service.imu_motion_service import ImuMotionService
from service.motion_feature_fusion_service import MotionFeatureFusionService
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
                # 纯 IMU 判定优先提高 moving 召回，避免长时间停在 stopped/parked
                "moving_confirm_ms": 80,
                # 加快 moving->stationary 回落，降低误判 driving 后的 GNSS 额外功耗时长
                "stationary_confirm_ms": 6000,
                "debounce_ms": 180,
                # 保持较保守的 ANY_MOTION 门槛，优先控制误报
                "any_threshold": 0x10,
                "enable_health_check_poll": True,
                "health_check_interval_ms": 1200,
                "degraded_poll_interval_ms": 200,
                "harsh_lin_mag_threshold_mps2": 16.0,
                "harsh_burst_samples": 8,
                "harsh_sample_gap_ms": 4,
                "harsh_gravity_alpha": 0.96,
                "harsh_cooldown_ms": 2500,
                "harsh_rearm_quiet_mps2": 2.0,
                "impact_lin_mag_threshold_mps2": 28.0,
                "impact_burst_samples": 8,
                "impact_sample_gap_ms": 3,
                "impact_gravity_alpha": 0.96,
                "impact_cooldown_ms": 2000,
                "impact_rearm_quiet_mps2": 2.5,
                "minor_lin_mag_threshold_mps2": 4.8,
                "minor_burst_samples": 8,
                "minor_sample_gap_ms": 6,
                "minor_cooldown_ms": 6000,
                "minor_rearm_quiet_mps2": 1.5,
            }
        )
        self.vehicle_state_service = VehicleStateMachineService(
            config={
                "moving_confirm_events": 1,
                # 缩短状态最小驻留，降低 stop->driving 切换阻塞
                "min_state_hold_ms": 600,
                # 保守进入 driving，优先避免误开 GNSS
                "driving_enter_grace_ms": 15000,
            }
        )
        # 新方案先以观测模式运行，不直接接管现有状态机
        self.feature_motion_service = MotionFeatureFusionService(
            config={
                "enabled": True,
                "observe_only": True,
            }
        )
        self._motion_enabled_by_mode = None
        # 自适应主循环休眠建议：运动/事件窗口提频，其他时段降频省电
        self._loop_sleep_cfg = {
            "base_sleep_ms": 500,
            "active_sleep_ms": 150,
            "event_boost_window_ms": 15000,
        }
        self._boost_until_ms = None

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

    @staticmethod
    def _is_recent_tick(now_ms, ts_ms, window_ms):
        if ts_ms is None:
            return False
        try:
            return 0 <= utime.ticks_diff(now_ms, int(ts_ms)) <= int(window_ms)
        except Exception:
            return False

    def _update_loop_sleep_hint(self):
        now = utime.ticks_ms()
        cfg = self._loop_sleep_cfg
        win = int(cfg.get("event_boost_window_ms", 15000))
        if win < 1000:
            win = 1000

        snap = self.motion_service.get_snapshot()
        state = snap.get("state")
        # moving 状态下直接保持高频，提升 driving/harsh 检测命中率
        if state == "moving":
            self._boost_until_ms = utime.ticks_add(now, win)
            return

        # 近期发生过动力学事件，保持一段高频窗口，避免漏采连续冲击
        for k in ("impact_last_pub_ms", "harsh_last_pub_ms", "minor_last_pub_ms"):
            if self._is_recent_tick(now, snap.get(k), win):
                self._boost_until_ms = utime.ticks_add(now, win)
                return

    def get_recommended_loop_sleep_ms(self):
        cfg = self._loop_sleep_cfg
        base_ms = int(cfg.get("base_sleep_ms", 500))
        active_ms = int(cfg.get("active_sleep_ms", 150))
        if base_ms < 100:
            base_ms = 100
        if active_ms < 50:
            active_ms = 50
        if active_ms > base_ms:
            active_ms = base_ms

        now = utime.ticks_ms()
        if self._boost_until_ms is not None and utime.ticks_diff(self._boost_until_ms, now) > 0:
            return active_ms
        return base_ms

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
        try:
            self.feature_motion_service.run_cycle(self.motion_service.get_snapshot())
        except Exception:
            pass
        self.vehicle_state_service.run_cycle()
        self._update_loop_sleep_hint()
