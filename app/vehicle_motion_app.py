import utime

from service.event_mesh import publish_sync
from service.device_info import get_device_id
from service.imu_motion_service import ImuMotionService
from service.motion_feature_fusion_profile import (
    FUSION_FEATURE_CONFIG,
    FUSION_IMU_CONFIG,
    FUSION_MAIN_LOOP_TICK_MS,
)
from service.report_queue import report_queue_refresh_quality
from service.vehicle_motion_state_service import VehicleMotionStateService
from usr.utils.logger import log_info, log_warn
from usr.utils.timeutil import rtc_unix_ts
from usr.utils.cbor_min import dumps as cbor_dumps


class VehicleMotionApp:
    """
    车辆活动业务应用层：
    - 注册模式(Registration Model)下关闭运动检测
    - 非注册模式：IMU 仅中断唤醒与采样；车辆状态由 VehicleMotionStateService
      在同一周期内完成特征融合 + unknown/driving/stopped/parked（无 MotionFeature 主题绕行）。
    """

    def __init__(self, mqtt_client=None):
        self.mqtt = mqtt_client
        imu_cfg = dict(FUSION_IMU_CONFIG)
        imu_cfg["impact_telemetry_cb"] = self._on_impact_telemetry
        imu_cfg["publish_vehicle_motion_events"] = False
        imu_cfg["use_wakeup"] = True
        self.motion_service = ImuMotionService(config=imu_cfg)
        ms_cfg = dict(FUSION_FEATURE_CONFIG)
        ms_cfg["observe_only"] = False
        ms_cfg["min_state_hold_ms"] = 600
        self.motion_state = VehicleMotionStateService(config=ms_cfg)
        self._motion_enabled_by_mode = None
        _tick = int(FUSION_MAIN_LOOP_TICK_MS)
        if _tick < 100:
            _tick = 100
        self._loop_sleep_cfg = {
            "base_sleep_ms": _tick,
            "active_sleep_ms": _tick,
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

        try:
            fst = self.motion_state.get_snapshot().get("state")
        except Exception:
            fst = None
        if fst in ("driving", "maybe_moving"):
            self._boost_until_ms = utime.ticks_add(now, win)
            return

        snap = self.motion_service.get_snapshot()
        for k in ("impact_last_pub_ms", "harsh_last_pub_ms", "minor_last_pub_ms"):
            if self._is_recent_tick(now, snap.get(k), win):
                self._boost_until_ms = utime.ticks_add(now, win)
                return

    def get_recommended_loop_sleep_ms(self):
        """
        仅在事件 boost 窗口内返回较短周期；否则返回 None，交由 VehicleRuntimePolicy
        按车辆态使用默认 sleep（避免 stopped/parked 仍被 200ms hint 压扁）。
        """
        cfg = self._loop_sleep_cfg
        active_ms = int(cfg.get("active_sleep_ms", 150))
        base_ms = int(cfg.get("base_sleep_ms", 500))
        if active_ms < 50:
            active_ms = 50
        if base_ms < 100:
            base_ms = 100
        if active_ms > base_ms:
            active_ms = base_ms

        now = utime.ticks_ms()
        if self._boost_until_ms is not None and utime.ticks_diff(self._boost_until_ms, now) > 0:
            return active_ms
        return None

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
            self.motion_state.run_cycle(self.motion_service.get_snapshot())
        except Exception:
            pass
        self._update_loop_sleep_hint()
