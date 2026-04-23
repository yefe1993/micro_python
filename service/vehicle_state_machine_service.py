import utime

from usr.service.event_mesh import subscribe, publish_async
from usr.utils.logger import log_info, log_warn
from usr.service.cycle_log_service import record_vehicle_event


class VehicleStateMachineService:
    """
    车辆业务状态机（面向上层业务）：
    - 输入：Vehicle/MotionChanged（来自 IMU 运动服务）
    - 输出：VehicleState/Changed、Vehicle/StateChanged
    - 查询：VehicleState/Get、VehicleState/GetSnapshot
    """

    STATE_UNKNOWN = "unknown"
    STATE_STOPPED = "stopped"
    STATE_PARKED = "parked"
    STATE_DRIVING = "driving"

    DEFAULT_CONFIG = {
        # moving 事件连续达到阈值后进入 driving
        "moving_confirm_events": 2,
        # stationary 事件连续达到阈值后进入 stopped/parked 路径（与长 stationary_confirm_ms 配合时建议 1）
        "stationary_confirm_events": 1,
        # 状态最小驻留时间，避免抖动频繁切换（毫秒）
        "min_state_hold_ms": 1500,
        # stopped -> parked 的最短持续时长（毫秒），用于规避红绿灯临停误判。
        # 0 表示不启用该时间门槛。
        "stop_to_parked_delay_ms": 180000,
        # 兼容旧键（不推荐直接使用）
        "parked_enter_delay_ms": 180000,
        # 超过该时长未收到运动事件，状态退化为 unknown（0=禁用）
        "stale_timeout_ms": 0,
        # stopped/parked -> driving 的预确认窗口（毫秒）：
        # moving 达标后先等待该窗口，窗口内若回到 stationary 则取消进入 driving。
        "driving_enter_grace_ms": 15000,
    }

    def __init__(self, config=None):
        self.cfg = dict(self.DEFAULT_CONFIG)
        if isinstance(config, dict):
            self.cfg.update(config)
            if (
                "stop_to_parked_delay_ms" not in config
                and "parked_enter_delay_ms" in config
            ):
                self.cfg["stop_to_parked_delay_ms"] = config.get(
                    "parked_enter_delay_ms"
                )

        self._state = self.STATE_UNKNOWN
        self._last_change_ms = utime.ticks_ms()
        self._last_motion_event_ms = 0
        self._last_motion_payload = None

        self._moving_streak = 0
        self._stationary_streak = 0
        self._stationary_since_ms = 0
        self._stopped_since_ms = 0
        self._driving_candidate_since_ms = 0

        subscribe("Vehicle/MotionChanged", self._on_motion_changed)
        subscribe("Motion/Changed", self._on_motion_changed)
        subscribe("VehicleState/Get", self._on_get_state)
        subscribe("VehicleState/GetSnapshot", self._on_get_snapshot)
        subscribe("VehicleState/SetConfig", self._on_set_config)
        subscribe("VehicleState/Reset", self._on_reset)

    @staticmethod
    def _safe_int(v, default_v):
        try:
            return int(v)
        except Exception:
            return int(default_v)

    def _publish_changed(self, old_state, new_state, reason):
        payload = {
            "old_state": old_state,
            "new_state": new_state,
            "reason": reason,
            "ts_ms": self._last_change_ms,
            "motion": self._last_motion_payload,
        }
        publish_async("VehicleState/Changed", payload)
        publish_async("Vehicle/StateChanged", payload)
        if new_state in (self.STATE_DRIVING, self.STATE_STOPPED, self.STATE_PARKED):
            state_label = "stop" if new_state == self.STATE_STOPPED else new_state
            try:
                record_vehicle_event(
                    "vehicle_state",
                    {
                        "state": state_label,
                        "old_state": old_state,
                        "new_state": new_state,
                        "reason": reason,
                        "ts_ms": self._last_change_ms,
                    },
                )
            except Exception:
                pass
        log_info("[VehicleState] {} -> {} ({})".format(old_state, new_state, reason))

    def _set_state(self, new_state, reason):
        if new_state == self._state:
            return False
        now = utime.ticks_ms()
        min_hold_ms = self._safe_int(self.cfg.get("min_state_hold_ms", 1500), 1500)
        if utime.ticks_diff(now, self._last_change_ms) < min_hold_ms:
            return False
        old_state = self._state
        self._state = new_state
        self._last_change_ms = now
        self._publish_changed(old_state, new_state, reason)
        return True

    def _clear_driving_candidate(self):
        self._driving_candidate_since_ms = 0

    def _arm_or_commit_driving_candidate(self):
        grace_ms = self._safe_int(self.cfg.get("driving_enter_grace_ms", 3000), 3000)
        if self._state not in (self.STATE_STOPPED, self.STATE_PARKED) or grace_ms <= 0:
            self._clear_driving_candidate()
            self._set_state(self.STATE_DRIVING, "motion_moving")
            return

        now = utime.ticks_ms()
        if self._driving_candidate_since_ms <= 0:
            self._driving_candidate_since_ms = now
            log_info(
                "[VehicleState] driving candidate armed (state={}, grace={}ms)".format(
                    self._state, grace_ms
                )
            )
            return

        if utime.ticks_diff(now, self._driving_candidate_since_ms) < grace_ms:
            return

        if self._set_state(self.STATE_DRIVING, "motion_moving_grace_passed"):
            self._clear_driving_candidate()

    def _update_driving_candidate_if_due(self):
        if self._driving_candidate_since_ms <= 0:
            return
        self._arm_or_commit_driving_candidate()

    def _consume_motion_state(self, motion_state):
        if motion_state == "moving":
            self._moving_streak += 1
            self._stationary_streak = 0
            self._stationary_since_ms = 0
            self._stopped_since_ms = 0
            need = self._safe_int(self.cfg.get("moving_confirm_events", 1), 1)
            if self._moving_streak >= max(1, need):
                self._moving_streak = 0
                self._arm_or_commit_driving_candidate()
            return

        if motion_state == "stationary":
            now = utime.ticks_ms()
            if self._driving_candidate_since_ms > 0:
                self._clear_driving_candidate()
                log_info("[VehicleState] driving candidate cancelled by stationary")
            if self._stationary_since_ms <= 0:
                self._stationary_since_ms = now
            self._stationary_streak += 1
            self._moving_streak = 0
            need = self._safe_int(self.cfg.get("stationary_confirm_events", 1), 1)
            if self._stationary_streak >= max(1, need):
                stop_to_parked_delay_ms = self._safe_int(
                    self.cfg.get("stop_to_parked_delay_ms", 180000), 180000
                )
                self._stationary_streak = 0

                # driving/unknown 在确认静止后先进入 stopped
                if self._state in (self.STATE_DRIVING, self.STATE_UNKNOWN):
                    if self._set_state(self.STATE_STOPPED, "motion_stationary"):
                        self._stopped_since_ms = now
                    elif self._state == self.STATE_STOPPED and self._stopped_since_ms <= 0:
                        self._stopped_since_ms = now
                    return

                # stopped 持续达到门槛后进入 parked
                if self._state == self.STATE_STOPPED:
                    if self._stopped_since_ms <= 0:
                        self._stopped_since_ms = now
                        return
                    if stop_to_parked_delay_ms <= 0:
                        self._set_state(self.STATE_PARKED, "stop_to_parked")
                        return
                    if (
                        utime.ticks_diff(now, self._stopped_since_ms)
                        >= stop_to_parked_delay_ms
                    ):
                        self._set_state(self.STATE_PARKED, "stop_to_parked")
            return

        if motion_state == "fault":
            self._moving_streak = 0
            self._stationary_streak = 0
            self._stationary_since_ms = 0
            self._stopped_since_ms = 0
            self._clear_driving_candidate()
            self._set_state(self.STATE_UNKNOWN, "motion_fault")
            return

        # unknown 或其他值：仅清 streak，不强制迁移
        self._moving_streak = 0
        self._stationary_streak = 0
        self._stationary_since_ms = 0
        self._stopped_since_ms = 0
        self._clear_driving_candidate()

    def _on_motion_changed(self, topic, msg):
        if not isinstance(msg, dict):
            return False
        motion_state = msg.get("new_state")
        self._last_motion_event_ms = utime.ticks_ms()
        self._last_motion_payload = msg
        self._consume_motion_state(motion_state)
        return True

    def run_cycle(self):
        self._update_driving_candidate_if_due()

        # stopped 持续超过门槛后自动进入 parked
        if self._state == self.STATE_STOPPED and self._stopped_since_ms > 0:
            now = utime.ticks_ms()
            stop_to_parked_delay_ms = self._safe_int(
                self.cfg.get("stop_to_parked_delay_ms", 180000), 180000
            )
            if (
                stop_to_parked_delay_ms <= 0
                or utime.ticks_diff(now, self._stopped_since_ms) >= stop_to_parked_delay_ms
            ):
                self._set_state(self.STATE_PARKED, "stop_to_parked_timeout")

        stale_timeout_ms = self._safe_int(self.cfg.get("stale_timeout_ms", 0), 0)
        if stale_timeout_ms <= 0:
            return
        if self._last_motion_event_ms <= 0:
            return
        now = utime.ticks_ms()
        if utime.ticks_diff(now, self._last_motion_event_ms) >= stale_timeout_ms:
            self._last_motion_event_ms = now
            self._moving_streak = 0
            self._stationary_streak = 0
            self._stationary_since_ms = 0
            self._stopped_since_ms = 0
            self._clear_driving_candidate()
            self._set_state(self.STATE_UNKNOWN, "motion_stale_timeout")

    def get_snapshot(self):
        return {
            "state": self._state,
            "last_change_ms": self._last_change_ms,
            "last_motion_event_ms": self._last_motion_event_ms,
            "moving_streak": self._moving_streak,
            "stationary_streak": self._stationary_streak,
            "stationary_since_ms": self._stationary_since_ms,
            "stopped_since_ms": self._stopped_since_ms,
            "driving_candidate_since_ms": self._driving_candidate_since_ms,
            "last_motion_payload": self._last_motion_payload,
            "config": {
                "moving_confirm_events": self.cfg.get("moving_confirm_events"),
                "stationary_confirm_events": self.cfg.get("stationary_confirm_events"),
                "min_state_hold_ms": self.cfg.get("min_state_hold_ms"),
                "stop_to_parked_delay_ms": self.cfg.get("stop_to_parked_delay_ms"),
                "parked_enter_delay_ms": self.cfg.get("parked_enter_delay_ms"),
                "stale_timeout_ms": self.cfg.get("stale_timeout_ms"),
                "driving_enter_grace_ms": self.cfg.get("driving_enter_grace_ms"),
            },
        }

    def _on_get_state(self, topic, msg):
        return self._state

    def _on_get_snapshot(self, topic, msg):
        return self.get_snapshot()

    def _on_set_config(self, topic, msg):
        if not isinstance(msg, dict):
            return False
        self.cfg.update(msg)
        return True

    def _on_reset(self, topic, msg):
        self._state = self.STATE_UNKNOWN
        self._last_change_ms = utime.ticks_ms()
        self._last_motion_event_ms = 0
        self._last_motion_payload = None
        self._moving_streak = 0
        self._stationary_streak = 0
        self._stationary_since_ms = 0
        self._stopped_since_ms = 0
        self._clear_driving_candidate()
        return True
