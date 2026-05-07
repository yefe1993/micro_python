import utime

from service.event_mesh import subscribe, publish_sync
from service.mode_constants import MODE_FIND_CAR, MODE_NORMAL, MODE_POWER_SAVING
from usr.utils.logger import log_info, log_warn


class VehicleRuntimePolicyService:
    """
    车辆运行策略编排：
    - 基于 VehicleState 状态变化调整心跳间隔
    - driving 起步阶段快速触发定位
    - driving 稳态按 GNSS 速度自适应心跳
    - stopped：入口 TriggerNow（HeartbeatApp 带 GNSS），可被策略节流；周期心跳抑制直至 parked/driving
    - 策略节流：最近已有较新定位或距上次策略触定位不足冷却时间时，跳过 driving 快速触发与 stopped 入口 TriggerNow
    - parked：入口立即 TriggerNow（无定位）+ LocOnce；周期心跳普通 1h / 省电 2h，无定位
    - 寻车（find_car）模式不使用本服务的心跳覆盖，由 HeartbeatApp 使用固定短间隔
    """

    DEFAULT_CONFIG = {
        "driving_bootstrap_interval_s": 15,
        "driving_bootstrap_window_s": 25,
        "driving_speed_eval_interval_s": 5,
        "power_saving_speed_interval_scale": 2.0,
        # stopped 态仅入口触发一次带 GNSS 的心跳，周期心跳用极大间隔抑制（实际 ≤5min 即进入 parked）
        "stopped_suppress_interval_s": 86400,
        "parked_interval_normal_s": 3600,
        "parked_interval_power_saving_s": 7200,
        "parked_loc_once_timeout_s": 60,
        "parked_retry_interval_s": 60,
        "parked_loc_once_max_attempts": 2,
        "state_poll_interval_s": 10,
        "force_hot_start_on_driving_entry": True,
        # 走走停停省电：跳过短时重复的 driving Trigger / stopped TriggerNow
        "policy_throttle_enabled": True,
        "policy_loc_fresh_max_age_s": 90,
        "policy_position_cooldown_s": 45,
    }

    def __init__(self, config=None):
        self.cfg = dict(self.DEFAULT_CONFIG)
        if isinstance(config, dict):
            self.cfg.update(config)

        self._state = "unknown"
        self._last_interval_s = None
        self._driving_bootstrap_until = 0
        self._last_speed_eval_ts = 0
        self._last_state_poll_ts = 0

        self._parked_report_done = False
        self._parked_last_try_ts = 0
        self._parked_loc_once_attempts = 0
        self._parked_interval_mode_applied = None
        self._last_policy_pos_ts = None

        subscribe("VehicleState/Changed", self._on_vehicle_state_changed)
        subscribe("Vehicle/StateChanged", self._on_vehicle_state_changed)
        subscribe("VehiclePolicy/ResyncHeartbeat", self._on_resync_heartbeat)

    @staticmethod
    def _safe_int(v, default_v):
        try:
            return int(v)
        except Exception:
            return int(default_v)

    @staticmethod
    def _safe_float(v, default_v):
        try:
            return float(v)
        except Exception:
            return float(default_v)

    def _set_hb_interval(self, interval_s, reason):
        iv = self._safe_int(interval_s, 60)
        if iv < 10:
            iv = 10
        if self._last_interval_s == iv:
            return True
        ok = False
        try:
            ok = bool(publish_sync("Heartbeat/SetIntervalOverride", {"interval_s": iv}))
        except Exception:
            ok = False
        if ok:
            self._last_interval_s = iv
            log_info("[VehiclePolicy] heartbeat={}s ({})".format(iv, reason))
        return ok

    def _clear_hb_interval_override(self, reason):
        try:
            publish_sync("Heartbeat/ClearIntervalOverride", None)
            self._last_interval_s = None
            log_info("[VehiclePolicy] heartbeat override cleared ({})".format(reason))
            return True
        except Exception:
            return False

    def _parked_interval_for_mode(self, mode):
        if mode == MODE_POWER_SAVING:
            return self._safe_int(
                self.cfg.get("parked_interval_power_saving_s", 7200), 7200
            )
        return self._safe_int(self.cfg.get("parked_interval_normal_s", 3600), 3600)

    def _ensure_parked_interval_for_mode(self, mode):
        if not isinstance(mode, str):
            mode = MODE_NORMAL
        iv = self._parked_interval_for_mode(mode)
        if (
            self._parked_interval_mode_applied == mode
            and self._last_interval_s == iv
        ):
            return
        self._parked_interval_mode_applied = mode
        self._set_hb_interval(iv, "parked_periodic_mode={}".format(mode))

    def _mode_adjusted_driving_interval_s(self, base_interval_s, mode):
        iv = self._safe_int(base_interval_s, 60)
        if mode != MODE_POWER_SAVING:
            return iv
        scale = self._safe_float(
            self.cfg.get("power_saving_speed_interval_scale", 2.0), 2.0
        )
        if scale < 1.0:
            scale = 1.0
        return max(10, int(iv * scale))

    def _speed_to_interval_s(self, speed_kmh, mode=MODE_NORMAL):
        s = self._safe_float(speed_kmh, -1.0)
        if s < 0:
            return self._mode_adjusted_driving_interval_s(60, mode)
        if s < 5:
            return self._mode_adjusted_driving_interval_s(90, mode)
        if s < 20:
            return self._mode_adjusted_driving_interval_s(60, mode)
        if s < 60:
            return self._mode_adjusted_driving_interval_s(30, mode)
        return self._mode_adjusted_driving_interval_s(15, mode)

    def _read_last_gnss_speed_kmh(self):
        try:
            last = publish_sync("Positioning/GetLast", None)
        except Exception:
            return None
        if not isinstance(last, dict):
            return None
        if last.get("type") != "loc":
            return None
        data = last.get("data")
        if not isinstance(data, (list, tuple)) or len(data) < 3:
            return None
        sp = data[2]
        if not isinstance(sp, (int, float)):
            return None
        sp = float(sp)
        if sp < 0:
            sp = 0.0
        return sp

    def _read_last_loc_age_s(self):
        try:
            last = publish_sync("Positioning/GetLast", None)
        except Exception:
            return None
        if not isinstance(last, dict) or last.get("type") != "loc":
            return None
        ts = last.get("ts")
        if ts is None:
            return None
        try:
            ts = float(ts)
        except Exception:
            return None
        now = utime.time()
        age = now - ts
        return age if age >= 0 else 0.0

    def _should_skip_policy_positioning(self):
        if not bool(self.cfg.get("policy_throttle_enabled", True)):
            return False, ""

        now = utime.time()
        fresh_max = self._safe_int(
            self.cfg.get("policy_loc_fresh_max_age_s", 90), 90
        )
        if fresh_max > 0:
            age = self._read_last_loc_age_s()
            if age is not None and age <= float(fresh_max):
                return True, "loc_fresh"

        cooldown = self._safe_int(
            self.cfg.get("policy_position_cooldown_s", 45), 45
        )
        if (
            cooldown > 0
            and self._last_policy_pos_ts is not None
            and (now - self._last_policy_pos_ts) < cooldown
        ):
            return True, "cooldown"

        return False, ""

    def _note_policy_positioning_done(self):
        self._last_policy_pos_ts = utime.time()

    def _trigger_driving_fast_fix(self):
        skip, reason = self._should_skip_policy_positioning()
        if skip:
            log_info("[VehiclePolicy] driving fast fix skipped ({})".format(reason))
            return
        if bool(self.cfg.get("force_hot_start_on_driving_entry", True)):
            try:
                publish_sync("GNSS/SetStartupOverride", "HOT")
            except Exception:
                pass
        try:
            publish_sync("Positioning/Trigger", True)
        except Exception as e:
            log_warn("[VehiclePolicy] trigger driving fix failed: {}".format(e))
            return
        self._note_policy_positioning_done()

    def _try_report_parked_loc_once(self):
        if self._parked_report_done:
            return True
        max_attempts = self._safe_int(
            self.cfg.get("parked_loc_once_max_attempts", 2), 2
        )
        if max_attempts < 1:
            max_attempts = 1
        if self._parked_loc_once_attempts >= max_attempts:
            self._parked_report_done = True
            log_warn(
                "[VehiclePolicy] parked loc_once retry exhausted (attempts={})".format(
                    self._parked_loc_once_attempts
                )
            )
            return False
        now = utime.time()
        retry_s = self._safe_int(self.cfg.get("parked_retry_interval_s", 60), 60)
        if self._parked_last_try_ts and (now - self._parked_last_try_ts) < retry_s:
            return False
        self._parked_last_try_ts = now
        self._parked_loc_once_attempts += 1

        timeout_s = self._safe_int(self.cfg.get("parked_loc_once_timeout_s", 60), 60)
        ok = False
        try:
            ok = bool(publish_sync("Positioning/LocOnce", {"timeout_s": timeout_s}))
        except Exception:
            ok = False
        if ok:
            self._parked_report_done = True
            log_info(
                "[VehiclePolicy] parked loc_once started (attempt {}/{})".format(
                    self._parked_loc_once_attempts, max_attempts
                )
            )
            return True

        # 定位启动失败时确保关星，避免 parked 状态下 GNSS 长时间常开
        try:
            publish_sync("gnssEnable", False)
        except Exception:
            pass
        if self._parked_loc_once_attempts >= max_attempts:
            self._parked_report_done = True
            log_warn(
                "[VehiclePolicy] parked loc_once failed, retry exhausted ({}/{}), GNSS forced off".format(
                    self._parked_loc_once_attempts, max_attempts
                )
            )
        else:
            log_warn(
                "[VehiclePolicy] parked loc_once failed, will retry ({}/{}), GNSS forced off".format(
                    self._parked_loc_once_attempts, max_attempts
                )
            )
        return False

    def _on_resync_heartbeat(self, topic, msg):
        """离开寻宠等场景后，按当前车辆状态重新应用心跳间隔。"""
        self._last_interval_s = None
        prev = self._state
        try:
            cur = publish_sync("VehicleState/Get", None)
        except Exception:
            cur = None
        if not isinstance(cur, str):
            cur = prev
        self._state = None
        self._apply_state_transition("_exit_find_car_", cur)
        return True

    def _on_vehicle_state_changed(self, topic, msg):
        if not isinstance(msg, dict):
            return False
        new_state = msg.get("new_state")
        old_state = msg.get("old_state")
        if not isinstance(new_state, str):
            return False
        if not isinstance(old_state, str):
            old_state = self._state
        self._apply_state_transition(old_state, new_state)
        return True

    def _apply_state_transition(self, old_state, new_state):
        # 幂等保护：同一目标状态的重复事件（例如双 topic 广播）直接忽略，
        # 避免 parked 等状态重复触发 loc_once。
        if new_state == self._state:
            return
        self._state = new_state
        now = utime.time()

        if new_state == "driving":
            self._parked_report_done = False
            self._parked_last_try_ts = 0
            self._parked_loc_once_attempts = 0
            self._parked_interval_mode_applied = None
            win_s = self._safe_int(self.cfg.get("driving_bootstrap_window_s", 25), 25)
            self._driving_bootstrap_until = now + max(5, win_s)
            self._set_hb_interval(
                self.cfg.get("driving_bootstrap_interval_s", 15),
                "driving_bootstrap",
            )
            self._trigger_driving_fast_fix()
            return

        self._driving_bootstrap_until = 0
        if new_state == "stopped":
            suppress = self._safe_int(
                self.cfg.get("stopped_suppress_interval_s", 86400), 86400
            )
            self._set_hb_interval(suppress, "stopped_suppress_until_parked_or_driving")
            skip, reason = self._should_skip_policy_positioning()
            if not skip:
                try:
                    publish_sync(
                        "Heartbeat/TriggerNow", {"reason": "stopped_entry"}
                    )
                except Exception:
                    pass
                else:
                    self._note_policy_positioning_done()
            else:
                log_info(
                    "[VehiclePolicy] stopped_entry TriggerNow skipped ({})".format(
                        reason
                    )
                )
            return

        if new_state == "parked":
            if old_state != "parked":
                self._parked_report_done = False
                self._parked_last_try_ts = 0
                self._parked_loc_once_attempts = 0
            try:
                mode_now = publish_sync("System/GetMode")
            except Exception:
                mode_now = None
            if not isinstance(mode_now, str):
                mode_now = MODE_NORMAL
            iv = self._parked_interval_for_mode(mode_now)
            self._parked_interval_mode_applied = mode_now
            self._set_hb_interval(iv, "parked_periodic_mode={}".format(mode_now))
            try:
                publish_sync("Heartbeat/TriggerNow", {"reason": "parked_entry"})
            except Exception:
                pass
            self._try_report_parked_loc_once()
            return

        # unknown 等状态下回退到 HeartbeatApp 默认模式间隔
        self._parked_interval_mode_applied = None
        self._clear_hb_interval_override("state={}".format(new_state))

    def _poll_vehicle_state_if_due(self):
        now = utime.time()
        poll_s = self._safe_int(self.cfg.get("state_poll_interval_s", 10), 10)
        if self._last_state_poll_ts and (now - self._last_state_poll_ts) < poll_s:
            return
        self._last_state_poll_ts = now
        try:
            cur = publish_sync("VehicleState/Get", None)
        except Exception:
            cur = None
        if isinstance(cur, str) and cur != self._state:
            self._apply_state_transition(self._state, cur)

    def _update_driving_interval_by_speed_if_due(self, mode):
        now = utime.time()
        eval_s = self._safe_int(
            self.cfg.get("driving_speed_eval_interval_s", 5), 5
        )
        if self._last_speed_eval_ts and (now - self._last_speed_eval_ts) < eval_s:
            return
        self._last_speed_eval_ts = now

        if self._driving_bootstrap_until and now < self._driving_bootstrap_until:
            self._set_hb_interval(
                self.cfg.get("driving_bootstrap_interval_s", 15),
                "driving_bootstrap_window",
            )
            return

        speed = self._read_last_gnss_speed_kmh()
        iv = self._speed_to_interval_s(speed, mode=mode)
        if speed is None:
            self._set_hb_interval(iv, "driving_speed_unknown_mode={}".format(mode))
        else:
            self._set_hb_interval(
                iv, "driving_speed_{:.1f}_mode={}".format(speed, mode)
            )

    def run_cycle(self):
        try:
            mode = publish_sync("System/GetMode")
        except Exception:
            mode = None
        if mode == MODE_FIND_CAR:
            if self._last_interval_s is not None:
                self._clear_hb_interval_override("find_car")
                self._last_interval_s = None
            return

        self._poll_vehicle_state_if_due()
        if self._state == "driving":
            self._update_driving_interval_by_speed_if_due(mode)
            return
        if self._state == "parked":
            self._ensure_parked_interval_for_mode(mode)
            if not self._parked_report_done:
                self._try_report_parked_loc_once()
            return
