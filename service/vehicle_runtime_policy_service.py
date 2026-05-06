import utime

from service.event_mesh import subscribe, publish_sync
from service.mode_constants import (
    MODE_FIND_CAR,
    MODE_NORMAL,
    MODE_POWER_SAVING,
    MODE_REGISTRATION, # ⭐
)
from usr.utils.logger import log_info, log_warn


class VehicleRuntimePolicyService:
    """
    车辆运行策略编排：
    - 基于 VehicleState 状态变化调整心跳间隔
    - driving 起步阶段快速触发定位
    - driving 稳态按 GNSS 速度自适应心跳
    - parked 后上报一次停车定位并拉长心跳
    - 寻车（find_car）模式不使用本服务的心跳覆盖，由 HeartbeatApp 使用固定短间隔
    """

    DEFAULT_CONFIG = {
        "driving_bootstrap_interval_s": 15,
        "driving_bootstrap_window_s": 25,
        "driving_speed_eval_interval_s": 5,
        "power_saving_speed_interval_scale": 2.0,
        "stopped_interval_s": 120,
        "parked_interval_s": 300,
        "parked_loc_once_timeout_s": 60,
        "parked_retry_interval_s": 60,
        "state_poll_interval_s": 10,
        "force_hot_start_on_driving_entry": True,
        # 主循环 utime.sleep_ms：由策略统一下发（运动层可通过 motion_hint_ms 请求更快采样）
        "loop_sleep_min_ms": 50,
        "loop_sleep_max_ms": 30000,
        "loop_sleep_registration_ms": 2000,
        "loop_sleep_parked_ms": 2000,
        "loop_sleep_stopped_ms": 800,
        "loop_sleep_driving_ms": 500,
        "loop_sleep_unknown_ms": 500,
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

    def _trigger_driving_fast_fix(self):
        if bool(self.cfg.get("force_hot_start_on_driving_entry", True)):
            try:
                publish_sync("GNSS/SetStartupOverride", "HOT")
            except Exception:
                pass
        try:
            publish_sync("Positioning/Trigger", True)
        except Exception as e:
            log_warn("[VehiclePolicy] trigger driving fix failed: {}".format(e))

    def _try_report_parked_loc_once(self):
        if self._parked_report_done:
            return True
        now = utime.time()
        retry_s = self._safe_int(self.cfg.get("parked_retry_interval_s", 60), 60)
        if self._parked_last_try_ts and (now - self._parked_last_try_ts) < retry_s:
            return False
        self._parked_last_try_ts = now

        timeout_s = self._safe_int(self.cfg.get("parked_loc_once_timeout_s", 60), 60)
        ok = False
        try:
            ok = bool(publish_sync("Positioning/LocOnce", {"timeout_s": timeout_s}))
        except Exception:
            ok = False
        if ok:
            self._parked_report_done = True
            log_info("[VehiclePolicy] parked loc_once started")
            return True

        # 定位启动失败时确保关星，避免 parked 状态下 GNSS 长时间常开
        try:
            publish_sync("gnssEnable", False)
        except Exception:
            pass
        log_warn("[VehiclePolicy] parked loc_once failed, GNSS forced off")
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
        if new_state == self._state and old_state == new_state:
            return
        self._state = new_state
        now = utime.time()

        if new_state == "driving":
            self._parked_report_done = False
            self._parked_last_try_ts = 0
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
            self._set_hb_interval(self.cfg.get("stopped_interval_s", 120), "stopped")
            return

        if new_state == "parked":
            self._set_hb_interval(self.cfg.get("parked_interval_s", 300), "parked")
            self._try_report_parked_loc_once()
            return

        # unknown 等状态下回退到 HeartbeatApp 默认模式间隔
        self._clear_hb_interval_override("state={}".format(new_state))

    def _current_vehicle_state_str(self):
        try:
            cur = publish_sync("VehicleState/Get", None)
        except Exception:
            cur = None
        if isinstance(cur, str):
            return cur
        return self._state if isinstance(self._state, str) else "unknown"

    def get_loop_sleep_ms(self, motion_hint_ms=None):
        """
        主循环动态睡眠（功耗调度入口之一）。
        motion_hint_ms：驾驶态且处于 IMU/特征 boost 窗口时的短周期建议；非 driving 或
        无 hint 时使用本策略默认 sleep（stopped/parked 不被 hint 压短）。
        """
        min_ms = self._safe_int(self.cfg.get("loop_sleep_min_ms", 50), 50)
        max_ms = self._safe_int(self.cfg.get("loop_sleep_max_ms", 30000), 30000)
        if max_ms < min_ms:
            max_ms = min_ms

        try:
            mode = publish_sync("System/GetMode", None)
        except Exception:
            mode = None

        if mode == MODE_REGISTRATION:
            base = self._safe_int(
                self.cfg.get("loop_sleep_registration_ms", 2000), 2000
            )
            return max(min_ms, min(base, max_ms))

        if mode == MODE_FIND_CAR:
            base = self._safe_int(self.cfg.get("loop_sleep_driving_ms", 500), 500)
            if motion_hint_ms is not None:
                try:
                    mh = int(motion_hint_ms)
                    if mh < base:
                        base = mh
                except Exception:
                    pass
            return max(min_ms, min(base, max_ms))

        vs = self._current_vehicle_state_str()
        keymap = {
            "parked": "loop_sleep_parked_ms",
            "stopped": "loop_sleep_stopped_ms",
            "driving": "loop_sleep_driving_ms",
        }
        ck = keymap.get(vs, "loop_sleep_unknown_ms")
        defaults = {
            "loop_sleep_parked_ms": 2000,
            "loop_sleep_stopped_ms": 800,
            "loop_sleep_driving_ms": 500,
            "loop_sleep_unknown_ms": 500,
        }
        base = self._safe_int(self.cfg.get(ck, defaults[ck]), defaults[ck])

        if vs == "driving" and motion_hint_ms is not None:
            try:
                mh = int(motion_hint_ms)
                if mh < base:
                    base = mh
            except Exception:
                pass

        return max(min_ms, min(base, max_ms))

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
        if self._state == "parked" and (not self._parked_report_done):
            self._try_report_parked_loc_once()
