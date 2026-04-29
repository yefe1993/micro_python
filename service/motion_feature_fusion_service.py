import utime

from service.event_mesh import publish_async, publish_sync
from usr.utils.logger import log_info, log_warn


class MotionFeatureFusionService:
    """
    IMU 特征融合状态机（默认观测模式）：
    - 输入：ImuMotionService snapshot（harsh/impact/minor 的 last_lin_mag）
    - 特征：微振动能量、滑窗方差、零交叉率
    - 状态：stop -> maybe_moving -> driving
    - 可选 GNSS 速度辅助确认
    """

    STATE_STOP = "stop"
    STATE_MAYBE_MOVING = "maybe_moving"
    STATE_DRIVING = "driving"

    DEFAULT_CONFIG = {
        "enabled": True,
        "observe_only": True,
        "window_size": 16,
        "ema_alpha": 0.25,
        "energy_on": 1.8,
        "energy_off": 0.7,
        "var_on": 0.35,
        "var_off": 0.15,
        "zcr_on": 0.12,
        "zcr_off": 0.05,
        "maybe_to_driving_ms": 6000,
        "maybe_to_stop_ms": 3000,
        "driving_to_stop_ms": 8000,
        "gnss_speed_on_kmh": 2.5,
        "gnss_speed_off_kmh": 1.0,
        "gnss_unknown_allows_driving": True,
        "log_interval_ms": 2000,
    }

    def __init__(self, config=None):
        self.cfg = dict(self.DEFAULT_CONFIG)
        if isinstance(config, dict):
            self.cfg.update(config)

        self._state = self.STATE_STOP
        self._state_since_ms = utime.ticks_ms()
        self._last_log_ms = 0

        self._buf = []
        self._ema_energy = 0.0
        self._last_centered = None
        self._last_gnss_speed_kmh = None
        self._low_since_ms = 0
        self._high_since_ms = 0

    @staticmethod
    def _safe_float(v, default_v=0.0):
        try:
            return float(v)
        except Exception:
            return float(default_v)

    @staticmethod
    def _ticks_since(now_ms, ts_ms):
        if ts_ms <= 0:
            return 0
        try:
            d = utime.ticks_diff(now_ms, int(ts_ms))
            if d < 0:
                return 0
            return d
        except Exception:
            return 0

    def _read_gnss_speed_kmh(self):
        try:
            last = publish_sync("Positioning/GetLast", None)
        except Exception:
            return None
        if not isinstance(last, dict) or last.get("type") != "loc":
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

    def _compute_lin_mag(self, imu_snapshot):
        if not isinstance(imu_snapshot, dict):
            return 0.0
        hs = self._safe_float(imu_snapshot.get("harsh_last_lin_mag"), 0.0)
        ip = self._safe_float(imu_snapshot.get("impact_last_lin_mag"), 0.0)
        mn = self._safe_float(imu_snapshot.get("minor_last_lin_mag"), 0.0)
        v = hs
        if ip > v:
            v = ip
        if mn > v:
            v = mn
        if v < 0.0:
            v = 0.0
        return v

    def _update_features(self, lin_mag):
        win = int(self.cfg.get("window_size", 16))
        if win < 6:
            win = 6
        if win > 64:
            win = 64

        self._buf.append(float(lin_mag))
        if len(self._buf) > win:
            self._buf.pop(0)

        alpha = self._safe_float(self.cfg.get("ema_alpha", 0.25), 0.25)
        if alpha < 0.05:
            alpha = 0.05
        if alpha > 0.95:
            alpha = 0.95
        e0 = float(lin_mag) * float(lin_mag)
        self._ema_energy = alpha * e0 + (1.0 - alpha) * self._ema_energy

        if len(self._buf) < 3:
            return self._ema_energy, 0.0, 0.0

        n = len(self._buf)
        mean = sum(self._buf) / n
        var = 0.0
        for x in self._buf:
            d = x - mean
            var += d * d
        var = var / n

        cur_centered = float(lin_mag) - mean
        if self._last_centered is None:
            self._last_centered = cur_centered
            zcr = 0.0
        else:
            cross = 1 if ((self._last_centered < 0 <= cur_centered) or (self._last_centered > 0 >= cur_centered)) else 0
            self._last_centered = cur_centered
            zcr = float(cross) / max(1.0, float(n - 1))

        return self._ema_energy, var, zcr

    def _is_high(self, energy, var, zcr):
        return (
            energy >= self._safe_float(self.cfg.get("energy_on", 1.8), 1.8)
            and (
                var >= self._safe_float(self.cfg.get("var_on", 0.35), 0.35)
                or zcr >= self._safe_float(self.cfg.get("zcr_on", 0.12), 0.12)
            )
        )

    def _is_low(self, energy, var, zcr):
        return (
            energy <= self._safe_float(self.cfg.get("energy_off", 0.7), 0.7)
            and var <= self._safe_float(self.cfg.get("var_off", 0.15), 0.15)
            and zcr <= self._safe_float(self.cfg.get("zcr_off", 0.05), 0.05)
        )

    def _allow_enter_driving_by_speed(self, speed_kmh):
        on_v = self._safe_float(self.cfg.get("gnss_speed_on_kmh", 2.5), 2.5)
        if isinstance(speed_kmh, (int, float)):
            return float(speed_kmh) >= on_v
        return bool(self.cfg.get("gnss_unknown_allows_driving", True))

    def _allow_exit_driving_by_speed(self, speed_kmh):
        off_v = self._safe_float(self.cfg.get("gnss_speed_off_kmh", 1.0), 1.0)
        if isinstance(speed_kmh, (int, float)):
            return float(speed_kmh) <= off_v
        return True

    def _set_state(self, now_ms, new_state, reason):
        if new_state == self._state:
            return False
        old = self._state
        self._state = new_state
        self._state_since_ms = now_ms
        payload = {
            "old_state": old,
            "new_state": new_state,
            "reason": reason,
            "ts_ms": now_ms,
            "observe_only": bool(self.cfg.get("observe_only", True)),
            "gnss_speed_kmh": self._last_gnss_speed_kmh,
        }
        publish_async("MotionFeature/StateChanged", payload)
        log_info("[MotionFeature] {} -> {} ({})".format(old, new_state, reason))
        return True

    def run_cycle(self, imu_snapshot):
        if not bool(self.cfg.get("enabled", True)):
            return self.get_snapshot()

        now_ms = utime.ticks_ms()
        lin_mag = self._compute_lin_mag(imu_snapshot)
        energy, var, zcr = self._update_features(lin_mag)
        speed = self._read_gnss_speed_kmh()
        self._last_gnss_speed_kmh = speed

        is_high = self._is_high(energy, var, zcr)
        is_low = self._is_low(energy, var, zcr)

        if is_high:
            if self._high_since_ms <= 0:
                self._high_since_ms = now_ms
            self._low_since_ms = 0
        elif is_low:
            if self._low_since_ms <= 0:
                self._low_since_ms = now_ms
            self._high_since_ms = 0

        if self._state == self.STATE_STOP:
            if is_high:
                self._set_state(now_ms, self.STATE_MAYBE_MOVING, "feature_high")
        elif self._state == self.STATE_MAYBE_MOVING:
            if is_low:
                if self._ticks_since(now_ms, self._low_since_ms) >= int(
                    self.cfg.get("maybe_to_stop_ms", 3000)
                ):
                    self._set_state(now_ms, self.STATE_STOP, "maybe_low_timeout")
            else:
                high_ms = self._ticks_since(now_ms, self._high_since_ms)
                if high_ms >= int(self.cfg.get("maybe_to_driving_ms", 6000)):
                    if self._allow_enter_driving_by_speed(speed):
                        self._set_state(now_ms, self.STATE_DRIVING, "maybe_confirmed")
        elif self._state == self.STATE_DRIVING:
            if is_low and self._allow_exit_driving_by_speed(speed):
                if self._ticks_since(now_ms, self._low_since_ms) >= int(
                    self.cfg.get("driving_to_stop_ms", 8000)
                ):
                    self._set_state(now_ms, self.STATE_STOP, "driving_low_timeout")

        log_itv = int(self.cfg.get("log_interval_ms", 2000))
        if log_itv < 500:
            log_itv = 500
        if self._ticks_since(now_ms, self._last_log_ms) >= log_itv:
            self._last_log_ms = now_ms
            log_info(
                "[MotionFeature] st={} lin={:.2f} e={:.2f} var={:.3f} zcr={:.3f} spd={}".format(
                    self._state,
                    lin_mag,
                    energy,
                    var,
                    zcr,
                    "None" if speed is None else "{:.1f}".format(speed),
                )
            )

        return {
            "state": self._state,
            "lin_mag": lin_mag,
            "energy": energy,
            "variance": var,
            "zcr": zcr,
            "gnss_speed_kmh": speed,
            "observe_only": bool(self.cfg.get("observe_only", True)),
        }

    def get_snapshot(self):
        return {
            "enabled": bool(self.cfg.get("enabled", True)),
            "observe_only": bool(self.cfg.get("observe_only", True)),
            "state": self._state,
            "state_since_ms": self._state_since_ms,
            "buffer_len": len(self._buf),
            "ema_energy": self._ema_energy,
            "last_gnss_speed_kmh": self._last_gnss_speed_kmh,
            "config": dict(self.cfg),
        }

    def set_config(self, patch):
        if not isinstance(patch, dict):
            return False
        self.cfg.update(patch)
        log_warn("[MotionFeature] config updated: {}".format(patch))
        return True
