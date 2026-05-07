"""
车辆运动状态（特征融合 + 业务态）合一：

- 同一周期内根据 IMU 快照计算能量/方差/ZCR，更新融合三态；
- 同步映射为 unknown / driving / stopped / parked，发布 VehicleState/Changed；
- 不再发布 MotionFeature/StateChanged（避免服务间事件绕行）。
"""

import utime

from service.event_mesh import publish_sync, subscribe
from service.motion_feature_fusion_profile import FUSION_FEATURE_CONFIG
from usr.utils.logger import log_info, log_warn
from usr.service.cycle_log_service import record_vehicle_event

_MERGED_DEFAULT = dict(FUSION_FEATURE_CONFIG)
_MERGED_DEFAULT.update(
    {
        "min_state_hold_ms": 1500,
        "stop_to_parked_delay_ms": 300000,
        "parked_enter_delay_ms": 300000,
        "stale_timeout_ms": 0,
    }
)


class VehicleMotionStateService:
    FEAT_STOP = "stop"
    FEAT_MAYBE = "maybe_moving"
    FEAT_DRIVING = "driving"

    STATE_UNKNOWN = "unknown"
    STATE_STOPPED = "stopped"
    STATE_PARKED = "parked"
    STATE_DRIVING = "driving"

    DEFAULT_CONFIG = _MERGED_DEFAULT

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

        self._feat_state = self.FEAT_STOP
        self._feat_state_since_ms = utime.ticks_ms()
        self._last_log_ms = 0
        self._buf = []
        self._ema_energy = 0.0
        self._last_centered = None
        self._last_gnss_speed_kmh = None
        self._low_since_ms = 0
        self._high_since_ms = 0

        self._vehicle_state = self.STATE_UNKNOWN
        self._vehicle_last_change_ms = utime.ticks_ms()
        self._last_feature_event_ms = 0
        self._last_feature_payload = None
        self._stopped_since_ms = 0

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
            return d if d >= 0 else 0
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
        return 0.0 if sp < 0 else sp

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
        return v if v >= 0.0 else 0.0

    def _update_features(self, lin_mag):
        win = int(self.cfg.get("window_size", 16))
        win = max(6, min(64, win))

        self._buf.append(float(lin_mag))
        if len(self._buf) > win:
            self._buf.pop(0)

        alpha = self._safe_float(self.cfg.get("ema_alpha", 0.25), 0.25)
        alpha = max(0.05, min(0.95, alpha))
        e0 = float(lin_mag) * float(lin_mag)
        self._ema_energy = alpha * e0 + (1.0 - alpha) * self._ema_energy

        if len(self._buf) < 3:
            return self._ema_energy, 0.0, 0.0

        n = len(self._buf)
        mean = sum(self._buf) / n
        var = sum((x - mean) ** 2 for x in self._buf) / n
        cur_centered = float(lin_mag) - mean
        if self._last_centered is None:
            self._last_centered = cur_centered
            zcr = 0.0
        else:
            cross = 1 if (
                (self._last_centered < 0 <= cur_centered)
                or (self._last_centered > 0 >= cur_centered)
            ) else 0
            self._last_centered = cur_centered
            zcr = float(cross) / max(1.0, float(n - 1))

        return self._ema_energy, var, zcr

    def _is_high(self, energy, var, zcr):
        if energy < self._safe_float(self.cfg.get("energy_on", 1.8), 1.8):
            return False
        v_on = self._safe_float(self.cfg.get("var_on", 0.35), 0.35)
        z_on = self._safe_float(self.cfg.get("zcr_on", 0.12), 0.12)
        if var >= v_on or zcr >= z_on:
            return True
        alone = self.cfg.get("energy_alone_high", None)
        if alone is None:
            return False
        try:
            return energy >= float(alone)
        except Exception:
            return False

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

    def _transition_feature(self, now_ms, new_state, reason):
        if new_state == self._feat_state:
            return False
        old = self._feat_state
        self._feat_state = new_state
        self._feat_state_since_ms = now_ms
        payload = {
            "old_state": old,
            "new_state": new_state,
            "reason": reason,
            "ts_ms": now_ms,
            "observe_only": bool(self.cfg.get("observe_only", True)),
            "gnss_speed_kmh": self._last_gnss_speed_kmh,
        }
        log_info("[MotionFeature] {} -> {} ({})".format(old, new_state, reason))
        if not bool(self.cfg.get("observe_only", True)):
            self._apply_vehicle_from_feature(new_state, payload, now_ms)
        return True

    def _publish_vehicle_changed(self, old_state, new_state, reason):
        self._vehicle_last_change_ms = utime.ticks_ms()
        payload = {
            "old_state": old_state,
            "new_state": new_state,
            "reason": reason,
            "ts_ms": self._vehicle_last_change_ms,
            "motion": self._last_feature_payload,
        }
        publish_sync("VehicleState/Changed", payload)
        publish_sync("Vehicle/StateChanged", payload)
        if new_state in (self.STATE_DRIVING, self.STATE_STOPPED, self.STATE_PARKED):
            try:
                record_vehicle_event(
                    "vehicle_state",
                    {
                        "old_state": old_state,
                        "new_state": new_state,
                        "reason": reason,
                        "ts_ms": self._vehicle_last_change_ms,
                    },
                    module="vehicle_motion_state_service",
                )
            except Exception:
                pass
        log_info("[VehicleState] {} -> {} ({})".format(old_state, new_state, reason))

    def _set_vehicle_state(self, new_state, reason):
        if new_state == self._vehicle_state:
            return False
        now = utime.ticks_ms()
        min_hold = self._safe_int(self.cfg.get("min_state_hold_ms", 1500), 1500)
        if utime.ticks_diff(now, self._vehicle_last_change_ms) < min_hold:
            return False
        old = self._vehicle_state
        self._vehicle_state = new_state
        self._publish_vehicle_changed(old, new_state, reason)
        return True

    def _apply_vehicle_from_feature(self, ns, payload, now_ms):
        self._last_feature_event_ms = now_ms
        self._last_feature_payload = payload
        if ns == self.FEAT_MAYBE:
            return
        if ns == self.FEAT_DRIVING:
            self._stopped_since_ms = 0
            self._set_vehicle_state(self.STATE_DRIVING, "feature_driving")
            return
        if ns == self.FEAT_STOP:
            if self._vehicle_state == self.STATE_PARKED:
                # parked -> maybe_moving -> stop should fall back to parked
                # to avoid unnecessary positioning/power consumption.
                self._stopped_since_ms = 0
                return
            if self._vehicle_state in (self.STATE_DRIVING, self.STATE_UNKNOWN):
                if self._set_vehicle_state(self.STATE_STOPPED, "feature_stop"):
                    self._stopped_since_ms = now_ms
                return
            if self._vehicle_state == self.STATE_STOPPED and self._stopped_since_ms <= 0:
                self._stopped_since_ms = now_ms

    def _run_vehicle_timers(self):
        if self._vehicle_state == self.STATE_STOPPED and self._stopped_since_ms > 0:
            now = utime.ticks_ms()
            delay_ms = self._safe_int(
                self.cfg.get("stop_to_parked_delay_ms", 180000), 180000
            )
            if delay_ms <= 0 or utime.ticks_diff(now, self._stopped_since_ms) >= delay_ms:
                self._set_vehicle_state(self.STATE_PARKED, "stop_to_parked_timeout")

        stale_ms = self._safe_int(self.cfg.get("stale_timeout_ms", 0), 0)
        if stale_ms <= 0 or self._last_feature_event_ms <= 0:
            return
        now = utime.ticks_ms()
        if utime.ticks_diff(now, self._last_feature_event_ms) >= stale_ms:
            self._last_feature_event_ms = now
            self._stopped_since_ms = 0
            self._set_vehicle_state(self.STATE_UNKNOWN, "feature_stale_timeout")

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

        if self._feat_state == self.FEAT_STOP:
            if is_high:
                self._transition_feature(now_ms, self.FEAT_MAYBE, "feature_high")
        elif self._feat_state == self.FEAT_MAYBE:
            if is_low:
                if self._ticks_since(now_ms, self._low_since_ms) >= int(
                    self.cfg.get("maybe_to_stop_ms", 3000)
                ):
                    self._transition_feature(now_ms, self.FEAT_STOP, "maybe_low_timeout")
            else:
                high_ms = self._ticks_since(now_ms, self._high_since_ms)
                if high_ms >= int(self.cfg.get("maybe_to_driving_ms", 6000)):
                    if self._allow_enter_driving_by_speed(speed):
                        self._transition_feature(now_ms, self.FEAT_DRIVING, "maybe_confirmed")
        elif self._feat_state == self.FEAT_DRIVING:
            if is_low and self._allow_exit_driving_by_speed(speed):
                if self._ticks_since(now_ms, self._low_since_ms) >= int(
                    self.cfg.get("driving_to_stop_ms", 8000)
                ):
                    self._transition_feature(now_ms, self.FEAT_STOP, "driving_low_timeout")

        log_itv = int(self.cfg.get("log_interval_ms", 2000))
        if log_itv < 500:
            log_itv = 500
        if self._ticks_since(now_ms, self._last_log_ms) >= log_itv:
            self._last_log_ms = now_ms
            log_info(
                "[MotionFeature] st={} lin={:.2f} e={:.2f} var={:.3f} zcr={:.3f} spd={}".format(
                    self._feat_state,
                    lin_mag,
                    energy,
                    var,
                    zcr,
                    "None" if speed is None else "{:.1f}".format(speed),
                )
            )

        self._run_vehicle_timers()

        return {
            "state": self._feat_state,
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
            "state": self._feat_state,
            "state_since_ms": self._feat_state_since_ms,
            "buffer_len": len(self._buf),
            "ema_energy": self._ema_energy,
            "last_gnss_speed_kmh": self._last_gnss_speed_kmh,
            "vehicle_state": self._vehicle_state,
            "vehicle_last_change_ms": self._vehicle_last_change_ms,
            "stopped_since_ms": self._stopped_since_ms,
            "last_feature_event_ms": self._last_feature_event_ms,
            "config": dict(self.cfg),
        }

    def set_config(self, patch):
        if not isinstance(patch, dict):
            return False
        self.cfg.update(patch)
        log_warn("[VehicleMotionState] config updated: {}".format(patch))
        return True

    def _on_get_state(self, topic, msg):
        return self._vehicle_state

    def _on_get_snapshot(self, topic, msg):
        return {
            "state": self._vehicle_state,
            "last_change_ms": self._vehicle_last_change_ms,
            "last_motion_event_ms": self._last_feature_event_ms,
            "stopped_since_ms": self._stopped_since_ms,
            "last_motion_payload": self._last_feature_payload,
            "feature": {
                "state": self._feat_state,
                "state_since_ms": self._feat_state_since_ms,
            },
            "config": {
                "min_state_hold_ms": self.cfg.get("min_state_hold_ms"),
                "stop_to_parked_delay_ms": self.cfg.get("stop_to_parked_delay_ms"),
                "parked_enter_delay_ms": self.cfg.get("parked_enter_delay_ms"),
                "stale_timeout_ms": self.cfg.get("stale_timeout_ms"),
            },
        }

    def _on_set_config(self, topic, msg):
        if not isinstance(msg, dict):
            return False
        self.cfg.update(msg)
        return True

    def _on_reset(self, topic, msg):
        self._vehicle_state = self.STATE_UNKNOWN
        self._vehicle_last_change_ms = utime.ticks_ms()
        self._last_feature_event_ms = 0
        self._last_feature_payload = None
        self._stopped_since_ms = 0
        self._feat_state = self.FEAT_STOP
        self._feat_state_since_ms = utime.ticks_ms()
        return True
