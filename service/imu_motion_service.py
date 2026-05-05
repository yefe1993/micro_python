import math
import utime
import machine
from machine import I2C

from service.event_mesh import subscribe, publish_async
from usr.driver.mobile_detector import QMA6100P
from usr.utils.logger import log_info, log_warn, log_error
from usr.service.cycle_log_service import record_vehicle_event
class ImuMotionService:
    """
    IMU 运动状态服务（可商用）：
    1) 通过 QMA6100P 的 ANY_MOTION / NO_MOTION 中断判定运动状态
    2) 中断异常时自动回退到轮询兜底
    3) 对外提供状态查询、配置更新、状态变化事件，便于后续状态机接入
    4) 可选：合成线性加速度模长 |a_lin|（慢速估计重力）检测「剧烈事件」，不区分急加速/急刹
    5) 可选：「轻微事件」——仅 IMU 判定为静止时检测较小扰动（如驻车时的轻碰/关门振动）
    6) 事件分级（event_level）：撞击(3) > 剧烈(2) > 轻微(1)；同一 run_cycle 内仅发布最高一级，避免并发重复
    """

    STATE_UNKNOWN = "unknown"
    STATE_MOVING = "moving"
    STATE_STATIONARY = "stationary"
    STATE_FAULT = "fault"

    # 运动事件分级：同一次 run_cycle 内仅发布最高一级（撞击 > 剧烈 > 轻微）
    EVENT_LEVEL_MINOR = 1
    EVENT_LEVEL_HARSH = 2
    EVENT_LEVEL_IMPACT = 3

    DEFAULT_CONFIG = {
        "enabled": True,
        "i2cN": I2C.I2C1,
        "group": 0,
        "irq_pin": 5,
        "active_level": QMA6100P.LOW,
        "use_wakeup": True,
        "any_threshold": 0x12,
        "any_duration": 1,
        "no_threshold": 0x10,
        "no_duration": 0x05,
        "debounce_ms": 300,
        "stationary_confirm_ms": 30000,
        "moving_confirm_ms": 200,
        # 中断正常时是否执行健康检查轮询。
        # 关闭后为“纯中断优先”模式，功耗更低。
        "enable_health_check_poll": False,
        # 中断正常时低频健康检查间隔（仅 enable_health_check_poll=True 生效）。
        "health_check_interval_ms": 15000,
        # 中断异常/降级时才启用高频轮询兜底。
        "degraded_poll_interval_ms": 500,
        # 兼容旧配置键：若外部仍传 poll_interval_ms，会在初始化时映射到 degraded_poll_interval_ms。
        "poll_interval_ms": 200,
        "recover_retry_ms": 5000,
        "enable_power_prepare": False,
        # 剧烈工况（急加/急刹/急转等合并为一类），不依赖安装方向；仅使用加速度模长
        "enable_harsh_event": True,
        # True：仅在 IMU 为 moving 时做突发采样，降低静止时 I2C 占用
        "harsh_only_when_moving": True,
        # 每周期用本周期采样均值更新重力估计：g = alpha*g + (1-alpha)*mean（越大越慢跟）
        "harsh_gravity_alpha": 0.97,
        # 线性加速度模长阈值（m/s²），需实车标定；过低易在 moving 时刷屏
        "harsh_lin_mag_threshold_mps2": 10.0,
        "harsh_burst_samples": 12,
        "harsh_sample_gap_ms": 5,
        "harsh_cooldown_ms": 6000,
        # 事件发布最小间隔硬节流（毫秒，独立于 cooldown；0=关闭）
        "harsh_min_publish_interval_ms": 0,
        # 触发一次剧烈事件后，需出现一轮 max|a_lin| 低于该值才允许再次触发（0=关闭）
        "harsh_rearm_quiet_mps2": 3.0,
        # 撞击检测（与 harsh 分离）：默认不依赖 moving，可检测驻车被碰撞
        "enable_impact_event": True,
        # 撞击峰值阈值（m/s²），默认约 2.2g，需实车标定
        "impact_lin_mag_threshold_mps2": 20.0,
        "impact_burst_samples": 8,
        "impact_sample_gap_ms": 2,
        "impact_cooldown_ms": 8000,
        # 事件发布最小间隔硬节流（毫秒，独立于 cooldown；0=关闭）
        "impact_min_publish_interval_ms": 0,
        # 触发一次撞击后，需出现一轮低于该值的安静窗口才允许再次触发（0=关闭）
        "impact_rearm_quiet_mps2": 6.0,
        # 重力估计低通系数，越大跟随越慢
        "impact_gravity_alpha": 0.95,
        # 轻微扰动：仅在 IMU stationary 时检测，阈值低于 harsh、通常低于 impact
        "enable_minor_event": True,
        "minor_lin_mag_threshold_mps2": 5.0,
        "minor_burst_samples": 10,
        "minor_sample_gap_ms": 6,
        "minor_cooldown_ms": 10000,
        "minor_min_publish_interval_ms": 0,
        "minor_rearm_quiet_mps2": 2.0,
        "minor_gravity_alpha": 0.98,
        # False：仍维护 IMU moving/stationary 内部状态与快照，但不发布 Motion/Changed（车辆态由特征融合决定）
        "publish_vehicle_motion_events": True,
        # True：在 publish_vehicle_motion_events=False 时仍打印 unknown->moving 等内部态（调试用，默认关）
        "log_imu_state_transitions": False,
    }

    def __init__(self, config=None):
        self.cfg = dict(self.DEFAULT_CONFIG)
        if isinstance(config, dict):
            self.cfg.update(config)
        # 向后兼容：旧版传入 poll_interval_ms 时，沿用为降级轮询周期。
        if "poll_interval_ms" in self.cfg and "degraded_poll_interval_ms" not in (
            config or {}
        ):
            self.cfg["degraded_poll_interval_ms"] = self.cfg.get("poll_interval_ms", 200)

        self.imu = None
        self._running = False
        self._hw_ok = False
        self._interrupt_ok = False
        self._last_error = None
        self._last_recover_ms = 0
        self._last_poll_ms = 0

        self._state = self.STATE_UNKNOWN
        self._last_state_change_ms = utime.ticks_ms()
        self._last_status = None
        self._last_trigger_ms = None
        self._pending_any_motion = False
        self._pending_no_motion = False

        self._motion_candidate_since = None
        self._stationary_candidate_since = None

        self._harsh_grav_lp = None
        self._harsh_last_pub_ms = None
        self._harsh_last_emit_ms = None
        self._harsh_last_lin_mag = None
        self._harsh_rearm_wait_quiet = False
        self._impact_grav_lp = None
        self._impact_last_pub_ms = None
        self._impact_last_emit_ms = None
        self._impact_last_lin_mag = None
        self._impact_rearm_wait_quiet = False
        self._minor_grav_lp = None
        self._minor_last_pub_ms = None
        self._minor_last_emit_ms = None
        self._minor_last_lin_mag = None
        self._minor_rearm_wait_quiet = False
        self._impact_telemetry_cb = self.cfg.get("impact_telemetry_cb")

        subscribe("Motion/Start", self._on_start)
        subscribe("Motion/Stop", self._on_stop)
        subscribe("Motion/GetState", self._on_get_state)
        subscribe("Motion/GetSnapshot", self._on_get_snapshot)
        subscribe("Motion/SetConfig", self._on_set_config)
        subscribe("Motion/ForceRefresh", self._on_force_refresh)

        if self.cfg.get("enabled", True):
            self.start()

    @staticmethod
    def _normalize_bool(v):
        return bool(v)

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

    def _prepare_sensor_power(self):
        if not self.cfg.get("enable_power_prepare", True):
            return
        try:
            machine.io_set_volt(1)
            utime.sleep_ms(100)
        except Exception as e:
            log_warn("[Motion] io_set_volt failed: {}".format(e))

    def _status_from_raw(self, raw):
        if not isinstance(raw, list) or len(raw) < 4:
            return None
        s0, s1, s2, s3 = raw[0], raw[1], raw[2], raw[3]
        return {
            "raw": raw,
            "any_motion": bool(s0 & 0x07),
            "any_motion_axis": {
                "x": bool(s0 & 0x01),
                "y": bool(s0 & 0x02),
                "z": bool(s0 & 0x04),
                "negative": bool(s0 & 0x08),
            },
            "no_motion": bool(s0 & 0x80),
            "sig_motion": bool(s1 & 0x01),
            "step": bool(s1 & 0x08),
            "raise": bool(s1 & 0x02),
            "hand_down": bool(s1 & 0x04),
            "data_ready": bool(s2 & 0x10),
            "fifo_full": bool(s2 & 0x20),
            "fifo_wm": bool(s2 & 0x40),
            "fifo_or": bool(s2 & 0x80),
            "reserved_s3": s3,
        }

    def _irq_cb(self, raw_status):
        st = self._status_from_raw(raw_status)
        if st is None:
            return
        self._last_status = st
        now = utime.ticks_ms()
        debounce_ms = self._safe_int(self.cfg.get("debounce_ms", 300), 300)
        if self._last_trigger_ms is not None:
            if utime.ticks_diff(now, self._last_trigger_ms) < debounce_ms:
                return
        self._last_trigger_ms = now
        if st.get("any_motion"):
            self._pending_any_motion = True
        if st.get("no_motion"):
            self._pending_no_motion = True

    def _set_state(self, new_state, reason):
        if new_state == self._state:
            return
        old_state = self._state
        self._state = new_state
        self._last_state_change_ms = utime.ticks_ms()
        payload = {
            "old_state": old_state,
            "new_state": new_state,
            "reason": reason,
            "ts_ms": self._last_state_change_ms,
            "status": self._last_status,
        }
        pub = self._normalize_bool(self.cfg.get("publish_vehicle_motion_events", True))
        if pub:
            publish_async("Motion/Changed", payload)
            publish_async("Vehicle/MotionChanged", payload)
            log_info("[Motion] {} -> {} ({})".format(old_state, new_state, reason))
        elif self._normalize_bool(self.cfg.get("log_imu_state_transitions", False)):
            log_info("[Motion] {} -> {} ({})".format(old_state, new_state, reason))

    def _apply_state_logic(self):
        now = utime.ticks_ms()
        moving_confirm_ms = self._safe_int(
            self.cfg.get("moving_confirm_ms", 200), 200
        )
        stationary_confirm_ms = self._safe_int(
            self.cfg.get("stationary_confirm_ms", 30000), 30000
        )

        if self._pending_any_motion:
            if self._motion_candidate_since is None:
                self._motion_candidate_since = now
            self._stationary_candidate_since = None
            self._pending_any_motion = False
            if moving_confirm_ms <= 0:
                self._motion_candidate_since = None
                self._set_state(self.STATE_MOVING, "any_motion")

        if self._pending_no_motion:
            if self._stationary_candidate_since is None:
                self._stationary_candidate_since = now
            self._motion_candidate_since = None
            self._pending_no_motion = False
            # moving -> stationary 需要确认窗口，避免车辆轻微抖动时过早回静止
            if self._state != self.STATE_MOVING:
                self._stationary_candidate_since = None
                self._set_state(self.STATE_STATIONARY, "no_motion")

        if self._motion_candidate_since is not None:
            if (
                moving_confirm_ms <= 0
                or utime.ticks_diff(now, self._motion_candidate_since) >= moving_confirm_ms
            ):
                self._motion_candidate_since = None
                self._set_state(self.STATE_MOVING, "moving_confirm_timeout")

        if self._stationary_candidate_since is not None:
            if utime.ticks_diff(now, self._stationary_candidate_since) >= stationary_confirm_ms:
                self._stationary_candidate_since = None
                self._set_state(self.STATE_STATIONARY, "stationary_confirm_timeout")

    def _run_harsh_event_cycle(self):
        if not self._normalize_bool(self.cfg.get("enable_harsh_event", False)):
            return False
        if self._state == self.STATE_FAULT:
            return False
        if self._normalize_bool(self.cfg.get("harsh_only_when_moving", True)):
            if self._state != self.STATE_MOVING:
                return False

        burst = self._safe_int(self.cfg.get("harsh_burst_samples", 12), 12)
        if burst < 3:
            burst = 3
        if burst > 32:
            burst = 32
        gap = self._safe_int(self.cfg.get("harsh_sample_gap_ms", 5), 5)
        if gap < 0:
            gap = 0

        samples = []
        for i in range(burst):
            xyz = self.imu.read_acc_xyz()
            if isinstance(xyz, list) and len(xyz) == 3:
                samples.append(xyz)
            if gap > 0 and i + 1 < burst:
                utime.sleep_ms(gap)

        n = len(samples)
        if n < 2:
            return False

        mx = sum(s[0] for s in samples) / n
        my = sum(s[1] for s in samples) / n
        mz = sum(s[2] for s in samples) / n
        mean = [mx, my, mz]

        if self._harsh_grav_lp is None:
            self._harsh_grav_lp = [mean[0], mean[1], mean[2]]
            return False

        g0, g1, g2 = self._harsh_grav_lp[0], self._harsh_grav_lp[1], self._harsh_grav_lp[2]

        max_mag = 0.0
        max_lin = [0.0, 0.0, 0.0]
        max_sample = samples[0]
        for s in samples:
            lx = s[0] - g0
            ly = s[1] - g1
            lz = s[2] - g2
            mag = math.sqrt(lx * lx + ly * ly + lz * lz)
            if mag > max_mag:
                max_mag = mag
                max_lin = [lx, ly, lz]
                max_sample = s

        alpha = self._safe_float(self.cfg.get("harsh_gravity_alpha", 0.97), 0.97)
        if alpha < 0.0:
            alpha = 0.0
        if alpha > 0.999:
            alpha = 0.999
        self._harsh_grav_lp[0] = alpha * g0 + (1.0 - alpha) * mean[0]
        self._harsh_grav_lp[1] = alpha * g1 + (1.0 - alpha) * mean[1]
        self._harsh_grav_lp[2] = alpha * g2 + (1.0 - alpha) * mean[2]

        self._harsh_last_lin_mag = max_mag

        quiet = self._safe_float(
            self.cfg.get("harsh_rearm_quiet_mps2", 3.0), 3.0
        )
        if quiet > 0.0 and self._harsh_rearm_wait_quiet:
            if max_mag < quiet:
                self._harsh_rearm_wait_quiet = False
            else:
                return False

        thresh = self._safe_float(
            self.cfg.get("harsh_lin_mag_threshold_mps2", 6.0), 6.0
        )
        if max_mag < thresh:
            return False

        now = utime.ticks_ms()
        cd = self._safe_int(self.cfg.get("harsh_cooldown_ms", 6000), 6000)
        if self._harsh_last_pub_ms is not None and cd > 0:
            if utime.ticks_diff(now, self._harsh_last_pub_ms) < cd:
                return False

        self._harsh_last_pub_ms = now
        if quiet > 0.0:
            self._harsh_rearm_wait_quiet = True
        min_emit_ms = self._safe_int(
            self.cfg.get("harsh_min_publish_interval_ms", 0), 0
        )
        if self._harsh_last_emit_ms is not None and min_emit_ms > 0:
            if utime.ticks_diff(now, self._harsh_last_emit_ms) < min_emit_ms:
                return False
        self._harsh_last_emit_ms = now
        payload = {
            "kind": "harsh_dynamics",
            "event_level": self.EVENT_LEVEL_HARSH,
            "lin_mag_mps2": max_mag,
            "lin_est_mps2": max_lin,
            "sample_mps2": max_sample,
            "grav_est_mps2": [g0, g1, g2],
            "mean_mps2": mean,
            "ts_ms": now,
        }
        publish_async("Vehicle/HarshEvent", payload)
        publish_async("Motion/HarshEvent", payload)
        try:
            record_vehicle_event(
                "harsh_dynamics",
                {"lin_mag_mps2": max_mag},
                module="imu_motion_service",
            )
        except Exception:
            pass
        log_info("[Motion] harsh event |a_lin|={:.2f} m/s2".format(max_mag))
        return True

    def _run_impact_event_cycle(self):
        if not self._normalize_bool(self.cfg.get("enable_impact_event", False)):
            return False
        if self._state == self.STATE_FAULT:
            return False

        burst = self._safe_int(self.cfg.get("impact_burst_samples", 8), 8)
        if burst < 3:
            burst = 3
        if burst > 24:
            burst = 24
        gap = self._safe_int(self.cfg.get("impact_sample_gap_ms", 2), 2)
        if gap < 0:
            gap = 0

        samples = []
        for i in range(burst):
            xyz = self.imu.read_acc_xyz()
            if isinstance(xyz, list) and len(xyz) == 3:
                samples.append(xyz)
            if gap > 0 and i + 1 < burst:
                utime.sleep_ms(gap)

        n = len(samples)
        if n < 2:
            return False

        mx = sum(s[0] for s in samples) / n
        my = sum(s[1] for s in samples) / n
        mz = sum(s[2] for s in samples) / n
        mean = [mx, my, mz]

        if self._impact_grav_lp is None:
            self._impact_grav_lp = [mean[0], mean[1], mean[2]]
            return False

        g0, g1, g2 = (
            self._impact_grav_lp[0],
            self._impact_grav_lp[1],
            self._impact_grav_lp[2],
        )
        max_mag = 0.0
        max_lin = [0.0, 0.0, 0.0]
        max_sample = samples[0]
        for s in samples:
            lx = s[0] - g0
            ly = s[1] - g1
            lz = s[2] - g2
            mag = math.sqrt(lx * lx + ly * ly + lz * lz)
            if mag > max_mag:
                max_mag = mag
                max_lin = [lx, ly, lz]
                max_sample = s

        alpha = self._safe_float(self.cfg.get("impact_gravity_alpha", 0.95), 0.95)
        if alpha < 0.0:
            alpha = 0.0
        if alpha > 0.999:
            alpha = 0.999
        self._impact_grav_lp[0] = alpha * g0 + (1.0 - alpha) * mean[0]
        self._impact_grav_lp[1] = alpha * g1 + (1.0 - alpha) * mean[1]
        self._impact_grav_lp[2] = alpha * g2 + (1.0 - alpha) * mean[2]

        self._impact_last_lin_mag = max_mag

        quiet = self._safe_float(self.cfg.get("impact_rearm_quiet_mps2", 6.0), 6.0)
        if quiet > 0.0 and self._impact_rearm_wait_quiet:
            if max_mag < quiet:
                self._impact_rearm_wait_quiet = False
            else:
                return False

        thresh = self._safe_float(
            self.cfg.get("impact_lin_mag_threshold_mps2", 22.0), 22.0
        )
        if max_mag < thresh:
            return False

        now = utime.ticks_ms()
        cd = self._safe_int(self.cfg.get("impact_cooldown_ms", 8000), 8000)
        if self._impact_last_pub_ms is not None and cd > 0:
            if utime.ticks_diff(now, self._impact_last_pub_ms) < cd:
                return False

        self._impact_last_pub_ms = now
        if quiet > 0.0:
            self._impact_rearm_wait_quiet = True
        min_emit_ms = self._safe_int(
            self.cfg.get("impact_min_publish_interval_ms", 0), 0
        )
        if self._impact_last_emit_ms is not None and min_emit_ms > 0:
            if utime.ticks_diff(now, self._impact_last_emit_ms) < min_emit_ms:
                return False
        self._impact_last_emit_ms = now
        payload = {
            "kind": "impact_collision",
            "event_level": self.EVENT_LEVEL_IMPACT,
            "lin_mag_mps2": max_mag,
            "lin_est_mps2": max_lin,
            "sample_mps2": max_sample,
            "grav_est_mps2": [g0, g1, g2],
            "mean_mps2": mean,
            "state": self._state,
            "ts_ms": now,
        }
        cb = self._impact_telemetry_cb
        if callable(cb):
            try:
                cb(payload)
            except Exception as e:
                log_warn("[Motion] impact_telemetry_cb failed: {}".format(e))
        publish_async("Vehicle/ImpactEvent", payload)
        publish_async("Motion/ImpactEvent", payload)
        try:
            record_vehicle_event(
                "impact_collision",
                {"lin_mag_mps2": max_mag},
                module="imu_motion_service",
            )
        except Exception:
            pass
        log_warn("[Motion] impact event |a_lin|={:.2f} m/s2".format(max_mag))
        return True

    def _run_minor_event_cycle(self):
        if not self._normalize_bool(self.cfg.get("enable_minor_event", False)):
            return False
        if self._state == self.STATE_FAULT:
            return False
        if self._state != self.STATE_STATIONARY:
            return False

        burst = self._safe_int(self.cfg.get("minor_burst_samples", 10), 10)
        if burst < 3:
            burst = 3
        if burst > 32:
            burst = 32
        gap = self._safe_int(self.cfg.get("minor_sample_gap_ms", 6), 6)
        if gap < 0:
            gap = 0

        samples = []
        for i in range(burst):
            xyz = self.imu.read_acc_xyz()
            if isinstance(xyz, list) and len(xyz) == 3:
                samples.append(xyz)
            if gap > 0 and i + 1 < burst:
                utime.sleep_ms(gap)

        n = len(samples)
        if n < 2:
            return False

        mx = sum(s[0] for s in samples) / n
        my = sum(s[1] for s in samples) / n
        mz = sum(s[2] for s in samples) / n
        mean = [mx, my, mz]

        if self._minor_grav_lp is None:
            self._minor_grav_lp = [mean[0], mean[1], mean[2]]
            return False

        g0, g1, g2 = (
            self._minor_grav_lp[0],
            self._minor_grav_lp[1],
            self._minor_grav_lp[2],
        )
        max_mag = 0.0
        max_lin = [0.0, 0.0, 0.0]
        max_sample = samples[0]
        for s in samples:
            lx = s[0] - g0
            ly = s[1] - g1
            lz = s[2] - g2
            mag = math.sqrt(lx * lx + ly * ly + lz * lz)
            if mag > max_mag:
                max_mag = mag
                max_lin = [lx, ly, lz]
                max_sample = s

        alpha = self._safe_float(self.cfg.get("minor_gravity_alpha", 0.98), 0.98)
        if alpha < 0.0:
            alpha = 0.0
        if alpha > 0.999:
            alpha = 0.999
        self._minor_grav_lp[0] = alpha * g0 + (1.0 - alpha) * mean[0]
        self._minor_grav_lp[1] = alpha * g1 + (1.0 - alpha) * mean[1]
        self._minor_grav_lp[2] = alpha * g2 + (1.0 - alpha) * mean[2]

        self._minor_last_lin_mag = max_mag

        impact_cap = self._safe_float(
            self.cfg.get("impact_lin_mag_threshold_mps2", 22.0), 22.0
        )
        if max_mag >= impact_cap:
            return False

        quiet = self._safe_float(self.cfg.get("minor_rearm_quiet_mps2", 2.0), 2.0)
        if quiet > 0.0 and self._minor_rearm_wait_quiet:
            if max_mag < quiet:
                self._minor_rearm_wait_quiet = False
            else:
                return False

        thresh = self._safe_float(
            self.cfg.get("minor_lin_mag_threshold_mps2", 3.5), 3.5
        )
        if max_mag < thresh:
            return False

        now = utime.ticks_ms()
        cd = self._safe_int(self.cfg.get("minor_cooldown_ms", 10000), 10000)
        if self._minor_last_pub_ms is not None and cd > 0:
            if utime.ticks_diff(now, self._minor_last_pub_ms) < cd:
                return False

        self._minor_last_pub_ms = now
        if quiet > 0.0:
            self._minor_rearm_wait_quiet = True
        min_emit_ms = self._safe_int(
            self.cfg.get("minor_min_publish_interval_ms", 0), 0
        )
        if self._minor_last_emit_ms is not None and min_emit_ms > 0:
            if utime.ticks_diff(now, self._minor_last_emit_ms) < min_emit_ms:
                return False
        self._minor_last_emit_ms = now
        payload = {
            "kind": "minor_disturbance",
            "event_level": self.EVENT_LEVEL_MINOR,
            "lin_mag_mps2": max_mag,
            "lin_est_mps2": max_lin,
            "sample_mps2": max_sample,
            "grav_est_mps2": [g0, g1, g2],
            "mean_mps2": mean,
            "state": self._state,
            "ts_ms": now,
        }
        publish_async("Vehicle/MinorEvent", payload)
        publish_async("Motion/MinorEvent", payload)
        try:
            record_vehicle_event(
                "minor_disturbance",
                {"lin_mag_mps2": max_mag},
                module="imu_motion_service",
            )
        except Exception:
            pass
        log_info("[Motion] minor event |a_lin|={:.2f} m/s2".format(max_mag))
        return True

    def _poll_status_if_due(self, force=False):
        if self.imu is None:
            return
        now = utime.ticks_ms()
        if self._interrupt_ok:
            if (not force) and (not self._normalize_bool(self.cfg.get("enable_health_check_poll", False))):
                return
            poll_interval_ms = self._safe_int(
                self.cfg.get("health_check_interval_ms", 15000), 15000
            )
        else:
            poll_interval_ms = self._safe_int(
                self.cfg.get("degraded_poll_interval_ms", 500), 500
            )
        if (not force) and utime.ticks_diff(now, self._last_poll_ms) < poll_interval_ms:
            return
        self._last_poll_ms = now
        st = self.imu.read_interrupt_status()
        if st is None:
            return
        self._last_status = st
        if st.get("any_motion"):
            self._pending_any_motion = True
        if st.get("no_motion"):
            self._pending_no_motion = True

    def _configure_sensor(self):
        self._prepare_sensor_power()
        self.imu = QMA6100P(i2cN=self.cfg["i2cN"], group=self.cfg["group"])
        if not self.imu.init():
            self._last_error = "imu_init_failed"
            return False

        self.imu.set_interrupt_callback(self._irq_cb)
        self.imu.configure_interrupt_mode(latch=False, latch_step=False, int_rd_clr=True)

        any_ok = self.imu.enable_any_motion_interrupt(
            threshold=self.cfg["any_threshold"],
            duration=self.cfg["any_duration"],
            enable_x=True,
            enable_y=True,
            enable_z=True,
            map_to=QMA6100P.INTMAP.MAP_BOTH,
            input_sel_acc=False,
        )
        no_ok = self.imu.enable_no_motion_interrupt(
            threshold=self.cfg["no_threshold"],
            duration=self.cfg["no_duration"],
            enable_x=True,
            enable_y=True,
            enable_z=True,
            map_to=QMA6100P.INTMAP.MAP_BOTH,
        )
        pin_ok = self.imu.pin_int_init(
            intmap=QMA6100P.INTMAP.MAP_INT1,
            active_level=self.cfg["active_level"],
            pin_id=self.cfg["irq_pin"],
            wakeup=self._normalize_bool(self.cfg.get("use_wakeup", True)),
        )

        self._interrupt_ok = bool(any_ok and no_ok and pin_ok)
        self._hw_ok = True
        self._last_error = None
        if not self._interrupt_ok:
            log_warn(
                "[Motion] interrupt degraded: any_ok={}, no_ok={}, pin_ok={}".format(
                    any_ok, no_ok, pin_ok
                )
            )
        return True

    def start(self):
        if self._running:
            return True
        try:
            ok = self._configure_sensor()
            if not ok:
                self._hw_ok = False
                self._set_state(self.STATE_FAULT, "init_failed")
                return False
            self._running = True
            self._set_state(self.STATE_UNKNOWN, "service_started")
            log_info("[Motion] service started")
            return True
        except Exception as e:
            self._last_error = "start_exception:{}".format(e)
            self._hw_ok = False
            self._running = False
            self._set_state(self.STATE_FAULT, "start_exception")
            log_error("[Motion] start failed:", e)
            return False

    def stop(self):
        self._running = False
        try:
            if self.imu is not None:
                try:
                    self.imu.deinit_interrupt(clear_callback=True)
                except Exception:
                    pass
                try:
                    self.imu.disable_motion_interrupts()
                except Exception:
                    pass
                try:
                    self.imu.enter_suspend()
                except Exception:
                    pass
        finally:
            self.imu = None
            self._interrupt_ok = False
            self._hw_ok = False
            self._pending_any_motion = False
            self._pending_no_motion = False
            self._motion_candidate_since = None
            self._stationary_candidate_since = None
            self._harsh_grav_lp = None
            self._harsh_last_pub_ms = None
            self._harsh_last_emit_ms = None
            self._harsh_last_lin_mag = None
            self._harsh_rearm_wait_quiet = False
            self._impact_grav_lp = None
            self._impact_last_pub_ms = None
            self._impact_last_emit_ms = None
            self._impact_last_lin_mag = None
            self._impact_rearm_wait_quiet = False
            self._minor_grav_lp = None
            self._minor_last_pub_ms = None
            self._minor_last_emit_ms = None
            self._minor_last_lin_mag = None
            self._minor_rearm_wait_quiet = False
            self._set_state(self.STATE_UNKNOWN, "service_stopped")
        return True

    def _try_recover_if_needed(self):
        if self._running and self._hw_ok:
            return
        now = utime.ticks_ms()
        retry_ms = self._safe_int(self.cfg.get("recover_retry_ms", 5000), 5000)
        if utime.ticks_diff(now, self._last_recover_ms) < retry_ms:
            return
        self._last_recover_ms = now
        log_warn("[Motion] try recover...")
        try:
            self.stop()
        except Exception:
            pass
        self.start()

    def run_cycle(self):
        if not self.cfg.get("enabled", True):
            return
        if not self._running or not self._hw_ok or self.imu is None:
            self._try_recover_if_needed()
            return
        try:
            self._poll_status_if_due(force=(not self._interrupt_ok))
            self._apply_state_logic()
            # 分级互斥：同一周期内只发布最高一级（撞击 > 剧烈 > 轻微）
            if not self._run_impact_event_cycle():
                if not self._run_harsh_event_cycle():
                    self._run_minor_event_cycle()
        except Exception as e:
            self._last_error = "run_cycle_exception:{}".format(e)
            self._running = False
            self._hw_ok = False
            self._set_state(self.STATE_FAULT, "run_cycle_exception")
            log_error("[Motion] run_cycle failed:", e)

    def get_snapshot(self):
        return {
            "enabled": bool(self.cfg.get("enabled", True)),
            "running": bool(self._running),
            "hw_ok": bool(self._hw_ok),
            "interrupt_ok": bool(self._interrupt_ok),
            "state": self._state,
            "last_error": self._last_error,
            "last_status": self._last_status,
            "harsh_last_lin_mag": self._harsh_last_lin_mag,
            "harsh_last_pub_ms": self._harsh_last_pub_ms,
            "harsh_last_emit_ms": self._harsh_last_emit_ms,
            "harsh_rearm_wait_quiet": bool(self._harsh_rearm_wait_quiet),
            "impact_last_lin_mag": self._impact_last_lin_mag,
            "impact_last_pub_ms": self._impact_last_pub_ms,
            "impact_last_emit_ms": self._impact_last_emit_ms,
            "impact_rearm_wait_quiet": bool(self._impact_rearm_wait_quiet),
            "minor_last_lin_mag": self._minor_last_lin_mag,
            "minor_last_pub_ms": self._minor_last_pub_ms,
            "minor_last_emit_ms": self._minor_last_emit_ms,
            "minor_rearm_wait_quiet": bool(self._minor_rearm_wait_quiet),
            "config": {
                "i2cN": self.cfg.get("i2cN"),
                "group": self.cfg.get("group"),
                "irq_pin": self.cfg.get("irq_pin"),
                "active_level": self.cfg.get("active_level"),
                "use_wakeup": self.cfg.get("use_wakeup"),
                "any_threshold": self.cfg.get("any_threshold"),
                "any_duration": self.cfg.get("any_duration"),
                "no_threshold": self.cfg.get("no_threshold"),
                "no_duration": self.cfg.get("no_duration"),
                "debounce_ms": self.cfg.get("debounce_ms"),
                "stationary_confirm_ms": self.cfg.get("stationary_confirm_ms"),
                "moving_confirm_ms": self.cfg.get("moving_confirm_ms"),
                "enable_health_check_poll": self.cfg.get("enable_health_check_poll"),
                "health_check_interval_ms": self.cfg.get("health_check_interval_ms"),
                "degraded_poll_interval_ms": self.cfg.get("degraded_poll_interval_ms"),
                "poll_interval_ms": self.cfg.get("poll_interval_ms"),
                "recover_retry_ms": self.cfg.get("recover_retry_ms"),
                "enable_harsh_event": self.cfg.get("enable_harsh_event"),
                "harsh_only_when_moving": self.cfg.get("harsh_only_when_moving"),
                "harsh_gravity_alpha": self.cfg.get("harsh_gravity_alpha"),
                "harsh_lin_mag_threshold_mps2": self.cfg.get(
                    "harsh_lin_mag_threshold_mps2"
                ),
                "harsh_burst_samples": self.cfg.get("harsh_burst_samples"),
                "harsh_sample_gap_ms": self.cfg.get("harsh_sample_gap_ms"),
                "harsh_cooldown_ms": self.cfg.get("harsh_cooldown_ms"),
                "harsh_min_publish_interval_ms": self.cfg.get(
                    "harsh_min_publish_interval_ms"
                ),
                "harsh_rearm_quiet_mps2": self.cfg.get("harsh_rearm_quiet_mps2"),
                "enable_impact_event": self.cfg.get("enable_impact_event"),
                "impact_lin_mag_threshold_mps2": self.cfg.get(
                    "impact_lin_mag_threshold_mps2"
                ),
                "impact_burst_samples": self.cfg.get("impact_burst_samples"),
                "impact_sample_gap_ms": self.cfg.get("impact_sample_gap_ms"),
                "impact_cooldown_ms": self.cfg.get("impact_cooldown_ms"),
                "impact_min_publish_interval_ms": self.cfg.get(
                    "impact_min_publish_interval_ms"
                ),
                "impact_rearm_quiet_mps2": self.cfg.get("impact_rearm_quiet_mps2"),
                "impact_gravity_alpha": self.cfg.get("impact_gravity_alpha"),
                "enable_minor_event": self.cfg.get("enable_minor_event"),
                "minor_lin_mag_threshold_mps2": self.cfg.get(
                    "minor_lin_mag_threshold_mps2"
                ),
                "minor_burst_samples": self.cfg.get("minor_burst_samples"),
                "minor_sample_gap_ms": self.cfg.get("minor_sample_gap_ms"),
                "minor_cooldown_ms": self.cfg.get("minor_cooldown_ms"),
                "minor_min_publish_interval_ms": self.cfg.get(
                    "minor_min_publish_interval_ms"
                ),
                "minor_rearm_quiet_mps2": self.cfg.get("minor_rearm_quiet_mps2"),
                "minor_gravity_alpha": self.cfg.get("minor_gravity_alpha"),
            },
        }

    def _on_start(self, topic, msg):
        return self.start()

    def _on_stop(self, topic, msg):
        return self.stop()

    def _on_get_state(self, topic, msg):
        return self._state

    def _on_get_snapshot(self, topic, msg):
        return self.get_snapshot()

    def _on_set_config(self, topic, msg):
        if not isinstance(msg, dict):
            return False
        self.cfg.update(msg)
        self.cfg["enabled"] = self._normalize_bool(self.cfg.get("enabled", True))
        if self._running:
            self.stop()
            return self.start()
        return True

    def _on_force_refresh(self, topic, msg):
        try:
            self._poll_status_if_due(force=True)
            self._apply_state_logic()
            return self.get_snapshot()
        except Exception as e:
            log_warn("[Motion] force refresh failed: {}".format(e))
            return None
