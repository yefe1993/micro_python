"""
特征融合与 IMU 标定（单源；VehicleMotionStateService 默认 config 由此合并）。

实车由 VehicleMotionApp 使用；融合与 unknown/driving/stopped/parked 均在 VehicleMotionStateService 内完成。
- use_wakeup：脚本可为 False；上路建议在 app 内置 True，保证 ANY/NO_MOTION 中断可唤醒主循环侧采样。
"""

# 与 feature_fusion_method_loop_test.IMU_CONFIG 保持一致
FUSION_IMU_CONFIG = {
    "enabled": True,
    "enable_power_prepare": True,
    "use_wakeup": False,
    "enable_health_check_poll": True,
    "health_check_interval_ms": 1200,
    "degraded_poll_interval_ms": 200,
    "moving_confirm_ms": 80,
    "stationary_confirm_ms": 6000,
    "debounce_ms": 180,
    "any_threshold": 0x10,
    "enable_harsh_event": True,
    # 不以芯片 moving 门控剧烈检测（ANY/NO_MOTION 不准时易漏检）；略增静止时 I2C 开销
    "harsh_only_when_moving": False,
    "harsh_lin_mag_threshold_mps2": 16.0,
    "harsh_burst_samples": 8,
    "harsh_sample_gap_ms": 4,
    "harsh_gravity_alpha": 0.96,
    "harsh_cooldown_ms": 2500,
    "harsh_rearm_quiet_mps2": 2.0,
    "enable_impact_event": True,
    "impact_lin_mag_threshold_mps2": 28.0,
    "impact_burst_samples": 8,
    "impact_sample_gap_ms": 3,
    "impact_gravity_alpha": 0.96,
    "impact_cooldown_ms": 2000,
    "impact_rearm_quiet_mps2": 2.5,
    "enable_minor_event": True,
    "minor_lin_mag_threshold_mps2": 4.8,
    "minor_burst_samples": 8,
    "minor_sample_gap_ms": 6,
    "minor_cooldown_ms": 6000,
    "minor_rearm_quiet_mps2": 1.5,
}

# 与 feature_fusion_method_loop_test.FEATURE_CONFIG 一致（observe_only 由 VehicleMotionApp 按模式覆盖）
FUSION_FEATURE_CONFIG = {
    "enabled": True,
    "observe_only": True,
    "window_size": 16,
    "ema_alpha": 0.25,
    "energy_on": 0.04,
    "energy_off": 0.032,
    "energy_alone_high": 0.052,
    "var_on": 0.07,
    "var_off": 0.006,
    "zcr_on": 0.10,
    "zcr_off": 0.04,
    "maybe_to_driving_ms": 10000,
    "maybe_to_stop_ms": 3000,
    "driving_to_stop_ms": 8000,
    "gnss_speed_on_kmh": 2.0,
    "gnss_speed_off_kmh": 1.0,
    "gnss_unknown_allows_driving": True,
    "log_interval_ms": 2000,
}

# 与测试脚本 run_test(tick_ms=...) 对齐的主循环建议周期（毫秒）
FUSION_MAIN_LOOP_TICK_MS = 200
