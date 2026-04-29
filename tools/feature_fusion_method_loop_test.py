"""
新特征融合法对比脚本（微振动能量 + 方差 + 零交叉率，三态状态机）

设备用法：
  import feature_fusion_method_loop_test
  feature_fusion_method_loop_test.main()
"""

import utime
import machine
import usys

if "/usr" not in usys.path:
    usys.path.append("/usr")

try:
    from usr.service.imu_motion_service import ImuMotionService
except Exception:
    from service.imu_motion_service import ImuMotionService

try:
    from usr.service.motion_feature_fusion_service import MotionFeatureFusionService
except Exception:
    from service.motion_feature_fusion_service import MotionFeatureFusionService

from usr.utils.logger import log_info, log_warn, log_error


RUN_SECONDS = 0
TICK_MS = 200
PRINT_EVERY_MS = 1000

TEST_FEED_WDT = True
TEST_WDT_PERIOD_S = 120
BOOT_INIT_POWER = True

IMU_CONFIG = {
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
    "harsh_only_when_moving": True,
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

FEATURE_CONFIG = {
    "enabled": True,
    # 对比测试阶段建议先开观测模式（不接管线上逻辑）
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
    # 脚本自己输出对比日志，这里把服务内部日志频率放低
    "log_interval_ms": 2000,
}


def _safe_float(v):
    try:
        return float(v)
    except Exception:
        return None


def _fmt_f(v, nd=2):
    if v is None:
        return "None"
    try:
        return ("{:." + str(int(nd)) + "f}").format(float(v))
    except Exception:
        return str(v)


def _self_check():
    errs = []
    try:
        _ = ImuMotionService
    except Exception as e:
        errs.append("ImuMotionService_unavailable:{}".format(e))
    try:
        _ = MotionFeatureFusionService
    except Exception as e:
        errs.append("MotionFeatureFusionService_unavailable:{}".format(e))

    if errs:
        for e in errs:
            log_error("[FEATURE_FUSION_TEST] self-check failed: {}".format(e))
        return False

    log_info("[FEATURE_FUSION_TEST] self-check passed: modules ready")
    log_warn(
        "[FEATURE_FUSION_TEST] preflight: if main.py is running, IMU/I2C contention may happen"
    )
    return True


def _init_power_if_needed():
    if not BOOT_INIT_POWER:
        return True
    try:
        machine.io_set_volt(1)
        utime.sleep(1)
        log_info("[FEATURE_FUSION_TEST] power initialized (IO Volt 1)")
        return True
    except Exception as e:
        log_warn("[FEATURE_FUSION_TEST] power init failed: {}".format(e))
        return False


def run_test(run_seconds=0, tick_ms=200, print_every_ms=1000, feed_wdt=True):
    out = {"ok": True, "samples": 0, "errors": []}
    imu = None
    fusion = None
    test_wdt = None
    last_print_ms = 0

    try:
        if feed_wdt:
            try:
                test_wdt = machine.WDT(int(TEST_WDT_PERIOD_S))
                log_info(
                    "[FEATURE_FUSION_TEST] WDT feed enabled (period={}s)".format(
                        int(TEST_WDT_PERIOD_S)
                    )
                )
            except Exception as e:
                log_warn("[FEATURE_FUSION_TEST] WDT init failed: {}".format(e))

        log_warn(
            "[FEATURE_FUSION_TEST] ensure main.py is not running to avoid IMU/I2C contention"
        )

        imu = ImuMotionService(config=dict(IMU_CONFIG))
        if not imu.get_snapshot().get("running") and not imu.start():
            out["ok"] = False
            out["errors"].append("imu_start_failed")
            return out

        fusion = MotionFeatureFusionService(config=dict(FEATURE_CONFIG))
        start_ms = utime.ticks_ms()
        log_info(
            "[FEATURE_FUSION_TEST] loop start tick={}ms print={}ms observe_only={}".format(
                int(tick_ms),
                int(print_every_ms),
                bool(FEATURE_CONFIG.get("observe_only", True)),
            )
        )

        while True:
            now = utime.ticks_ms()
            if test_wdt is not None:
                try:
                    test_wdt.feed()
                except Exception:
                    pass

            imu.run_cycle()
            fs = fusion.run_cycle(imu.get_snapshot())
            out["samples"] += 1

            if utime.ticks_diff(now, last_print_ms) >= int(print_every_ms):
                imu_state = None
                try:
                    imu_state = imu.get_snapshot().get("state")
                except Exception:
                    imu_state = None

                log_info(
                    "[FEATURE_FUSION_TEST] imu={} feature={} lin={} e={} var={} zcr={} gnss={} observe_only={}".format(
                        imu_state,
                        fs.get("state"),
                        _fmt_f(_safe_float(fs.get("lin_mag")), 2),
                        _fmt_f(_safe_float(fs.get("energy")), 2),
                        _fmt_f(_safe_float(fs.get("variance")), 3),
                        _fmt_f(_safe_float(fs.get("zcr")), 3),
                        _fmt_f(_safe_float(fs.get("gnss_speed_kmh")), 1),
                        fs.get("observe_only"),
                    )
                )
                last_print_ms = now

            if int(run_seconds) > 0 and utime.ticks_diff(now, start_ms) >= int(
                run_seconds * 1000
            ):
                break

            utime.sleep_ms(max(20, int(tick_ms)))

        return out
    except KeyboardInterrupt:
        out["ok"] = False
        out["errors"].append("keyboard_interrupt")
        log_warn("[FEATURE_FUSION_TEST] interrupted")
        return out
    except Exception as e:
        out["ok"] = False
        out["errors"].append("exception:{}".format(e))
        log_error("[FEATURE_FUSION_TEST] exception: {}".format(e))
        return out
    finally:
        try:
            if imu is not None:
                imu.stop()
        except Exception:
            pass


def main():
    log_info("[FEATURE_FUSION_TEST] start (新特征融合三态法)")
    _init_power_if_needed()
    if not _self_check():
        return {"ok": False, "errors": ["self_check_failed"]}
    ret = run_test(
        run_seconds=RUN_SECONDS,
        tick_ms=TICK_MS,
        print_every_ms=PRINT_EVERY_MS,
        feed_wdt=TEST_FEED_WDT,
    )
    log_info("[FEATURE_FUSION_TEST] result={}".format(ret))
    return ret


if __name__ == "__main__" or __name__ == "main":
    main()
