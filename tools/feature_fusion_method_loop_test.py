"""
新特征融合法对比脚本（微振动能量 + 方差 + 零交叉率，三态状态机）

标定参数统一在 service/motion_feature_fusion_profile.py，与实车 VehicleMotionApp 一致。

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
    from usr.service.vehicle_motion_state_service import VehicleMotionStateService
except Exception:
    from service.vehicle_motion_state_service import VehicleMotionStateService

from usr.utils.logger import log_info, log_warn, log_error

try:
    from service.motion_feature_fusion_profile import (
        FUSION_FEATURE_CONFIG,
        FUSION_IMU_CONFIG,
        FUSION_MAIN_LOOP_TICK_MS,
    )
except Exception:
    from usr.service.motion_feature_fusion_profile import (
        FUSION_FEATURE_CONFIG,
        FUSION_IMU_CONFIG,
        FUSION_MAIN_LOOP_TICK_MS,
    )

# 与实车 VehicleMotionApp 使用同一套标定（见 service/motion_feature_fusion_profile.py）
IMU_CONFIG = dict(FUSION_IMU_CONFIG)
FEATURE_CONFIG = dict(FUSION_FEATURE_CONFIG)

RUN_SECONDS = 0
TICK_MS = int(FUSION_MAIN_LOOP_TICK_MS)
PRINT_EVERY_MS = 1000

TEST_FEED_WDT = True
TEST_WDT_PERIOD_S = 120
BOOT_INIT_POWER = True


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
        _ = VehicleMotionStateService
    except Exception as e:
        errs.append("VehicleMotionStateService_unavailable:{}".format(e))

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
    motion_state = None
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

        motion_state = VehicleMotionStateService(config=dict(FEATURE_CONFIG))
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
            fs = motion_state.run_cycle(imu.get_snapshot())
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
