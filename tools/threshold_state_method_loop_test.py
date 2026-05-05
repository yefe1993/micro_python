"""
对照脚本：IMU 内部 moving/stationary vs 融合 feature 态 vs 业务 vehicle 态。

与 main 一致：VehicleMotionStateService 单服务内完成融合 + 车辆状态。

设备用法：
  import threshold_state_method_loop_test
  threshold_state_method_loop_test.main()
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

from usr.utils.logger import log_info, log_warn, log_error


RUN_SECONDS = 0
TICK_MS = int(FUSION_MAIN_LOOP_TICK_MS)
PRINT_EVERY_MS = 1000

TEST_FEED_WDT = True
TEST_WDT_PERIOD_S = 120
BOOT_INIT_POWER = True

IMU_CONFIG = dict(FUSION_IMU_CONFIG)
IMU_CONFIG["publish_vehicle_motion_events"] = False


def _safe_float(v):
    try:
        return float(v)
    except Exception:
        return None


def _fmt_f(v):
    if v is None:
        return "None"
    try:
        return "{:.2f}".format(float(v))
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
            log_error("[THRESHOLD_STATE_TEST] self-check failed: {}".format(e))
        return False

    log_info("[THRESHOLD_STATE_TEST] self-check passed: modules ready")
    log_warn(
        "[THRESHOLD_STATE_TEST] preflight: if main.py is running, IMU/I2C contention may happen"
    )
    return True


def _init_power_if_needed():
    if not BOOT_INIT_POWER:
        return True
    try:
        machine.io_set_volt(1)
        utime.sleep(1)
        log_info("[THRESHOLD_STATE_TEST] power initialized (IO Volt 1)")
        return True
    except Exception as e:
        log_warn("[THRESHOLD_STATE_TEST] power init failed: {}".format(e))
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
                    "[THRESHOLD_STATE_TEST] WDT feed enabled (period={}s)".format(
                        int(TEST_WDT_PERIOD_S)
                    )
                )
            except Exception as e:
                log_warn("[THRESHOLD_STATE_TEST] WDT init failed: {}".format(e))

        log_warn(
            "[THRESHOLD_STATE_TEST] ensure main.py is not running to avoid IMU/I2C contention"
        )

        imu = ImuMotionService(config=dict(IMU_CONFIG))
        if not imu.get_snapshot().get("running") and not imu.start():
            out["ok"] = False
            out["errors"].append("imu_start_failed")
            return out

        ms_cfg = dict(FUSION_FEATURE_CONFIG)
        ms_cfg["observe_only"] = False
        ms_cfg["min_state_hold_ms"] = 600
        motion_state = VehicleMotionStateService(config=ms_cfg)
        start_ms = utime.ticks_ms()
        log_info(
            "[THRESHOLD_STATE_TEST] loop start tick={}ms print={}ms".format(
                int(tick_ms), int(print_every_ms)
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
            motion_state.run_cycle(imu.get_snapshot())
            out["samples"] += 1

            if utime.ticks_diff(now, last_print_ms) >= int(print_every_ms):
                imu_snap = imu.get_snapshot()
                ms_snap = motion_state.get_snapshot()

                hl = _safe_float(imu_snap.get("harsh_last_lin_mag"))
                il = _safe_float(imu_snap.get("impact_last_lin_mag"))
                ml = _safe_float(imu_snap.get("minor_last_lin_mag"))
                mm = hl if hl is not None else 0.0
                if il is not None and il > mm:
                    mm = il
                if ml is not None and ml > mm:
                    mm = ml

                log_info(
                    "[THRESHOLD_STATE_TEST] imu_irq_state={} feature={} vehicle={} move_mag={} harsh={} impact={} minor={}".format(
                        imu_snap.get("state"),
                        ms_snap.get("state"),
                        ms_snap.get("vehicle_state"),
                        _fmt_f(mm),
                        _fmt_f(hl),
                        _fmt_f(il),
                        _fmt_f(ml),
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
        log_warn("[THRESHOLD_STATE_TEST] interrupted")
        return out
    except Exception as e:
        out["ok"] = False
        out["errors"].append("exception:{}".format(e))
        log_error("[THRESHOLD_STATE_TEST] exception: {}".format(e))
        return out
    finally:
        try:
            if imu is not None:
                imu.stop()
        except Exception:
            pass


def main():
    log_info("[THRESHOLD_STATE_TEST] start (IMU vs feature vs VehicleState)")
    _init_power_if_needed()
    if not _self_check():
        return {"ok": False, "errors": ["self_check_failed"]}
    ret = run_test(
        run_seconds=RUN_SECONDS,
        tick_ms=TICK_MS,
        print_every_ms=PRINT_EVERY_MS,
        feed_wdt=TEST_FEED_WDT,
    )
    log_info("[THRESHOLD_STATE_TEST] result={}".format(ret))
    return ret


if __name__ == "__main__" or __name__ == "main":
    main()
