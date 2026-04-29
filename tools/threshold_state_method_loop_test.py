"""
现网阈值法对比脚本（IMU moving/stationary + VehicleState 状态机）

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
    from usr.service.vehicle_state_machine_service import VehicleStateMachineService
except Exception:
    from service.vehicle_state_machine_service import VehicleStateMachineService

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

VSM_CONFIG = {
    "moving_confirm_events": 1,
    "stationary_confirm_events": 1,
    "min_state_hold_ms": 600,
    "driving_enter_grace_ms": 15000,
}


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
        _ = VehicleStateMachineService
    except Exception as e:
        errs.append("VehicleStateMachineService_unavailable:{}".format(e))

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
    vsm = None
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

        vsm = VehicleStateMachineService(config=dict(VSM_CONFIG))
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
            vsm.run_cycle()
            out["samples"] += 1

            if utime.ticks_diff(now, last_print_ms) >= int(print_every_ms):
                imu_snap = imu.get_snapshot()
                vsm_snap = vsm.get_snapshot()

                hl = _safe_float(imu_snap.get("harsh_last_lin_mag"))
                il = _safe_float(imu_snap.get("impact_last_lin_mag"))
                ml = _safe_float(imu_snap.get("minor_last_lin_mag"))
                mm = hl if hl is not None else 0.0
                if il is not None and il > mm:
                    mm = il
                if ml is not None and ml > mm:
                    mm = ml

                log_info(
                    "[THRESHOLD_STATE_TEST] imu={} vsm={} move_mag={} harsh={} impact={} minor={} grace={}ms".format(
                        imu_snap.get("state"),
                        vsm_snap.get("state"),
                        _fmt_f(mm),
                        _fmt_f(hl),
                        _fmt_f(il),
                        _fmt_f(ml),
                        vsm_snap.get("config", {}).get("driving_enter_grace_ms"),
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
    log_info("[THRESHOLD_STATE_TEST] start (现网阈值法状态判定)")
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
