"""
实车 / 实机测试：车辆状态机（driving / stopped / parked）+ IMU 剧烈事件。

依赖与 main 一致：usr.service.* 在设备 PYTHONPATH 上。

用法（设备上）：
  import vehicle_motion_harsh_test
  vehicle_motion_harsh_test.main()

或复制到 tools 目录后由入口加载执行。

说明：
- VehicleStateMachineService 使用较短门槛便于观察 parked（可调 TEST_STOP_TO_PARKED_MS）。
- ImuMotionService 开启健康轮询，便于无中断线时仍能收到 motion/stationary。
- 剧烈事件仅在 IMU 为 moving 时采样；实车可晃设备或短距离加速/制动触发。
- moving_confirm_ms：any_motion 后需持续该时长才发布 moving；实车可对比 300 / 500 / 800 ms。
"""

import utime

from usr.service.event_mesh import subscribe
from usr.service.imu_motion_service import ImuMotionService
from usr.service.vehicle_state_machine_service import VehicleStateMachineService
from usr.utils.logger import log_info, log_warn, log_error

# =0 无限循环；>0 运行指定秒数后退出
RUN_SECONDS = 0

# 主循环周期（毫秒）
TICK_MS = 100

# 测试用：stopped -> parked 等待时间（毫秒）。正式环境常为 180000。
TEST_STOP_TO_PARKED_MS = 15000

# 状态机最短驻留（毫秒），略低于正式默认以加快切换观察
TEST_MIN_STATE_HOLD_MS = 1000

# IMU：any_motion → moving 的时间确认（毫秒）。<=0 表示立即 moving（旧行为）。
# 实车标定建议对比：300（略敏感）、500（折中）、800（更稳、略迟）。
TEST_MOVING_CONFIRM_MS = 200

# 车辆状态机：连续收到几次 moving 才 driving（与 moving_confirm_ms 叠加，越大约稳）
TEST_MOVING_CONFIRM_EVENTS = 1

# 稳定模式：事件日志节流（毫秒），避免剧烈晃动时串口打印风暴
EVENT_LOG_THROTTLE_MS = 1200
_last_harsh_log_ms = 0
_last_impact_log_ms = 0


def _on_vehicle_state_changed(topic, msg):
    if not isinstance(msg, dict):
        return
    log_info(
        "[VEH_HARSH_TEST] VehicleState {} -> {} ({})".format(
            msg.get("old_state"),
            msg.get("new_state"),
            msg.get("reason"),
        )
    )


def _on_harsh_event(topic, msg):
    global _last_harsh_log_ms
    if not isinstance(msg, dict):
        return
    now = utime.ticks_ms()
    if utime.ticks_diff(now, _last_harsh_log_ms) < EVENT_LOG_THROTTLE_MS:
        return
    _last_harsh_log_ms = now
    mag = msg.get("lin_mag_mps2")
    try:
        mag_s = "{:.2f}".format(float(mag))
    except Exception:
        mag_s = str(mag)
    log_info(
        "[VEH_HARSH_TEST] HarshEvent |a_lin|={} m/s2".format(mag_s)
    )


def _on_impact_event(topic, msg):
    global _last_impact_log_ms
    if not isinstance(msg, dict):
        return
    now = utime.ticks_ms()
    if utime.ticks_diff(now, _last_impact_log_ms) < EVENT_LOG_THROTTLE_MS:
        return
    _last_impact_log_ms = now
    mag = msg.get("lin_mag_mps2")
    try:
        mag_s = "{:.2f}".format(float(mag))
    except Exception:
        mag_s = str(mag)
    log_warn(
        "[VEH_HARSH_TEST] ImpactEvent |a_lin|={} m/s2 state={}".format(
            mag_s, msg.get("state")
        )
    )


def run_test(
    run_seconds=0,
    stop_to_parked_ms=15000,
    tick_ms=100,
    moving_confirm_ms=None,
    moving_confirm_events=None,
):
    if moving_confirm_ms is None:
        moving_confirm_ms = TEST_MOVING_CONFIRM_MS
    if moving_confirm_events is None:
        moving_confirm_events = TEST_MOVING_CONFIRM_EVENTS
    out = {
        "ok": True,
        "vehicle_final": None,
        "motion_final": None,
        "errors": [],
    }
    vsm = None
    imu = None
    try:
        subscribe("VehicleState/Changed", _on_vehicle_state_changed)
        # 与 ImuMotionService 一致，只订 Vehicle 侧，避免与 Motion/HarshEvent 重复打印
        subscribe("Vehicle/HarshEvent", _on_harsh_event)
        subscribe("Vehicle/ImpactEvent", _on_impact_event)

        vsm = VehicleStateMachineService(
            config={
                "moving_confirm_events": int(moving_confirm_events),
                "stationary_confirm_events": 2,
                "min_state_hold_ms": TEST_MIN_STATE_HOLD_MS,
                "stop_to_parked_delay_ms": int(stop_to_parked_ms),
            }
        )

        imu = ImuMotionService(
            config={
                "enabled": True,
                "enable_power_prepare": True,
                "use_wakeup": False,
                "enable_health_check_poll": True,
                "health_check_interval_ms": 200,
                "degraded_poll_interval_ms": 200,
                "moving_confirm_ms": int(moving_confirm_ms),
                "enable_harsh_event": True,
                "harsh_only_when_moving": True,
                "harsh_lin_mag_threshold_mps2": 30.0,
                # 稳定模式：降低采样负载并拉长冷却，避免事件风暴
                "harsh_burst_samples": 6,
                "harsh_sample_gap_ms": 6,
                "harsh_cooldown_ms": 12000,
                # 上一轮触发后，需有一轮 burst 峰值低于该值才允许再报（抑制持续微振刷屏）
                "harsh_rearm_quiet_mps2": 8.0,
                "enable_impact_event": True,
                "impact_lin_mag_threshold_mps2": 50.0,
                "impact_burst_samples": 5,
                "impact_sample_gap_ms": 4,
                "impact_cooldown_ms": 15000,
                "impact_rearm_quiet_mps2": 12.0,
            }
        )

        if not imu.get_snapshot().get("running") and not imu.start():
            out["ok"] = False
            out["errors"].append("imu_start_failed")
            return out

        log_info(
            "[VEH_HARSH_TEST] loop start parked_delay={}ms tick={}ms".format(
                stop_to_parked_ms, tick_ms
            )
        )

        start_ms = utime.ticks_ms()
        while True:
            now = utime.ticks_ms()
            imu.run_cycle()
            vsm.run_cycle()

            if int(run_seconds) > 0:
                if utime.ticks_diff(now, start_ms) >= int(run_seconds * 1000):
                    break

            utime.sleep_ms(max(20, int(tick_ms)))

        out["vehicle_final"] = vsm.get_snapshot().get("state")
        out["motion_final"] = imu.get_snapshot().get("state")
        log_info(
            "[VEH_HARSH_TEST] done vehicle={} motion={}".format(
                out["vehicle_final"], out["motion_final"]
            )
        )
        return out
    except KeyboardInterrupt:
        log_warn("[VEH_HARSH_TEST] interrupted")
        out["ok"] = False
        out["errors"].append("keyboard_interrupt")
        return out
    except Exception as e:
        out["ok"] = False
        out["errors"].append("exception:{}".format(e))
        log_error("[VEH_HARSH_TEST] exception: {}".format(e))
        return out
    finally:
        try:
            if imu is not None:
                imu.stop()
        except Exception:
            pass


def main():
    log_info("[VEH_HARSH_TEST] start (subscribe + IMU + VehicleStateMachine)")
    ret = run_test(
        run_seconds=RUN_SECONDS,
        stop_to_parked_ms=TEST_STOP_TO_PARKED_MS,
        tick_ms=TICK_MS,
        moving_confirm_ms=TEST_MOVING_CONFIRM_MS,
        moving_confirm_events=TEST_MOVING_CONFIRM_EVENTS,
    )
    log_info("[VEH_HARSH_TEST] result={}".format(ret))
    return ret


if __name__ == "__main__" or __name__ == "main":
    main()
