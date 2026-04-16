"""
纯 IMU 车辆状态测试脚本（不做仿真注入）。

说明：
1) 仅从 ImuMotionService 读取真实动静状态
2) 脚本内部将动静映射为 driving/stopped/parked
3) 只在状态发生变化时打印日志
"""

import utime

from usr.service.imu_motion_service import ImuMotionService
from usr.utils.logger import log_info, log_warn, log_error


# =0 无限循环；>0 运行指定秒数后自动结束
RUN_SECONDS = 0

# driving -> parked 连续静止时长门槛（毫秒）
PARKED_ENTER_DELAY_MS = 120000

# 循环周期
TICK_MS = 100

# 调试日志周期（毫秒），用于观察脚本是否在运行
HEARTBEAT_LOG_INTERVAL_MS = 5000

# any_motion → moving 的时间确认（毫秒）；<=0 立即 moving。实车可对比 300 / 500 / 800。
IMU_MOVING_CONFIRM_MS = 200


def run_vehicle_state_from_real_imu(
    run_seconds=0, parked_enter_delay_ms=120000, tick_ms=100
):
    out = {
        "ok": True,
        "final_state": "unknown",
        "changes": 0,
        "last_motion_state": None,
        "errors": [],
    }
    imu = None
    try:
        imu = ImuMotionService(
            config={
                "enabled": True,
                "enable_power_prepare": True,
                "use_wakeup": False,
                # 测试脚本使用兜底健康轮询，避免中断线未触发时一直 unknown。
                "enable_health_check_poll": True,
                "health_check_interval_ms": 200,
                "degraded_poll_interval_ms": 200,
                "moving_confirm_ms": int(IMU_MOVING_CONFIRM_MS),
            }
        )
        if not imu.start():
            out["ok"] = False
            out["errors"].append("imu_start_failed")
            return out

        log_info(
            "[VEH_STATE_REAL] imu.moving_confirm_ms={} (实车可试 300/500/800)".format(
                imu.get_snapshot().get("config", {}).get("moving_confirm_ms")
            )
        )

        vehicle_state = "unknown"
        stationary_since_ms = 0
        last_log_state = vehicle_state
        last_motion_state = None
        last_heartbeat_ms = utime.ticks_ms()
        out["changes"] = 0

        start_ms = utime.ticks_ms()
        while True:
            imu.run_cycle()
            motion_state = imu._state
            out["last_motion_state"] = motion_state
            now = utime.ticks_ms()

            if motion_state != last_motion_state:
                log_info(
                    "[VEH_STATE_REAL] motion change {} -> {}".format(
                        last_motion_state, motion_state
                    )
                )
                last_motion_state = motion_state

            if motion_state == ImuMotionService.STATE_MOVING:
                stationary_since_ms = 0
                vehicle_state = "driving"
            elif motion_state == ImuMotionService.STATE_STATIONARY:
                if stationary_since_ms <= 0:
                    stationary_since_ms = now
                    vehicle_state = "stopped"
                elif utime.ticks_diff(now, stationary_since_ms) >= int(
                    parked_enter_delay_ms
                ):
                    vehicle_state = "parked"
                else:
                    vehicle_state = "stopped"
            elif motion_state == ImuMotionService.STATE_FAULT:
                stationary_since_ms = 0
                vehicle_state = "unknown"

            if vehicle_state != last_log_state:
                out["changes"] += 1
                log_info(
                    "[VEH_STATE_REAL] change#{} {} -> {} (motion={})".format(
                        out["changes"], last_log_state, vehicle_state, motion_state
                    )
                )
                last_log_state = vehicle_state

            if utime.ticks_diff(now, last_heartbeat_ms) >= int(HEARTBEAT_LOG_INTERVAL_MS):
                left_ms = 0
                if stationary_since_ms > 0 and parked_enter_delay_ms > 0:
                    elapsed = utime.ticks_diff(now, stationary_since_ms)
                    left_ms = parked_enter_delay_ms - elapsed
                    if left_ms < 0:
                        left_ms = 0
                log_info(
                    "[VEH_STATE_REAL] heartbeat motion={} vehicle={} moving_confirm_ms={} "
                    "stopped_left_ms={} parked_left_ms={}".format(
                        motion_state,
                        vehicle_state,
                        imu.get_snapshot().get("config", {}).get("moving_confirm_ms"),
                        0 if vehicle_state == "stopped" else left_ms,
                        left_ms,
                    )
                )
                last_heartbeat_ms = now

            if int(run_seconds) > 0:
                if utime.ticks_diff(now, start_ms) >= int(run_seconds * 1000):
                    break

            utime.sleep_ms(max(20, int(tick_ms)))

        out["final_state"] = vehicle_state
        log_info(
            "[VEH_STATE_REAL] done final={} changes={} motion={}".format(
                out["final_state"], out["changes"], out["last_motion_state"]
            )
        )
        return out
    except KeyboardInterrupt:
        log_warn("[VEH_STATE_REAL] interrupted by user")
        out["final_state"] = "unknown"
        return out
    except Exception as e:
        out["ok"] = False
        out["errors"].append("exception:{}".format(e))
        log_error("[VEH_STATE_REAL] exception: {}".format(e))
        return out
    finally:
        try:
            if imu is not None:
                imu.stop()
        except Exception:
            pass


def main():
    log_info("[VEH_STATE_REAL] start")
    ret = run_vehicle_state_from_real_imu(
        run_seconds=RUN_SECONDS,
        parked_enter_delay_ms=PARKED_ENTER_DELAY_MS,
        tick_ms=TICK_MS,
    )
    log_info("[VEH_STATE_REAL] result={}".format(ret))
    return ret


if __name__ == "__main__" or __name__ == "main":
    main()

