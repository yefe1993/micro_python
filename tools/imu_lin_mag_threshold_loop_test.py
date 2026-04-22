"""
阈值标定：移动 / 晃动设备时，观察 ImuMotionService 各管线算出的 |a_lin| 峰值，
用于调整 harsh / impact / minor 的 *_lin_mag_threshold_mps2。

说明：
- 打印里的「harsh/impact/minor」只是服务内部三条**并行采样管线**的名字，
  不代表业务上已判定为「剧烈工况」；你关心的是 last_lin_mag 的数值范围。
- last_lin_mag：上一周期该管线突发采样里，线性加速度模长的峰值（m/s²）。
- threshold：当前配置里该管线的触发门槛；margin = threshold - last_lin_mag，
  表示距离「达到门槛」还差多少（标定时可看峰值再反推该设多少）。
- HARSH_ONLY_WHEN_MOVING=False 时，harsh 管线在 stationary 也会采样，
  便于你不动状态机也能持续看到 harsh 的 |a_lin|（I2C 占用更高）。

设备用法：
  import imu_lin_mag_threshold_loop_test
  imu_lin_mag_threshold_loop_test.main()
"""

import utime
import machine

from usr.service.imu_motion_service import ImuMotionService
from usr.utils.logger import log_info, log_warn, log_error

# 打印模式：
# - "brief"：短日志（推荐），只看移动相关核心值，避免串口行过长
# - "single"：只打 CHANNEL 对应的一条
# - "all"：同一行打出 harsh / impact / minor 三条
PRINT_MODE = "brief"

# PRINT_MODE=="single" 时有效：harsh / impact / minor
CHANNEL = "harsh"

# =0 无限循环；>0 运行指定秒数后退出
RUN_SECONDS = 0

# 主循环周期（毫秒）
TICK_MS = 200

# 日志输出节流（毫秒）
PRINT_EVERY_MS = 1000

# 使 harsh 在 stationary 也会执行采样，便于调试
HARSH_ONLY_WHEN_MOVING = False

# 测试脚本中是否主动喂 WDT
TEST_FEED_WDT = True
TEST_WDT_PERIOD_S = 120

# True：把三条阈值临时抬到极高、冷却加长，标定时几乎不发 Vehicle/* 事件，
# 只看 last_lin_mag；False：使用下面真实阈值（可能频繁触发事件）。
QUIET_CALIBRATION = True

# IMU 配置（可按需调整）
IMU_CONFIG = {
    "enabled": True,
    "enable_power_prepare": True,
    "use_wakeup": False,
    "enable_health_check_poll": True,
    "health_check_interval_ms": 200,
    "degraded_poll_interval_ms": 200,
    "moving_confirm_ms": 200,
    "stationary_confirm_ms": 30000,
    "enable_harsh_event": True,
    "harsh_only_when_moving": HARSH_ONLY_WHEN_MOVING,
    "harsh_lin_mag_threshold_mps2": 16.0,
    "harsh_burst_samples": 10,
    "harsh_sample_gap_ms": 4,
    "harsh_gravity_alpha": 0.96,
    "harsh_cooldown_ms": 2000,
    "harsh_rearm_quiet_mps2": 2.0,
    "enable_impact_event": True,
    "impact_lin_mag_threshold_mps2": 28.0,
    "impact_burst_samples": 10,
    "impact_sample_gap_ms": 3,
    "impact_gravity_alpha": 0.96,
    "impact_cooldown_ms": 2000,
    "impact_rearm_quiet_mps2": 2.5,
    "enable_minor_event": True,
    "minor_lin_mag_threshold_mps2": 4.8,
    "minor_burst_samples": 10,
    "minor_sample_gap_ms": 6,
    "minor_cooldown_ms": 5000,
    "minor_rearm_quiet_mps2": 2.0,
}


def _build_imu_config():
    cfg = dict(IMU_CONFIG)
    # 日志里展示的「目标阈值」（静默标定时内部会改成 999 避免误触发事件）
    ref_thresh = {
        "harsh_lin_mag_threshold_mps2": cfg.get("harsh_lin_mag_threshold_mps2"),
        "impact_lin_mag_threshold_mps2": cfg.get("impact_lin_mag_threshold_mps2"),
        "minor_lin_mag_threshold_mps2": cfg.get("minor_lin_mag_threshold_mps2"),
    }
    if QUIET_CALIBRATION:
        cfg["harsh_lin_mag_threshold_mps2"] = 999.0
        cfg["impact_lin_mag_threshold_mps2"] = 999.0
        cfg["minor_lin_mag_threshold_mps2"] = 999.0
        cfg["harsh_cooldown_ms"] = 86400000
        cfg["impact_cooldown_ms"] = 86400000
        cfg["minor_cooldown_ms"] = 86400000
    return cfg, ref_thresh


def _safe_float(v):
    try:
        return float(v)
    except Exception:
        return None


def _pick_keys(channel):
    c = (channel or "").lower()
    if c == "impact":
        return ("impact_last_lin_mag", "impact_lin_mag_threshold_mps2")
    if c == "minor":
        return ("minor_last_lin_mag", "minor_lin_mag_threshold_mps2")
    return ("harsh_last_lin_mag", "harsh_lin_mag_threshold_mps2")


def _fmt_lin(v):
    if v is None:
        return "None"
    try:
        return "{:.2f}".format(float(v))
    except Exception:
        return str(v)


def _pick_ref_threshold(cfg, ref_thresh, key):
    if QUIET_CALIBRATION and isinstance(ref_thresh, dict):
        return _safe_float(ref_thresh.get(key))
    return _safe_float(cfg.get(key))


def run_test(
    channel="harsh",
    run_seconds=0,
    tick_ms=200,
    print_every_ms=1000,
    feed_wdt=True,
    print_mode="single",
):
    pm = (print_mode or "single").lower()
    out = {"ok": True, "samples": 0, "channel": channel, "print_mode": pm, "errors": []}
    imu = None
    test_wdt = None

    last_key, threshold_key = _pick_keys(channel)
    log_channel = "{} ({})".format(channel, threshold_key)
    ref_thresh = None

    try:
        if feed_wdt:
            try:
                test_wdt = machine.WDT(int(TEST_WDT_PERIOD_S))
                log_info("[IMU_LIN_MAG_TEST] WDT feed enabled (period={}s)".format(int(TEST_WDT_PERIOD_S)))
            except Exception as e:
                log_warn("[IMU_LIN_MAG_TEST] WDT init failed: {}".format(e))

        log_warn("[IMU_LIN_MAG_TEST] ensure main.py is not running to avoid IMU/I2C contention")

        imu_cfg, ref_thresh = _build_imu_config()
        imu = ImuMotionService(config=imu_cfg)
        if not imu.get_snapshot().get("running") and not imu.start():
            out["ok"] = False
            out["errors"].append("imu_start_failed")
            return out

        start_ms = utime.ticks_ms()
        last_print_ms = 0
        peak_move_mag = 0.0
        log_info(
            "[IMU_LIN_MAG_TEST] loop start print_mode={} channel={} quiet_calib={} harsh_only_when_moving={} tick={}ms".format(
                pm,
                log_channel if pm == "single" else "all",
                QUIET_CALIBRATION,
                imu_cfg.get("harsh_only_when_moving"),
                int(tick_ms),
            )
        )

        while True:
            now = utime.ticks_ms()
            if test_wdt is not None:
                try:
                    test_wdt.feed()
                except Exception as e:
                    log_warn("[IMU_LIN_MAG_TEST] WDT feed failed: {}".format(e))

            imu.run_cycle()
            out["samples"] += 1

            if utime.ticks_diff(now, last_print_ms) >= int(print_every_ms):
                snap = imu.get_snapshot()
                cfg = snap.get("config") or {}
                state = snap.get("state")
                hl = _safe_float(snap.get("harsh_last_lin_mag"))
                il = _safe_float(snap.get("impact_last_lin_mag"))
                ml = _safe_float(snap.get("minor_last_lin_mag"))

                h_for_max = hl if hl is not None else 0.0
                i_for_max = il if il is not None else 0.0
                if i_for_max >= h_for_max:
                    move_mag = i_for_max
                    move_src = "impact"
                else:
                    move_mag = h_for_max
                    move_src = "harsh"

                if move_mag > peak_move_mag:
                    peak_move_mag = move_mag

                hth = _pick_ref_threshold(cfg, ref_thresh, "harsh_lin_mag_threshold_mps2")
                ith = _pick_ref_threshold(cfg, ref_thresh, "impact_lin_mag_threshold_mps2")
                mth = _pick_ref_threshold(cfg, ref_thresh, "minor_lin_mag_threshold_mps2")

                if pm == "brief":
                    log_info(
                        "[IMU_LIN_MAG_TEST] brief st={} move={}({}) peak={} ref_h={} ref_i={} minor={} ref_m={} q={}".format(
                            state,
                            _fmt_lin(move_mag),
                            move_src,
                            _fmt_lin(peak_move_mag),
                            _fmt_lin(hth),
                            _fmt_lin(ith),
                            _fmt_lin(ml),
                            _fmt_lin(mth),
                            QUIET_CALIBRATION,
                        )
                    )

                elif pm == "all":
                    log_info(
                        "[IMU_LIN_MAG_TEST] calib state={} |a_lin| m/s2: harsh={} impact={} minor={} (minor仅静止周期更新) | 参考阈值: harsh={} impact={} minor={} | quiet_calib={}".format(
                            state,
                            _fmt_lin(hl),
                            _fmt_lin(il),
                            _fmt_lin(ml),
                            _fmt_lin(hth),
                            _fmt_lin(ith),
                            _fmt_lin(mth),
                            QUIET_CALIBRATION,
                        )
                    )
                else:
                    threshold = _pick_ref_threshold(cfg, ref_thresh, threshold_key)
                    last_lin_mag = _safe_float(snap.get(last_key))

                    if last_lin_mag is None:
                        log_info(
                            "[IMU_LIN_MAG_TEST] pipeline={} state={} 参考阈值={} |a_lin|=None (首几轮重力估计初始化)".format(
                                log_channel,
                                state,
                                _fmt_lin(threshold) if threshold is not None else "N/A",
                            )
                        )
                    else:
                        margin = None if threshold is None else (threshold - last_lin_mag)
                        if margin is None:
                            margin_s = "N/A"
                        else:
                            margin_s = "{:.2f}".format(margin)
                        log_info(
                            "[IMU_LIN_MAG_TEST] pipeline={} state={} 参考阈值={} |a_lin|={} margin={} (margin=参考阈值-|a_lin|)".format(
                                log_channel,
                                state,
                                _fmt_lin(threshold) if threshold is not None else "N/A",
                                _fmt_lin(last_lin_mag),
                                margin_s,
                            )
                        )

                last_print_ms = now

            if int(run_seconds) > 0:
                if utime.ticks_diff(now, start_ms) >= int(run_seconds * 1000):
                    break

            utime.sleep_ms(max(20, int(tick_ms)))

        return out
    except KeyboardInterrupt:
        out["ok"] = False
        out["errors"].append("keyboard_interrupt")
        log_warn("[IMU_LIN_MAG_TEST] interrupted")
        return out
    except Exception as e:
        out["ok"] = False
        out["errors"].append("exception:{}".format(e))
        log_error("[IMU_LIN_MAG_TEST] exception: {}".format(e))
        return out
    finally:
        try:
            if imu is not None:
                imu.stop()
        except Exception:
            pass


def main():
    log_info("[IMU_LIN_MAG_TEST] start (阈值标定遥测，非业务工况判定)")
    ret = run_test(
        channel=CHANNEL,
        run_seconds=RUN_SECONDS,
        tick_ms=TICK_MS,
        print_every_ms=PRINT_EVERY_MS,
        feed_wdt=TEST_FEED_WDT,
        print_mode=PRINT_MODE,
    )
    log_info("[IMU_LIN_MAG_TEST] result={}".format(ret))
    return ret


if __name__ == "__main__" or __name__ == "main":
    main()
