import gc
import utime
import machine
import usys


if "/usr" not in usys.path:
    usys.path.append("/usr")

from app.battery_app import BatteryApp
from app.mqtt_client import mqtt_start
from driver.power_manager import PowerManager
from app.positioning_app import PositioningApp
from app.vehicle_motion_app import VehicleMotionApp
from service.locator_service import LocatorService
from service.basic_event_service import BasicEventService
from usr.utils.logger import log_info, log_debug, log_warn, log_error
from service.mode_service import ModeService
from service.gnss_fix_profile_service import GnssFixProfileService
from service.vehicle_runtime_policy_service import VehicleRuntimePolicyService
from app.heartbeat_app import HeartbeatApp
from service.triple_watchdog import TripleWatchdog, default_mqtt_idle_seconds
from service.report_queue import report_queue_flush_nonblocking
from service.boot_guard import boot_guard_on_boot, in_protection_mode
from service.event_mesh import publish_sync
from service.ota_lifecycle import (
    apply_boot_auto_sleep_policy,
    init_ota_app_safely,
    post_ota_startup_maintenance,
    release_ota_reload_lock_after_boot,
    report_version_on_boot,
    try_inplace_ota_reload_in_loop,
)


from app.ota_app import OTAApp, APP_VERSION

try:
    from service import rollback_service
except ImportError:
    rollback_service = None

_LOOP_STAGE_WARN_MS = 8000
# 主循环 sleep 串口诊断：间隔秒或 hint/sleep/车态/模式变化时打印，避免刷屏
_LOOP_DIAG_INTERVAL_S = 3


def _log_slow_stage(stage, start_ms, warn_ms=_LOOP_STAGE_WARN_MS):
    """主循环慢调用打点：仅在超过阈值时告警。"""
    try:
        cost = utime.ticks_diff(utime.ticks_ms(), start_ms)
    except Exception:
        return
    if cost >= int(warn_ms):
        log_warn("[Main][Slow] {} took {}ms (warn={}ms)".format(stage, cost, warn_ms))


def main():
    """
    程序入口
    初始化各项服务和应用
    """
    log_info("System starting...")
    try:
        from service.cycle_log_service import on_boot

        on_boot()
    except Exception:
        pass

    _ota_reload_lock_pending = apply_boot_auto_sleep_policy()

    try:
        machine.io_set_volt(1)
        utime.sleep(1)
        log_info("Hardware power initialized (IO Volt 1)")

        utime.sleep(1)
    except Exception as e:
        log_error("Error initializing power: {}".format(e))

    BasicEventService()

    ModeService(default_mode="Registration Model")

    locator = LocatorService()

    mqtt_client = mqtt_start()

    log_info("Init PositioningApp...")
    app = PositioningApp(mqtt_client)

    GnssFixProfileService()

    try:
        mqtt_client.sync_registered_runtime_state()
    except Exception:
        pass

    log_info("Init BatteryApp...")
    bat_app = BatteryApp(mqtt_client)

    hb_app = HeartbeatApp(mqtt_client)
    vehicle_motion_app = VehicleMotionApp(mqtt_client)
    vehicle_policy_service = VehicleRuntimePolicyService()

    wd = TripleWatchdog()
    wd.start_hw_wdt()
    wd.start_main_monitor()
    mqtt_idle_s = default_mqtt_idle_seconds(mqtt_client)

    init_ota_app_safely(mqtt_client, OTAApp)

    report_version_on_boot(mqtt_client, APP_VERSION)

    post_ota_startup_maintenance(rollback_service)

    boot_guard_on_boot()

    log_info("Vehicle tracker ready. Waiting for events...")

    last_tick_print = utime.time()
    _last_loop_diag_ts = 0
    _last_loop_diag_sig = None
    _last_pos_ts = 0
    _last_bat_ts = 0
    _last_motion_ts = 0
    _last_policy_ts = 0
    _last_hb_ts = 0
    _last_flush_ts = 0

    if _ota_reload_lock_pending:
        release_ota_reload_lock_after_boot()

    while True:
        try:
            wd.tick_main()
            _loop_start_ms = utime.ticks_ms()
            if try_inplace_ota_reload_in_loop(wd, mqtt_client):
                return

            now_s = utime.time()
            protect_mode = in_protection_mode()
            if protect_mode:
                pos_iv = 10
                bat_iv = 10
                motion_iv = 5
                policy_iv = 10
                hb_iv = 30
                flush_iv = 10
            else:
                pos_iv = 0
                bat_iv = 0
                motion_iv = 0
                policy_iv = 0
                hb_iv = 0
                flush_iv = 0

            if pos_iv == 0 or (now_s - _last_pos_ts) >= pos_iv:
                _t = utime.ticks_ms()
                try:
                    wd.mark_busy(120, reason="positioning_cycle")
                except Exception:
                    pass
                try:
                    app.run_cycle()
                finally:
                    try:
                        wd.clear_busy()
                    except Exception:
                        pass
                _last_pos_ts = now_s
                _log_slow_stage("PositioningApp.run_cycle", _t)

            if bat_iv == 0 or (now_s - _last_bat_ts) >= bat_iv:
                _t = utime.ticks_ms()
                bat_app.run_cycle()
                _last_bat_ts = now_s
                _log_slow_stage("BatteryApp.run_cycle", _t)

            if motion_iv == 0 or (now_s - _last_motion_ts) >= motion_iv:
                _t = utime.ticks_ms()
                vehicle_motion_app.run_cycle()
                _last_motion_ts = now_s
                _log_slow_stage("VehicleMotionApp.run_cycle", _t)

            if policy_iv == 0 or (now_s - _last_policy_ts) >= policy_iv:
                _t = utime.ticks_ms()
                vehicle_policy_service.run_cycle()
                _last_policy_ts = now_s
                _log_slow_stage("VehicleRuntimePolicyService.run_cycle", _t)

            if hb_iv == 0 or (now_s - _last_hb_ts) >= hb_iv:
                _t = utime.ticks_ms()
                hb_app.run_cycle()
                _last_hb_ts = now_s
                _log_slow_stage("HeartbeatApp.run_cycle", _t)

            if mqtt_client and not mqtt_client.connected:
                try:
                    wd.mark_busy(240, reason="mqtt_reconnect")
                except Exception:
                    pass
                try:
                    _t = utime.ticks_ms()
                    mqtt_client.try_reconnect()
                    _log_slow_stage("mqtt_client.try_reconnect", _t)

                    try:
                        _t = utime.ticks_ms()
                        mqtt_client.maybe_recover_network()
                        _log_slow_stage("mqtt_client.maybe_recover_network", _t)
                    except Exception:
                        pass
                finally:
                    try:
                        wd.clear_busy()
                    except Exception:
                        pass

            if mqtt_client and mqtt_client.connected:
                try:
                    if flush_iv == 0 or (now_s - _last_flush_ts) >= flush_iv:
                        _t = utime.ticks_ms()
                        report_queue_flush_nonblocking(mqtt_client)
                        _last_flush_ts = now_s
                        _log_slow_stage("report_queue_flush_nonblocking", _t)
                except Exception:
                    pass

            try:
                _t = utime.ticks_ms()
                wd.feed_all(mqtt_client, app, mqtt_idle_s)
                _log_slow_stage("wd.feed_all", _t)
            except Exception as _wde:
                log_warn("[Watchdog] feed_all failed: {}".format(_wde))


            # --- 主循环动态睡眠（功耗节拍）---
            # 1）motion_hint_ms：运动/IMU 侧建议的轮询周期（偏「采样跟上」）。
            # 2）loop_sleep_ms：由 VehicleRuntimePolicy 按模式/车辆态合并后的最终值（偏「整机省电」）。
            # 失败时策略优先退回 motion_hint，避免异常路径错误沿用上一次 loop_sleep_ms。
            loop_sleep_ms = 500
            motion_hint_ms = None
            try:
                mh = vehicle_motion_app.get_recommended_loop_sleep_ms()
                if mh is not None:
                    motion_hint_ms = int(mh)
            except Exception:
                motion_hint_ms = None

            try:
                loop_sleep_ms = int(
                    vehicle_policy_service.get_loop_sleep_ms(
                        motion_hint_ms=motion_hint_ms
                    )
                )
            except Exception:
                loop_sleep_ms = (
                    motion_hint_ms if motion_hint_ms is not None and motion_hint_ms >= 50 else 500
                )

            # 下限：防止过小 sleep 导致调度过密、看门狗/栈压力过大。
            if loop_sleep_ms < 50:
                loop_sleep_ms = 50

            # 保护模式：拉长周期降低负载
            if protect_mode and loop_sleep_ms < 500:
                loop_sleep_ms = 500

            # 串口调试：SSCOM 选正确 COM、115200 8N1；量产前删除或改长 _LOOP_DIAG_INTERVAL_S
            try:
                vs = publish_sync("VehicleState/Get", None)
            except Exception:
                vs = None
            if not isinstance(vs, str):
                vs = "?"
            try:
                md = publish_sync("System/GetMode", None)
            except Exception:
                md = None
            if not isinstance(md, str):
                md = "?"

            _hint_sig = motion_hint_ms if motion_hint_ms is not None else -1
            _sig = "{}|{}|{}|{}|{}".format(
                _hint_sig, loop_sleep_ms, vs, md, int(bool(protect_mode))
            )
            _now_d = utime.time()
            if (
                _sig != _last_loop_diag_sig
                or (_now_d - _last_loop_diag_ts) >= _LOOP_DIAG_INTERVAL_S
            ):
                _last_loop_diag_sig = _sig
                _last_loop_diag_ts = _now_d
                _hint_show = motion_hint_ms if motion_hint_ms is not None else "off"
                print(
                    "[LOOP_DIAG] hint_ms={} sleep_ms={} vehicle_state={} mode={} protect={}".format(
                        _hint_show,
                        loop_sleep_ms,
                        vs,
                        md,
                        int(bool(protect_mode)),
                    )
                )

            utime.sleep_ms(loop_sleep_ms)

            _log_slow_stage("main_loop(total-no-sleep)", _loop_start_ms, warn_ms=15000)

            if utime.time() - last_tick_print >= 30:
                gc.collect()
                log_debug("[System] Alive. Memory free: {} bytes".format(gc.mem_free()))
                last_tick_print = utime.time()
        except Exception as e:
            import usys

            log_error("[Main] Error in loop:")
            usys.print_exception(e)
            utime.sleep(1)


if __name__ == "__main__" or __name__ == "main":
    main()
