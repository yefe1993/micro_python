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
from service.event_mesh import publish_sync
from service.ship_mode import is_ship_sleep, clear_ship_sleep
from usr.utils.logger import log_info, log_debug, log_warn, log_error
from service.mode_service import ModeService
from service.gnss_fix_profile_service import GnssFixProfileService
from service.vehicle_runtime_policy_service import VehicleRuntimePolicyService
from app.heartbeat_app import HeartbeatApp
from service.triple_watchdog import (
    TripleWatchdog,
    default_mqtt_idle_seconds,
    _safe_reset,
)
from service.report_queue import report_queue_flush_nonblocking
from service.boot_guard import boot_guard_on_boot, in_protection_mode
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

    basic_events = BasicEventService()

    # -------------------------------------------------------------------------
    # 出厂物流沉睡（读到这里：先看 service/ship_mode.py 顶部中文说明）
    #
    # 要点：
    #   1）产线在 /usr 下创建 ship_mode.py 里的 SHIP_FLAG_PATH 文件 → 本机进入沉睡分支。
    #   2）必须先跑完 BasicEventService()，才有充电检测（getChargingStatus，见 driver/battery.py WAKEUP0）。
    #   3）用户将磁吸座 CN3 接到充电器（WAKEUP0 为低）且 is_charging=True → 删标志文件 → _safe_reset()（无 machine.reset 时用 Power.powerRestart），
    #      下次启动会从头执行 main，后面 ModeService、mqtt_start 等照常跑。
    #   4）若删文件失败，不反复 reset，而是打日志后继续启动，避免设备锁死在循环里。
    #   5）等待激活时：pm.autosleep(1) + 停电池 30s 定时器 + WAKEUP0 边沿置位，主线程再清标志/复位；
    #      实际底电流还受蜂窝/USB 等硬件状态约束，见 ship_mode 文档说明。
    # -------------------------------------------------------------------------
    if is_ship_sleep():
        try:
            charging = bool(publish_sync("getChargingStatus", None))
        except Exception:
            charging = False

        if charging:
            log_info("[Ship] 已检测到磁吸充电（WAKEUP0），退出出厂沉睡并重置…")
            if clear_ship_sleep():
                _safe_reset()
            else:
                log_warn("[Ship] 无法删除沉睡标志，改为继续正常启动（避免变砖）")
        else:
            log_info(
                "[Ship] 出厂沉睡：不启动联网/GNSS。请将磁吸座接充电器（CN3/WAKEUP0），激活后将自动重启。"
            )
            try:
                try:
                    import pm

                    pm.autosleep(1)
                except Exception:
                    pass
                try:
                    basic_events.battery.pause_periodic_update_for_ship()
                    if not basic_events.battery.arm_ship_wakeup_listener():
                        log_warn(
                            "[Ship] WAKEUP0 边沿监听未启用，仅轮询 getChargingStatus（唤醒仍可用）"
                        )
                except Exception as e:
                    log_warn("[Ship] 低功耗武装失败: {}".format(e))
                while True:
                    utime.sleep_ms(500)
                    try:
                        chg = bool(publish_sync("getChargingStatus", None))
                    except Exception:
                        chg = False
                    edge = False
                    try:
                        edge = basic_events.battery.take_ship_wakeup_edge()
                    except Exception:
                        edge = False
                    if chg or edge:
                        if not chg:
                            try:
                                chg = bool(publish_sync("getChargingStatus", None))
                            except Exception:
                                chg = False
                        if chg:
                            log_info("[Ship] 检测到充电，退出出厂沉睡并重置…")
                            if clear_ship_sleep():
                                _safe_reset()
                            else:
                                log_warn(
                                    "[Ship] 无法删除沉睡标志，改为继续正常启动（避免变砖）"
                                )
                            break
            finally:
                try:
                    basic_events.battery.disarm_ship_wakeup_listener()
                except Exception:
                    pass
                try:
                    basic_events.battery.resume_periodic_update_after_ship()
                except Exception:
                    pass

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

            loop_sleep_ms = 500
            try:
                loop_sleep_ms = int(vehicle_motion_app.get_recommended_loop_sleep_ms())
            except Exception:
                loop_sleep_ms = 500
            if loop_sleep_ms < 50:
                loop_sleep_ms = 50
            if protect_mode and loop_sleep_ms < 500:
                loop_sleep_ms = 500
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
