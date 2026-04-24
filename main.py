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
from service.report_queue import report_queue_flush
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

    log_info("Vehicle tracker ready. Waiting for events...")

    last_tick_print = utime.time()

    if _ota_reload_lock_pending:
        release_ota_reload_lock_after_boot()

    while True:
        try:
            wd.tick_main()
            _loop_start_ms = utime.ticks_ms()
            if try_inplace_ota_reload_in_loop(wd, mqtt_client):
                return

            _t = utime.ticks_ms()
            app.run_cycle()
            _log_slow_stage("PositioningApp.run_cycle", _t)

            _t = utime.ticks_ms()
            bat_app.run_cycle()
            _log_slow_stage("BatteryApp.run_cycle", _t)

            _t = utime.ticks_ms()
            vehicle_motion_app.run_cycle()
            _log_slow_stage("VehicleMotionApp.run_cycle", _t)

            _t = utime.ticks_ms()
            vehicle_policy_service.run_cycle()
            _log_slow_stage("VehicleRuntimePolicyService.run_cycle", _t)

            _t = utime.ticks_ms()
            hb_app.run_cycle()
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
                    _t = utime.ticks_ms()
                    report_queue_flush(mqtt_client)
                    _log_slow_stage("report_queue_flush", _t)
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
