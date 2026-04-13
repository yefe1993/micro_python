"""
OTA 与主流程相关的启动/清理/原地重载逻辑（从 main 抽出，便于阅读与单测）。
"""
import gc
import utime
import ujson
import uos

from driver.power_manager import PowerManager
from service.event_mesh import publish_sync
from service.device_info import get_device_id
from service.report_queue import report_queue_refresh_quality
from usr.utils.logger import log_info, log_warn, log_error
from usr.utils.timeutil import rtc_unix_ts
from usr.utils.cbor_min import dumps as cbor_dumps


def is_ota_reload_lock_pending():
    try:
        import uos as _uos_marker

        try:
            _uos_marker.stat("/usr/.ota_reload_lock_pending")
            return True
        except Exception:
            return False
    except Exception:
        return False


def apply_boot_auto_sleep_policy():
    """
    上电时根据 OTA 重载锁决定是否推迟自动休眠。
    若本函数返回 True，表示处于 OTA 重载保活窗口，调用方勿在此刻 enable auto sleep。
    """
    pending = is_ota_reload_lock_pending()
    if not pending:
        PowerManager.enable_auto_sleep(True)
    else:
        log_info("[System] OTA reload: defer auto-sleep during initialization")
    return pending


def init_ota_app_safely(mqtt_client, ota_app_cls):
    """构造 OTAApp；失败仅打日志。"""
    log_info("Init OTAApp...")
    try:
        ctor = ota_app_cls
        if not callable(ctor):
            log_error(
                "[System] OTAApp is not callable: {} ({})".format(ctor, type(ctor))
            )
            return
        ctor(mqtt_client)
    except Exception as e:
        log_error("[System] OTAApp init failed: {}".format(e))


def report_version_on_boot(mqtt_client, app_version):
    """连上 MQTT 后上报 ver，便于云端识别固件与模式。"""
    try:
        device_id = get_device_id()
        ts = rtc_unix_ts()
        try:
            ver_mode = publish_sync("System/GetMode", None)
        except Exception:
            ver_mode = None
        if not isinstance(ver_mode, str):
            ver_mode = ""
        ver_d = {"device_id": device_id, "version": app_version, "mode": ver_mode}
        ver_payload = {"d": ver_d, "t": "ver"}
        ver_payload["ts"] = ts
        report_queue_refresh_quality(mqtt_client)
        mqtt_client.publish_telemetry(cbor_dumps(ver_payload))
        log_info(
            "[System] Version reported: device_id={}, version={}, mode={}, ts={}".format(
                device_id, app_version, ver_mode, ts
            )
        )
    except Exception as e:
        log_error("[System] Version report failed:", e)


def post_ota_startup_maintenance(rollback_service):
    """
    启动时：清理回滚元数据、若存在临时 OTA 包则备份为 previous、写成功标记、蜂鸣；
    并清理 ota_temp 残留。
    """
    try:
        if rollback_service:
            rollback_service.clear_rollback()
            rollback_service.delete_backup_after_success()

        _src = "/usr/ota_temp/update.tar.gz"
        _dst = "/usr/ota_backup/previous.tar.gz"
        try:
            uos.stat(_src)
            try:
                uos.mkdir("/usr/ota_backup")
            except OSError:
                pass
            with open(_src, "rb") as f_in:
                with open(_dst, "wb") as f_out:
                    while True:
                        buf = f_in.read(1024)
                        if not buf:
                            break
                        f_out.write(buf)
            try:
                uos.remove(_src)
            except OSError:
                pass
            try:
                with open("/usr/.ota_success_flag", "w") as f:
                    f.write(str(utime.time()))
            except Exception:
                pass
            try:
                publish_sync("Buzzer/multiple", [3, 0.2])
            except Exception:
                pass
        except OSError:
            pass
        try:
            if rollback_service:
                rollback_service.clean_failed_ota_artifacts()
        except Exception:
            pass
    except Exception as e:
        log_error("[System] Clear rollback meta failed:", e)


def release_ota_reload_lock_after_boot():
    """OTA 原地重载后的保活窗口结束：删锁、放 WakeLock、恢复自动休眠。"""
    try:
        import uos as _uos_rel

        try:
            _uos_rel.remove("/usr/.ota_reload_lock_pending")
        except Exception:
            pass
    except Exception:
        pass
    try:
        PowerManager.release_wakelock("OTA_RELOAD_LOCK")
    except Exception:
        pass
    try:
        PowerManager.enable_auto_sleep(True)
    except Exception:
        pass


def try_inplace_ota_reload_in_loop(wd, mqtt_client):
    """
    主循环内：若存在重载标志或 OTA 模块请求重载，则清模块、重载 main。
    返回 True 表示已触发重载（当前 main() 应 return）。
    """
    try:
        import uos as _uos_reload
        import usys

        _pending_reload = False
        try:
            _uos_reload.stat("/usr/.ota_reload_pending")
            _pending_reload = True
        except OSError:
            pass
        from app import ota_app as _ota_mod

        if not _pending_reload and not getattr(
            _ota_mod, "REQUEST_RELOAD_AFTER_OTA", False
        ):
            return False

        log_info("[System] OTA success, reloading app in place (no power cycle)...")
        try:
            wd.tick_main()
        except Exception:
            pass
        try:
            PowerManager.enable_auto_sleep(False)
        except Exception:
            pass
        try:
            PowerManager.acquire_wakelock("OTA_RELOAD_LOCK")
        except Exception:
            pass
        try:
            with open("/usr/.ota_reload_lock_pending", "w") as _pf:
                _pf.write("1")
        except Exception:
            pass
        if mqtt_client:
            try:
                mqtt_client.stop()
            except Exception:
                pass
        try:
            wd.tick_main()
        except Exception:
            pass
        _mods = getattr(usys, "modules", None)
        if _mods is not None:
            for _k in list(_mods.keys()):
                if _k == "driver.power_manager":
                    continue
                if (
                    _k == "app"
                    or _k.startswith("app.")
                    or _k == "service"
                    or _k.startswith("service.")
                    or _k == "driver"
                    or _k.startswith("driver.")
                ):
                    try:
                        del _mods[_k]
                    except Exception:
                        pass
        gc.collect()
        if _mods is not None:
            try:
                del _mods["main"]
            except Exception:
                pass
        try:
            _uos_reload.remove("/usr/.ota_reload_pending")
        except Exception:
            pass
        import main as _root_main

        try:
            import app.ota_app as _ota_fresh

            _ota_fresh.REQUEST_RELOAD_AFTER_OTA = False
        except Exception:
            pass
        _root_main.main()
        return True
    except Exception as e:
        log_warn("[System] OTA reload check failed: {}".format(e))
        return False
