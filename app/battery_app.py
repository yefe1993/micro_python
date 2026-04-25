import utime
import ujson
try:
    import uos
except Exception:
    uos = None
from service.event_mesh import publish_sync
from service.device_info import get_device_id
from service.cycle_log_service import record_charging_start, record_charging_end
from usr.utils.logger import log_info, log_debug, log_warn, log_error
from usr.utils.timeutil import rtc_unix_ts
from usr.utils.cbor_min import dumps as cbor_dumps


class BatteryApp:
    """
    电量上报应用
    负责定时上报电量百分比
    """

    def __init__(self, mqtt_client):
        self.mqtt = mqtt_client
        
        self._mqtt_report_enabled = False
        
        self._chg_report_enabled = True

        
        self.waiting_for_stable = False
        self.stable_start_time = 0
        self.stabilize_duration = 10  

        
        
        self._chg_debounce_s = 10
        self._pending_charging_status = None
        self._pending_chg_since_ts = 0

        
        try:
            self.last_charging_status = publish_sync("getChargingStatus")
        except:
            self.last_charging_status = False

        
        self._low_bat_ps_threshold = 25
        self._low_bat_ps_restore_threshold = 30
        self._low_bat_ps_triggered = False
        self._low_bat_check_interval_s = 30
        self._low_bat_last_check_ts = 0
        
        self._reg_flag_path = "/usr/.registered_flag"

        log_info("[BatteryApp] Initialized")

    def _is_registered(self):
        if uos is None:
            return False
        try:
            uos.stat(self._reg_flag_path)
            return True
        except Exception:
            return False

    def run_cycle(self):
        """
        主循环周期性调用方法
        """
        
        
        try:
            current = bool(publish_sync("getChargingStatus"))
            prev = bool(self.last_charging_status)

            
            
            if current == prev:
                self._pending_charging_status = None
                self._pending_chg_since_ts = 0
            else:
                now_ts = utime.time()
                
                if (
                    self._pending_charging_status is None
                    or self._pending_charging_status != current
                ):
                    self._pending_charging_status = current
                    self._pending_chg_since_ts = now_ts
                
                elif now_ts - int(self._pending_chg_since_ts or 0) >= int(
                    self._chg_debounce_s
                ):
                    self.last_charging_status = current
                    self._pending_charging_status = None
                    self._pending_chg_since_ts = 0

                    
                    self._report_charging_change(current)
                    try:
                        if current:
                            record_charging_start(module="battery_app")
                        else:
                            record_charging_end(module="battery_app")
                    except Exception:
                        pass

                    
                    if current:
                        self.waiting_for_stable = False
                        self.stable_start_time = 0
                    
                    else:
                        self.waiting_for_stable = True
                        self.stable_start_time = utime.time()

            
            if self.waiting_for_stable and (
                utime.time() - self.stable_start_time >= self.stabilize_duration
            ):
                self.waiting_for_stable = False
                self.stable_start_time = 0
                self._report_status_once()
                log_info("[BatteryApp] Charge end stabilized, report one bat payload")

            
            try:
                now = utime.time()
                if int(now - int(self._low_bat_last_check_ts or 0)) >= int(
                    self._low_bat_check_interval_s
                ):
                    self._low_bat_last_check_ts = now

                    
                    if not bool(self.last_charging_status):
                        bat_info = publish_sync("getSysBatt")
                        percent = None
                        if isinstance(bat_info, (list, tuple)) and len(bat_info) >= 2:
                            try:
                                percent = int(bat_info[1])
                            except Exception:
                                percent = None

                        if percent is not None:
                            
                            if self._low_bat_ps_triggered and percent >= int(
                                self._low_bat_ps_restore_threshold
                            ):
                                self._low_bat_ps_triggered = False

                            if (not self._low_bat_ps_triggered) and percent <= int(
                                self._low_bat_ps_threshold
                            ):
                                cur_mode = None
                                try:
                                    cur_mode = publish_sync("System/GetMode", None)
                                except Exception:
                                    cur_mode = None
                                if isinstance(cur_mode, str):
                                    cur_mode = cur_mode.strip()
                                
                                if not self._is_registered():
                                    if cur_mode != "Registration Model":
                                        try:
                                            publish_sync(
                                                "System/SetMode", "Registration Model"
                                            )
                                            log_warn(
                                                "[BatteryApp] Not registered yet, force keep Registration Model (skip low-battery power_saving)"
                                            )
                                        except Exception:
                                            pass
                                    
                                    return
                                
                                if cur_mode != "power_saving":
                                    try:
                                        publish_sync("System/SetMode", "power_saving")
                                        self._low_bat_ps_triggered = True
                                        log_warn(
                                            "[BatteryApp] Low battery ({}%), switch to power_saving".format(
                                                percent
                                            )
                                        )
                                    except Exception:
                                        pass
            except Exception:
                pass
        except Exception:
            pass
        return

    def _report_charging_change(self, is_charging):
        """
        上报充电状态变更
        与心跳一致：{"t":"chg", "d":{...}}
        """
        
        status = 1 if is_charging else 0

        ts = rtc_unix_ts()
        payload = {"d": {"device_id": get_device_id(), "charging": status}, "t": "chg"}
        payload["ts"] = ts

        log_info(
            "[BatteryApp] Charging status changed: {}".format(
                "Charging" if is_charging else "Not Charging"
            )
        )

        if self._chg_report_enabled and self.mqtt:
            self.mqtt.publish_telemetry(cbor_dumps(payload))

    def _report_status(self):
        """
        执行数据上报
        """
        try:
            
            bat_info = publish_sync("getSysBatt")

            if bat_info:
                percent = bat_info[1]

                ts = rtc_unix_ts()
                payload = {
                    "d": {
                        "device_id": get_device_id(),
                        "battery": bat_info[1],
                        "mv": bat_info[0],
                    },
                    "t": "bat",
                }
                payload["ts"] = ts

                
                if self._mqtt_report_enabled and self.mqtt:
                    self.mqtt.publish_telemetry(cbor_dumps(payload))
                    log_info(
                        "[BatteryApp] Reported: {}%, {}mV".format(
                            bat_info[1], bat_info[0]
                        )
                    )
            else:
                log_warn("[BatteryApp] Failed to get battery info")

        except Exception as e:
            log_error("[BatteryApp] Report error:", e)

    def _report_status_once(self):
        """
        强制上报一次 bat（用于充电结束后的电压回落补报）
        不受 _mqtt_report_enabled 开关影响，避免改变心跳节奏。
        """
        try:
            bat_info = publish_sync("getSysBatt")
            if not (isinstance(bat_info, (list, tuple)) and len(bat_info) >= 2):
                log_warn(
                    "[BatteryApp] Charge-end bat report skipped: invalid battery data"
                )
                return

            ts = rtc_unix_ts()
            payload = {
                "d": {
                    "device_id": get_device_id(),
                    "battery": bat_info[1],
                    "mv": bat_info[0],
                },
                "t": "bat",
            }
            payload["ts"] = ts

            if self.mqtt:
                self.mqtt.publish_telemetry(cbor_dumps(payload))
                log_info(
                    "[BatteryApp] Charge-end reported: {}%, {}mV".format(
                        bat_info[1], bat_info[0]
                    )
                )
        except Exception as e:
            log_error("[BatteryApp] Charge-end report error:", e)
