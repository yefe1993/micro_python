import utime
import ujson
from service.event_mesh import publish_sync, subscribe
from service.device_info import get_device_id
from service.report_queue import report_queue_refresh_quality
from service.mode_constants import (
    MODE_REGISTRATION,
    MODE_POWER_SAVING,
    MODE_FIND_CAR,
)
from usr.utils.logger import log_info, log_debug, log_warn
from usr.utils.timeutil import rtc_unix_ts
from usr.utils.cbor_min import dumps as cbor_dumps


HB_INTERVAL_NORMAL_S = 60
HB_INTERVAL_POWER_SAVING_S = 120
HB_INTERVAL_FIND_CAR_S = 30

class HeartbeatApp:
    """
    车载终端定时心跳：
    - 上电后首次连上 MQTT 流程与周期上报一致（可经 TriggerNow 立即触发）
    - 周期：普通约 60s，省电 120s（仅按 System/GetMode）；注册模式同样用 60s
    - 载荷：t=hb，d 含 device_id、battery、mode；非注册模式另含 location
    - 注册模式（未绑定完成）：无 location 键；不触发定位、不查 LBS
    """

    def __init__(self, mqtt_client):
        self.mqtt = mqtt_client
        self._boot_report_sent = False
        self._last_report_ts = 0
        self._interval_override_s = None

        self._pending_hb = False
        self._pending_start_ts = 0
        self._pending_pos_running = False
        self._pending_pos_snapshot = None
        self._pending_wait_timeout_s = 45
        subscribe("Heartbeat/TriggerNow", self._on_trigger_now)
        subscribe("Heartbeat/SetIntervalOverride", self._on_set_interval_override)
        subscribe("Heartbeat/ClearIntervalOverride", self._on_clear_interval_override)

    def _on_trigger_now(self, topic, msg):
        try:
            if not self.mqtt:
                return False
            self._start_pending_hb()
            return True
        except Exception:
            return False

    def _in_registration_mode(self):
        try:
            m = publish_sync("System/GetMode")
        except Exception:
            return False
        return m == MODE_REGISTRATION

    @staticmethod
    def _sanitize_interval_s(v):
        try:
            x = int(v)
        except Exception:
            return None
        if x < 10:
            x = 10
        if x > 24 * 3600:
            x = 24 * 3600
        return x

    def _on_set_interval_override(self, topic, msg):
        iv = None
        if isinstance(msg, dict):
            iv = self._sanitize_interval_s(msg.get("interval_s"))
        else:
            iv = self._sanitize_interval_s(msg)
        if iv is None:
            return False
        self._interval_override_s = iv
        log_info("[HB] interval override set: {}s".format(iv))
        return True

    def _on_clear_interval_override(self, topic, msg):
        self._interval_override_s = None
        log_info("[HB] interval override cleared")
        return True

    def _interval_s(self):
        if self._interval_override_s is not None:
            return int(self._interval_override_s)
        try:
            mode = publish_sync("System/GetMode")
        except Exception as e:
            log_warn("[HB] GetMode failed, interval={}s:".format(HB_INTERVAL_NORMAL_S), e)
            return HB_INTERVAL_NORMAL_S
        if mode == MODE_POWER_SAVING:
            return HB_INTERVAL_POWER_SAVING_S
        if mode == MODE_FIND_CAR:
            return HB_INTERVAL_FIND_CAR_S
        return HB_INTERVAL_NORMAL_S

    def run_cycle(self):
        try:
            if not self.mqtt:
                return

            now = utime.time()

            if self._pending_hb:
                ready = True
                if self._pending_pos_running:
                    cur = None
                    try:
                        cur = publish_sync("Positioning/GetLast")
                    except Exception:
                        cur = None

                    if (
                        cur == self._pending_pos_snapshot
                        and (now - self._pending_start_ts)
                        < self._pending_wait_timeout_s
                    ):
                        ready = False
                    else:
                        ready = True

                if ready:
                    waited = now - self._pending_start_ts
                    if self._pending_pos_running:
                        log_info(
                            "[HB] Location ready (waited {}s). Sending heartbeat...".format(
                                waited
                            )
                        )
                    else:
                        log_info("[HB] Sending heartbeat...")
                    self._report_once(pos_running=self._pending_pos_running)
                    self._last_report_ts = now
                    self._pending_hb = False
                    self._boot_report_sent = True
                return

            if not self._boot_report_sent:
                self._start_pending_hb()
                return

            interval = self._interval_s()
            if self._last_report_ts == 0:
                if self._boot_report_sent:
                    self._last_report_ts = now
                return

            if now - self._last_report_ts >= interval:
                self._start_pending_hb()
        except Exception as e:
            log_warn("[HB] run_cycle failed (suppressed):", e)

    def _start_pending_hb(self):
        now = utime.time()
        self._pending_hb = True
        self._pending_start_ts = now

        if self._in_registration_mode():
            self._pending_pos_running = False
            self._pending_pos_snapshot = None
            log_debug("[HB] Registration mode: skip positioning / LBS for heartbeat.")
            return

        try:
            vehicle_state = publish_sync("VehicleState/Get", None)
        except Exception:
            vehicle_state = None
        if isinstance(vehicle_state, str) and vehicle_state == "parked":
            self._pending_pos_running = False
            self._pending_pos_snapshot = None
            log_debug("[HB] Parked state: skip positioning for heartbeat.")
            return

        try:
            self._pending_pos_running = bool(publish_sync("Positioning/GetRunning"))
        except Exception:
            self._pending_pos_running = False

        if self._pending_pos_running:
            try:
                self._pending_pos_snapshot = publish_sync("Positioning/GetLast")
            except Exception:
                self._pending_pos_snapshot = None
            try:
                publish_sync("Positioning/Trigger", True)
            except Exception:
                pass
            log_debug(
                "[HB] Trigger positioning then wait (timeout={}s).".format(
                    self._pending_wait_timeout_s
                )
            )
        else:
            self._pending_pos_snapshot = None
            log_debug("[HB] No positioning. Will report heartbeat directly.")

    @staticmethod
    def _normalize_location_dict(last_loc):
        if not isinstance(last_loc, dict):
            return last_loc
        try:
            if "ts" in last_loc:
                last_loc = dict(last_loc)
                last_loc.pop("ts", None)
        except Exception:
            pass
        try:
            loc_data = last_loc.get("data")
            if isinstance(loc_data, list):
                normalized = []
                for i, x in enumerate(loc_data):
                    if isinstance(x, float):
                        if i < 2:
                            normalized.append("{:.6f}".format(x))
                        else:
                            normalized.append("{:.2f}".format(x))
                    else:
                        normalized.append(x)
                last_loc["data"] = normalized
        except Exception:
            pass
        return last_loc

    def _read_location(self, pos_running):
        if self._in_registration_mode():
            return None
        last_loc = None
        try:
            last_loc = publish_sync("Positioning/GetLast")
        except Exception:
            last_loc = None
        if (not last_loc) and pos_running:
            try:
                last_loc = publish_sync("Positioning/GetLbsForHeartbeat")
            except Exception:
                last_loc = None
        if not last_loc:
            try:
                last_loc = publish_sync("Positioning/GetLbsForHeartbeat")
            except Exception:
                last_loc = None
        return self._normalize_location_dict(last_loc) if last_loc else None

    @staticmethod
    def _should_include_location(vehicle_state):
        if not isinstance(vehicle_state, str):
            return True
        return vehicle_state != "parked"

    def _report_once(self, pos_running=False):
        try:
            ts = rtc_unix_ts()
            device_id = get_device_id()

            bat_percent = None
            bat_info = None
            try:
                bat_info = publish_sync("getSysBatt")
            except Exception:
                bat_info = None
            if isinstance(bat_info, (list, tuple)) and len(bat_info) >= 2:
                bat_percent = bat_info[1]

            mode_str = None
            try:
                mode_str = publish_sync("System/GetMode")
            except Exception:
                mode_str = None
            if not isinstance(mode_str, str) or not mode_str:
                mode_str = "unknown"
            hb = {
                "device_id": device_id,
                "battery": bat_percent,
                "mode": mode_str,
            }
            if mode_str != MODE_REGISTRATION:
                vehicle_state = None
                try:
                    vehicle_state = publish_sync("VehicleState/Get")
                except Exception:
                    vehicle_state = None
                if not isinstance(vehicle_state, str) or not vehicle_state:
                    vehicle_state = "unknown"
                hb["vehicle_state"] = vehicle_state
                if self._should_include_location(vehicle_state):
                    hb["location"] = self._read_location(pos_running)

            payload = {"d": hb, "t": "hb"}
            payload["ts"] = ts
            try:
                log_debug("[HB] Payload:", ujson.dumps(payload))
            except Exception as e:
                log_warn("[HB] Payload dump failed:", e)
            report_queue_refresh_quality(self.mqtt)
            self.mqtt.publish_telemetry(cbor_dumps(payload))
        except Exception as e:
            log_warn("[HB] report_once failed (suppressed):", e)
            return
