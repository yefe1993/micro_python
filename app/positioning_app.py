import utime
import ujson
from service.event_mesh import subscribe, publish_sync
from service.mode_constants import MODE_FIND_CAR
from driver.lbs import LBS
from service.cycle_log_service import record_gnss_attempt, gnss_attempt_open
from service.gnss_sbas import is_nmea_dgps_like
from usr.utils.logger import log_info, log_debug, log_warn, log_error
from usr.utils.timeutil import rtc_unix_ts, rtc_unix_ts_int
from usr.utils.cbor_min import dumps as cbor_dumps


class PositioningApp:
    """
    定位业务应用层
    负责协调 GNSS、MQTT 和 LED/Buzzer
    实现定位采集；周期与心跳同步（由 Positioning/Trigger 触发）
    同时内置寻车模式：
    - mode=find_car 时保持 GNSS 常开
    - 有 GPS 信号时每 5 秒上报一次定位
    """

    FIND_CAR_REPORT_INTERVAL_S = 5
    FIND_CAR_KEEP_GNSS_INTERVAL_S = 2
    # 首帧 RMC/GGA 后短留窗，等与 GGA/RMC/V 决判对齐并合并速度与 fix_quality
    FIX_SETTLE_MS = 150

    def __init__(self, mqtt_client):
        """
        初始化定位业务
        :param mqtt_client: MQTT 客户端实例，用于数据上报
        """
        self.mqtt = mqtt_client
        
        self._mqtt_report_enabled = False
        self.lbs = LBS()
        self.running = False  
        self._last_location = None
        self._trigger_pending = False

        
        subscribe("Positioning/SetFixTimeout", self._on_set_fix_timeout)
        subscribe("Positioning/SetWarmHold", self._on_set_warm_hold)
        subscribe("Positioning/SetTtffDiag", self._on_set_ttff_diag)
        
        subscribe("Positioning/Start", self._on_service_enable)
        
        subscribe("Positioning/GetRunning", self._on_get_running)
        subscribe("Positioning/GetLast", self._on_get_last)
        
        subscribe("Positioning/GetLbsForHeartbeat", self._on_get_lbs_for_heartbeat)
        
        subscribe("Positioning/Trigger", self._on_trigger)
        subscribe("Positioning/LocOnce", self._on_loc_once)
        subscribe("GNSS/StartupMode", self._on_gnss_startup_mode)

        
        self.state = "IDLE"  
        self.fix_start_time = 0
        self.fix_timeout = 40  
        
        self.warm_hold_s = 5
        self._hold_until = 0
        
        self.ttff_diag_enabled = True
        self._fix_attempt_start = 0
        self.fail_count = 0  
        
        self._once = None

        self._hb_lbs_cache_uptime = 0
        self._hb_lbs_cache_ttl_s = 55  
        self._hb_lbs_cache = None  

        
        
        
        self._gnss_attempt_open_ts = None
        self._gnss_attempt_method = None  
        self._find_car_active = False
        self._find_car_last_report_ts = 0
        self._find_car_last_keep_gnss_ts = 0

        self._last_gnss_startup = "UNKNOWN"
        # 周期定位：0=仍处 HOT 时间窗；1=HOT 窗已结束，同次上星延长为 WARM 等效秒数
        self._periodic_gnss_retry_phase = 0
        self._fix_settle_start = None

    def _on_gnss_startup_mode(self, topic, msg):
        try:
            self._last_gnss_startup = str(msg).strip().upper()
        except Exception:
            self._last_gnss_startup = "UNKNOWN"

    @staticmethod
    def _cell_d_fields(data):
        """
        LBS 返回：仅基站列表，或 {"cell": [...], "wifi": [...]}（WiFi 项为 mac/rssi）。
        """
        d = {}
        if isinstance(data, dict) and "cell" in data:
            d["cell"] = data["cell"]
            w = data.get("wifi")
            d["wifi"] = w if isinstance(w, list) else []
        else:
            d["cell"] = data
        return d

    @staticmethod
    def _normalize_gnss_point_data(data):
        """
        消除 GNSS 浮点运算误差（如 38.70000000000001）。
        经纬度保留 6 位小数，其余字段保留 2 位小数。
        """
        if not isinstance(data, (list, tuple)):
            return data
        out = []
        for i, x in enumerate(data):
            if isinstance(x, float):
                if i < 2:
                    out.append(round(x, 6))
                elif i == 2:
                    out.append(round(x, 2))
                elif i == 6:
                    out.append(int(x) if x == int(x) else x)
                else:
                    out.append(round(x, 2))
            elif isinstance(x, int) and i == 2:
                out.append(round(float(x), 2))
            elif isinstance(x, int) and i == 6:
                out.append(x)
            else:
                out.append(x)
        return out

    @staticmethod
    def _mqtt_gnss_d_fields(data):
        """
        构造 t=loc 的 d 中 GNSS 标量字段。
        speed（及浮点数值）用定长十进制字符串写入，避免 ujson 打印 IEEE 浮点长尾。
        兼容 GNSS 数据：
        - [lat, lng, speed, sat_used, snr_avg, hdop] 或末尾含 fix_quality（第 7 元）
        - [lat, lng, speed, acc]（兼容旧格式）
        """
        d = {}
        if not isinstance(data, (list, tuple)) or len(data) < 2:
            return d
        lat, lng = data[0], data[1]
        d["lat"] = round(lat, 6) if isinstance(lat, float) else lat
        d["lng"] = round(lng, 6) if isinstance(lng, float) else lng
        speed_num = None
        hdop_num = None
        if len(data) >= 3:
            sp = data[2]
            if isinstance(sp, (int, float)):
                speed_num = float(sp)
                d["speed"] = "{:.2f}".format(float(sp))
            else:
                d["speed"] = sp
        if len(data) >= 6:
            su = data[3]
            sa = data[4]
            hd = data[5]
            if isinstance(su, (int, float)):
                d["sat_used"] = int(su)
            else:
                d["sat_used"] = su
            if isinstance(sa, (int, float)):
                d["snr_avg"] = "{:.2f}".format(float(sa))
            else:
                d["snr_avg"] = sa
            if isinstance(hd, (int, float)):
                hdop_num = float(hd)
                d["hdop"] = "{:.2f}".format(float(hd))
            else:
                d["hdop"] = hd
            if len(data) >= 7:
                fq = data[6]
                if isinstance(fq, int):
                    d["fix_quality"] = fq
                    if is_nmea_dgps_like(fq):
                        d["dgps_sbas_like"] = 1
        elif len(data) >= 5:
            su = data[3]
            sa = data[4]
            if isinstance(su, (int, float)):
                d["sat_used"] = int(su)
            else:
                d["sat_used"] = su
            if isinstance(sa, (int, float)):
                d["snr_avg"] = "{:.2f}".format(float(sa))
            else:
                d["snr_avg"] = sa
        elif len(data) >= 4:
            ac = data[3]
            if isinstance(ac, float):
                d["acc"] = "{:.2f}".format(ac)
            else:
                d["acc"] = ac
        return d

    @staticmethod
    def _rtc_now_ts():
        return rtc_unix_ts_int()

    def _gnss_peek_safe(self):
        try:
            return publish_sync("gnssPeekData")
        except Exception:
            return None

    def _gnss_fix_settle_ready(self):
        try:
            t0 = self._fix_settle_start
            if t0 is None:
                return True
            return utime.ticks_diff(utime.ticks_ms(), t0) >= int(self.FIX_SETTLE_MS)
        except Exception:
            return True

    def _refresh_last_location_from_gnss(self, data):
        """保活期用 GNSS 合并后的最新点对齐 _last_location（心跳/GetLast），不额外发 MQTT。"""
        if not isinstance(data, (list, tuple)) or len(data) < 2:
            return
        try:
            ll = self._last_location
            if isinstance(ll, dict):
                lt = ll.get("type")
                if lt is not None and lt != "loc":
                    return
        except Exception:
            pass
        try:
            data = self._normalize_gnss_point_data(data)
            self._last_location = {
                "type": "loc",
                "data": data,
                "ts": rtc_unix_ts(),
            }
        except Exception:
            pass

    def _finalize_gnss_fix_acquired(self, now, eff_timeout, data):
        """进入定位成功共用路径（已合并速度与 fix_quality 等）。"""
        log_info("[Pos] Fix acquired!")
        try:
            if (
                self._gnss_attempt_open_ts is not None
                and self._gnss_attempt_method
            ):
                record_gnss_attempt(
                    self._gnss_attempt_open_ts,
                    self._gnss_attempt_method,
                    now - self._fix_attempt_start,
                    True,
                    end_ts=self._rtc_now_ts(),
                    module="positioning_app",
                )
        except Exception:
            pass
        self._gnss_attempt_open_ts = None
        self._gnss_attempt_method = None
        if self.ttff_diag_enabled and self._fix_attempt_start > 0:
            log_info(
                "[Pos][TTFF] {}s (timeout={}s, fail_count={})".format(
                    now - self._fix_attempt_start, eff_timeout, self.fail_count
                )
            )
        self._fix_settle_start = None
        if self._once:
            self._publish_standalone_loc(data, "loc")
            self.fail_count = 0
            try:
                publish_sync("gnssEnable", False)
            except Exception:
                pass
            self.state = "IDLE"
            self._once = None
        else:
            self._periodic_gnss_retry_phase = 0
            self._report_location(data)
            self.fail_count = 0
            if self.warm_hold_s > 0:
                self._hold_until = now + self.warm_hold_s
                self.state = "HOLD_AFTER_FIX"
                log_debug(
                    "[Pos] Fix done. Keep GNSS ON for {}s warm hold.".format(
                        self.warm_hold_s
                    )
                )
            else:
                log_debug("[Pos] Fix done. Turning GNSS OFF...")
                publish_sync("gnssEnable", False)
                self.state = "IDLE"

    def _on_set_fix_timeout(self, topic, msg):
        """动态设置 GNSS 搜星超时（秒）。"""
        if isinstance(msg, int) and msg > 0:
            self.fix_timeout = msg
            log_info("[Pos] Fix timeout set to: {}s".format(self.fix_timeout))
            return True
        return False

    def _on_set_warm_hold(self, topic, msg):
        """动态设置定位成功后 GNSS 保活时长（秒）。"""
        if isinstance(msg, int) and msg >= 0:
            self.warm_hold_s = msg
            log_info("[Pos] Warm hold set to: {}s".format(self.warm_hold_s))
            return True
        return False

    def _on_set_ttff_diag(self, topic, msg):
        """开关 TTFF 诊断日志。"""
        self.ttff_diag_enabled = bool(msg)
        log_info(
            "[Pos] TTFF diag: {}".format("ON" if self.ttff_diag_enabled else "OFF")
        )
        return True

    def _on_get_running(self, topic, msg):
        """供外部查询当前定位服务是否在运行。"""
        return self.running

    def _on_get_last(self, topic, msg):
        """供心跳等逻辑读取最近一次定位信息。"""
        return self._last_location

    def _on_get_lbs_for_heartbeat(self, topic, msg):
        """
        仅供心跳兜底：获取一次 LBS（cell/wifi 列表）。
        约束：
        - 不发布任何独立定位报文（t=cell）
        - 不覆盖/污染 _last_location
        - 内置短 TTL 缓存，降低频繁 LBS 查询的耗电/耗时
        返回：{"type":"cell","data":lbs_data,"ts":ts} 或 None
        """
        now = utime.time()
        try:
            if (
                self._hb_lbs_cache is not None
                and self._hb_lbs_cache_uptime
                and (now - self._hb_lbs_cache_uptime) < int(self._hb_lbs_cache_ttl_s)
            ):
                return self._hb_lbs_cache
        except Exception:
            pass

        lbs_type, lbs_data = None, None
        try:
            lbs_type, lbs_data = self.lbs.get_location()
        except Exception as e:
            log_warn("[Pos] hb lbs get_location failed:", e)
            lbs_type, lbs_data = None, None

        if lbs_type != "cell" or not lbs_data:
            
            try:
                self._hb_lbs_cache = None
                self._hb_lbs_cache_uptime = now
            except Exception:
                pass
            return None

        ts = rtc_unix_ts()
        out = {"type": "cell", "data": lbs_data, "ts": ts}
        try:
            self._hb_lbs_cache = out
            self._hb_lbs_cache_uptime = now
        except Exception:
            pass
        return out

    def _on_trigger(self, topic, msg):
        """
        请求进行一次定位尝试（异步）：不阻塞等待结果。
        结果会在后续 run_cycle() 中按原状态机产出并写入 _last_location。
        """
        if self.running:
            self._trigger_pending = True
        return True

    def _on_loc_once(self, topic, msg):
        """
        立即 GNSS 定位一次；超时用 msg.timeout_s（默认 60）后转 LBS。
        与周期定位互斥：进行中则返回 False。
        """
        if self._once is not None:
            log_warn("[Pos] loc_once already in progress")
            return False
        timeout_s = 60
        if isinstance(msg, dict):
            try:
                timeout_s = int(msg.get("timeout_s", 60) or 60)
            except Exception:
                timeout_s = 60
        if timeout_s < 10:
            timeout_s = 60
        if timeout_s > 300:
            timeout_s = 300
        if (
            self.state == "WAITING_FIX"
            or self.state == "WAITING_FIX_SETTLE"
            or self.state == "HOLD_AFTER_FIX"
        ):
            
            try:
                if self._gnss_attempt_open_ts is not None and self._gnss_attempt_method:
                    now_uptime = utime.time()
                    record_gnss_attempt(
                        self._gnss_attempt_open_ts,
                        self._gnss_attempt_method,
                        now_uptime - self._fix_attempt_start,
                        False,
                        end_ts=self._rtc_now_ts(),
                        module="positioning_app",
                    )
            except Exception:
                pass
            self._gnss_attempt_open_ts = None
            self._gnss_attempt_method = None
            try:
                publish_sync("gnssEnable", False)
            except Exception:
                pass
            self.state = "IDLE"
            self._hold_until = 0
            self._fix_settle_start = None
        self._trigger_pending = False
        self._once = {"timeout_s": timeout_s}
        try:
            publish_sync("gnssEnable", True)
        except Exception as e:
            log_error("[Pos] loc_once gnss on failed:", e)
            self._once = None
            return False
        
        self._gnss_attempt_open_ts = self._rtc_now_ts()
        self._gnss_attempt_method = "loc_once"
        try:
            gnss_attempt_open(
                self._gnss_attempt_method,
                open_ts=self._gnss_attempt_open_ts,
                module="positioning_app",
            )
        except Exception:
            pass
        now = utime.time()
        self.state = "WAITING_FIX"
        self.fix_start_time = now
        self._fix_attempt_start = now
        self._fix_settle_start = None
        log_info("[Pos] loc_once started, timeout={}s".format(timeout_s))
        return True

    def _on_service_enable(self, topic, msg):
        """
        处理定位服务开关事件
        :param msg: True/False
        """
        if msg:
            if not self.running:
                self.running = True
                log_info("[Pos] Service STARTED (Periodic Mode)")
                self.state = "IDLE"
        else:
            if self.running:
                self.running = False
                log_info("[Pos] Service STOPPED")
                
                try:
                    if (
                        self._gnss_attempt_open_ts is not None
                        and self._gnss_attempt_method
                    ):
                        now_uptime = utime.time()
                        record_gnss_attempt(
                            self._gnss_attempt_open_ts,
                            self._gnss_attempt_method,
                            now_uptime - self._fix_attempt_start,
                            False,
                            end_ts=self._rtc_now_ts(),
                            module="positioning_app",
                        )
                except Exception:
                    pass
                self._gnss_attempt_open_ts = None
                self._gnss_attempt_method = None
                publish_sync("gnssEnable", False)
                self.state = "IDLE"
                self._hold_until = 0
                self._fix_attempt_start = 0
                self._once = None
                self._trigger_pending = False
                self._fix_settle_start = None

    def _is_find_car_mode(self):
        try:
            mode = publish_sync("System/GetMode", None)
        except Exception:
            mode = None
        return mode == MODE_FIND_CAR

    def _enter_find_car_mode(self):
        if self._find_car_active:
            return
        self._find_car_active = True
        self._find_car_last_report_ts = 0
        self._find_car_last_keep_gnss_ts = 0
        try:
            publish_sync("gnssEnable", True)
        except Exception as e:
            log_warn("[Pos][FindCar] gnssEnable on failed: {}".format(e))
        log_info("[Pos][FindCar] entered")

    def _exit_find_car_mode(self):
        if not self._find_car_active:
            return
        self._find_car_active = False
        self._find_car_last_report_ts = 0
        self._find_car_last_keep_gnss_ts = 0
        try:
            publish_sync("gnssEnable", False)
        except Exception as e:
            log_warn("[Pos][FindCar] gnssEnable off failed: {}".format(e))
        log_info("[Pos][FindCar] exited")

    def _run_find_car_cycle(self, now):
        self._enter_find_car_mode()
        if (
            not self._find_car_last_keep_gnss_ts
            or (now - self._find_car_last_keep_gnss_ts)
            >= self.FIND_CAR_KEEP_GNSS_INTERVAL_S
        ):
            try:
                publish_sync("gnssEnable", True)
                self._find_car_last_keep_gnss_ts = now
            except Exception:
                pass
        if (
            self._find_car_last_report_ts
            and (now - self._find_car_last_report_ts) < self.FIND_CAR_REPORT_INTERVAL_S
        ):
            return
        data = publish_sync("gnssGetData")
        if not data:
            return
        self._publish_standalone_loc(
            data, "loc", loc_once=0, extra_d={"find_car": 1}
        )
        self._find_car_last_report_ts = now

    

    def recover_if_gnss_stuck(self, grace_s=90):
        """
        三层防护之 L2：GNSS 长时间停在 WAITING_FIX（超过 fix_timeout + grace_s）则强制关星并回到 IDLE。
        """
        if self.state not in ("WAITING_FIX", "WAITING_FIX_SETTLE"):
            return
        if not self.running and self._once is None:
            return
        now = utime.time()
        eff = int(self._once["timeout_s"]) if self._once else int(self.fix_timeout)
        limit = eff + int(grace_s)
        if now - self.fix_start_time <= limit:
            return
        log_warn(
            "[Pos][Watchdog L2] GNSS stuck in WAITING_FIX > {}s, forcing GNSS off".format(
                limit
            )
        )
        try:
            publish_sync("gnssEnable", False)
        except Exception as e:
            log_warn("[Pos] gnss off failed: {}".format(e))
        self.state = "IDLE"
        
        try:
            if self._gnss_attempt_open_ts is not None and self._gnss_attempt_method:
                end_ts = self._rtc_now_ts()
                ttff_s = now - self._fix_attempt_start
                record_gnss_attempt(
                    self._gnss_attempt_open_ts,
                    self._gnss_attempt_method,
                    ttff_s,
                    False,
                    end_ts=end_ts,
                    module="positioning_app",
                )
        except Exception:
            pass
        self._gnss_attempt_open_ts = None
        self._gnss_attempt_method = None
        self.fail_count += 1
        self._once = None

    def run_cycle(self):
        """
        业务主循环 (非阻塞)
        需在 main.py 中周期性调用
        """
        now = utime.time()
        if self._is_find_car_mode():
            self._run_find_car_cycle(now)
            return
        self._exit_find_car_mode()

        if not self.running and self._once is None:
            return

        if self.state == "IDLE":
            
            
            if self._trigger_pending:
                self._trigger_pending = False
                log_debug(
                    "[Pos] Time to fix (Fail count: {}). Turning GNSS ON...".format(
                        self.fail_count
                    )
                )
                
                self._gnss_attempt_open_ts = self._rtc_now_ts()
                self._gnss_attempt_method = "periodic"
                try:
                    publish_sync("gnssEnable", True)
                except Exception:
                    
                    self._gnss_attempt_open_ts = None
                    self._gnss_attempt_method = None
                    self.state = "IDLE"
                    return
                try:
                    if (
                        self._gnss_attempt_open_ts is not None
                        and self._gnss_attempt_method
                    ):
                        gnss_attempt_open(
                            self._gnss_attempt_method,
                            open_ts=self._gnss_attempt_open_ts,
                            module="positioning_app",
                        )
                except Exception:
                    pass
                self.state = "WAITING_FIX"
                self.fix_start_time = now
                self._fix_attempt_start = now
                self._periodic_gnss_retry_phase = 0
                self._fix_settle_start = None

        elif self.state in ("WAITING_FIX", "WAITING_FIX_SETTLE"):
            eff_timeout = (
                int(self._once["timeout_s"]) if self._once else int(self.fix_timeout)
            )

            if now - self.fix_start_time >= eff_timeout:
                self._fix_settle_start = None
                # HOT 6s 内未出点：不关星、不重发 PCAS10（温启动会按手册清星历，反而可能更慢）；
                # 仅在同一次上星会话中把等待延长到与 profile 中 WARM 相同的秒数。
                _warm_budget_s = 35
                will_extend_hot_session = (
                    not self._once
                    and self._periodic_gnss_retry_phase == 0
                    and self._last_gnss_startup == "HOT"
                )
                if self.ttff_diag_enabled and self._fix_attempt_start > 0:
                    if not will_extend_hot_session:
                        log_warn(
                            "[Pos][TTFF] timeout {}s (fail_count={})".format(
                                now - self._fix_attempt_start, self.fail_count
                            )
                        )
                if will_extend_hot_session:
                    self._periodic_gnss_retry_phase = 1
                    log_info(
                        "[Pos] HOT {}s window done, keep GNSS on {}s more (same session)".format(
                            eff_timeout, _warm_budget_s
                        )
                    )
                    try:
                        publish_sync(
                            "Positioning/SetFixTimeout", int(_warm_budget_s)
                        )
                    except Exception:
                        self.fix_timeout = int(_warm_budget_s)
                    self.fix_start_time = utime.time()
                    return

                log_warn("[Pos] GNSS Fix timeout. Switching to LBS...")

                try:
                    if (
                        self._gnss_attempt_open_ts is not None
                        and self._gnss_attempt_method
                    ):
                        record_gnss_attempt(
                            self._gnss_attempt_open_ts,
                            self._gnss_attempt_method,
                            now - self._fix_attempt_start,
                            False,
                            end_ts=self._rtc_now_ts(),
                            module="positioning_app",
                        )
                except Exception:
                    pass
                self._gnss_attempt_open_ts = None
                self._gnss_attempt_method = None
                self._periodic_gnss_retry_phase = 0

                publish_sync("gnssEnable", False)

                lbs_type, lbs_data = self.lbs.get_location()
                if self._once:
                    if lbs_type:
                        log_info("[Pos] LBS acquired! Type: {}".format(lbs_type))
                        try:
                            self._publish_standalone_loc(lbs_data, lbs_type)
                            self.fail_count = 0
                        except Exception as e:
                            log_error("[Pos] Report LBS error:", e)
                    else:
                        log_warn("[Pos] LBS failed. No location data available.")
                        self.fail_count += 1
                    self.state = "IDLE"
                    self._once = None
                else:
                    if lbs_type:
                        log_info("[Pos] LBS acquired! Type: {}".format(lbs_type))
                        try:
                            self._report_location(lbs_data, lbs_type)
                            self.fail_count = 0
                        except Exception as e:
                            log_error("[Pos] Report LBS error:", e)
                    else:
                        log_warn("[Pos] LBS failed. No location data available.")
                        self.fail_count += 1
                        log_debug(
                            "[Pos] Fail count increased to {}".format(
                                self.fail_count
                            )
                        )

                    self.state = "IDLE"

            elif self.state == "WAITING_FIX_SETTLE":
                if not self._gnss_fix_settle_ready():
                    return
                pk0 = self._gnss_peek_safe()
                data = None
                try:
                    data = publish_sync("gnssGetData")
                except Exception:
                    data = None
                if not data:
                    data = pk0 or self._gnss_peek_safe()
                if not data:
                    self.state = "WAITING_FIX"
                    self._fix_settle_start = None
                    return
                self._finalize_gnss_fix_acquired(now, eff_timeout, data)

            else:
                pk_entry = self._gnss_peek_safe()
                if pk_entry:
                    self.state = "WAITING_FIX_SETTLE"
                    try:
                        self._fix_settle_start = utime.ticks_ms()
                    except AttributeError:
                        self._fix_settle_start = None

        elif self.state == "HOLD_AFTER_FIX":
            pk_hb = self._gnss_peek_safe()
            if pk_hb:
                self._refresh_last_location_from_gnss(pk_hb)
            if now >= self._hold_until:
                log_debug("[Pos] Warm hold done. Turning GNSS OFF...")
                publish_sync("gnssEnable", False)
                self.state = "IDLE"

    def _publish_standalone_loc(self, data, loc_type="loc", loc_once=1, extra_d=None):
        """
        即时单次定位专用上报：仅 t（loc|cell）+ d + ts，不含心跳等其它字段。
        """
        try:
            ts = rtc_unix_ts()
            if loc_type != "cell":
                data = self._normalize_gnss_point_data(data)
            d = {}
            if loc_type == "cell":
                d.update(self._cell_d_fields(data))
            else:
                if isinstance(data, list) and len(data) >= 2:
                    d.update(self._mqtt_gnss_d_fields(data))
                else:
                    d["raw"] = data
            if isinstance(extra_d, dict):
                try:
                    d.update(extra_d)
                except Exception:
                    pass
            payload = {"t": loc_type, "d": d, "ts": ts, "loc_once": int(loc_once)}
            if self.mqtt:
                self.mqtt.publish_telemetry(cbor_dumps(payload))
            try:
                self._last_location = {"type": loc_type, "data": data, "ts": ts}
            except Exception:
                pass
        except Exception as e:
            log_error("[Pos] standalone loc publish error:", e)

    def _report_location(self, data, loc_type="loc"):
        """
        执行一次定位上报
        与心跳一致：使用键值对 d:{...}（lat/lng/speed/acc/cell/ts）
        :param data: 定位数据 (GNSS 为 [lat, lng, speed], LBS 为 [lat, lng, speed, acc] 或 [cell_info])
        :param loc_type: 定位类型 "loc" (GNSS/QuecLocator) 或 "cell" (基站)
        """
        try:
            ts = rtc_unix_ts()
            if loc_type != "cell":
                data = self._normalize_gnss_point_data(data)

            
            d = {}
            if loc_type == "cell":
                d.update(self._cell_d_fields(data))
            else:
                if isinstance(data, list) and len(data) >= 2:
                    d.update(self._mqtt_gnss_d_fields(data))
                else:
                    d["raw"] = data
            payload = {"d": d, "t": loc_type}
            payload["ts"] = ts
            
            try:
                self._last_location = {"type": loc_type, "data": data, "ts": ts}
            except Exception:
                self._last_location = None
            
            if self._mqtt_report_enabled and self.mqtt:
                self.mqtt.publish_telemetry(cbor_dumps(payload))
                log_debug("[Pos] Reported:", ujson.dumps(payload))

            
            
        except Exception as e:
            log_error("[Pos] Report error: {}".format(e))
