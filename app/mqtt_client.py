import uos
import ujson
import utime
import _thread

try:
    import net
except Exception:
    net = None
try:
    import dataCall
except Exception:
    dataCall = None
try:
    import checkNet
except Exception:
    checkNet = None
from umqtt import MQTTClient
from service.event_mesh import publish_sync, subscribe
from service.device_info import get_device_id
from service.cycle_log_service import record_mqtt_connect_attempt, record_power_event
from service.mode_constants import (
    MODE_REGISTRATION,
    MODE_NORMAL,
    MODE_POWER_SAVING,
    MODE_FIND_CAR,
)
from usr.utils.logger import log_info, log_debug, log_warn, log_error
from usr.utils.timeutil import rtc_unix_ts
from usr.utils.cbor_min import dumps as cbor_dumps


TOPIC_PREFIX = "device"



class MQTTClientApp:
    """
    MQTT 应用层
    负责云端 ↔ 设备 的指令桥接

    主要功能：
    1. 维持 MQTT 连接（自动重连）
    2. 订阅云端指令并分发到 EventMesh
    3. 提供数据上报接口
    """

    def __init__(
        self,
        client_id=None,
        host="198.46.83.131",
        port=1883,
        sub_topic=None,
        pub_topic=None,
        username=None,
        password=None,
        keepalive=300,
    ):
        """
        初始化 MQTT 客户端
        :param client_id: 设备 ID，默认使用 get_device_id()（IMEI/SN）
        :param host: MQTT Broker 地址
        :param port: 端口号
        :param user: Broker 用户名，若 Broker 需认证则必填（如 mqttadmin）
        :param password: Broker 密码，若 Broker 需认证则必填
        :param sub_topic: 订阅主题，默认 device/{device_id}/control
        :param pub_topic: 发布主题，默认 device/{device_id}/data
        :param keepalive: 心跳保活时间（秒）
        """
        self.client_id = client_id if client_id is not None else get_device_id()
        
        self.device_id = self.client_id
        self.sub_topic = "{}/{}/control".format(TOPIC_PREFIX, self.device_id)
        self.pub_topic = "{}/{}/data".format(TOPIC_PREFIX, self.device_id)
        self.host = host
        self.port = port
        self.username = username if username is not None else "mqttadmin"
        self.password = password if password is not None else "Mqtt123456"
        self.keepalive = keepalive
        self.connected = False
        self._listen_started = False
        self._last_reconnect_ts = 0
        
        self._last_activity_ts = utime.time()
        
        
        self._reconnect_base_interval = 60
        self._reconnect_max_interval = 10 * 60
        self._reconnect_interval = self._reconnect_base_interval
        
        
        self._connect_fail_streak = 0
        
        self._offline_since_ts = None
        
        self._net_recover_flag_path = "/usr/.net_recover_last"
        
        self._l3_recover_flag_path = "/usr/.l3_net_recover_last"
        
        self._l3_recover_offline_s = 15 * 60  
        self._l3_recover_fail_count = 4  
        self._l3_recover_cooldown_s = 10 * 60  
        
        self._net_recover_offline_s = 30 * 60  
        self._net_recover_fail_count = 5  
        self._net_recover_cooldown_s = 15 * 60  
        
        self._reg_flag_path = "/usr/.registered_flag"
        self._registered = self._load_registered_flag()
        
        
        self._last_register_beep_ms = 0
        
        
        
        self._ctrl_token_ttl_s = 10 * 60  
        self._ctrl_token_max = 120  
        self._ctrl_token_seen = {}  
        self._last_net_precheck_warn_ts = 0
        self._reconnect_in_progress = False
        self._io_lock = _thread.allocate_lock()
        
        
        
        try:
            self.client = MQTTClient(
                self.client_id,
                self.host,
                self.port,
                self.username,
                self.password,
                self.keepalive,
                reconn=False,
            )
        except TypeError:
            
            self.client = MQTTClient(
                self.client_id,
                self.host,
                self.port,
                self.username,
                self.password,
                self.keepalive,
            )
        
        self.client.set_callback(self._on_message)
        
        self.client.error_register_cb(self._on_error)
        subscribe("Mode/FindCarAutoOff", self._on_find_car_auto_off)

    def _extract_os_errno(self, err):
        try:
            if hasattr(err, "args") and err.args and len(err.args) > 0:
                v = err.args[0]
                if isinstance(v, int):
                    return v
                if isinstance(v, str):
                    try:
                        return int(v)
                    except Exception:
                        return None
        except Exception:
            pass
        return None

    def _classify_mqtt_error(self, err, stage="unknown"):
        code = self._extract_os_errno(err)
        if code == 110:
            cat = "tcp_timeout"
            action = "retry_backoff"
        elif code == 103:
            cat = "conn_aborted"
            action = "reconnect"
        elif code == 104:
            cat = "conn_reset"
            action = "reconnect"
        elif code == 111:
            cat = "conn_refused"
            action = "check_broker_or_network"
        elif code == 113:
            cat = "no_route"
            action = "check_network_attach"
        elif code == 118:
            cat = "host_unreachable"
            action = "check_dns_or_route"
        elif code == 12:
            cat = "no_memory"
            action = "gc_and_retry"
        elif code is None:
            cat = "runtime_exception"
            action = "inspect_error_text"
        else:
            cat = "errno_{}".format(code)
            action = "retry"
        return {
            "stage": stage,
            "errno": code,
            "category": cat,
            "action": action,
            "etype": str(type(err).__name__),
        }

    def _log_mqtt_error(self, err, stage):
        info = self._classify_mqtt_error(err, stage)
        log_warn(
            "[MQTT][Diag] stage={} errno={} cat={} action={} etype={}".format(
                info.get("stage"),
                info.get("errno"),
                info.get("category"),
                info.get("action"),
                info.get("etype"),
            )
        )
        return info

    def _touch_activity(self):
        self._last_activity_ts = utime.time()
        
        self._offline_since_ts = None
        self._connect_fail_streak = 0
        
        try:
            self._reconnect_interval = self._reconnect_base_interval
        except Exception:
            self._reconnect_interval = 60

    def _update_reconnect_backoff(self):
        """
        根据连续失败次数更新重连间隔，避免在无网/弱网环境下频繁建连造成耗电。
        退避策略：base * 2^(n-1)，上限 max。
        """
        try:
            n = int(self._connect_fail_streak)
        except Exception:
            n = 0
        if n <= 0:
            self._reconnect_interval = self._reconnect_base_interval
            return
        
        try:
            interval = self._reconnect_base_interval * (2 ** (n - 1))
        except Exception:
            interval = self._reconnect_base_interval
        if interval > self._reconnect_max_interval:
            interval = self._reconnect_max_interval
        
        if interval < self._reconnect_base_interval:
            interval = self._reconnect_base_interval
        self._reconnect_interval = interval

    def _network_precheck_ok(self):
        """
        连接前快速预检查：若蜂窝数据明确未就绪，则跳过本轮 connect，
        避免在无网状态下进入长阻塞连接。
        """
        registered = None
        data_connected = None
        ip = None

        try:
            if checkNet and hasattr(checkNet, "getState"):
                st = checkNet.getState()
                if isinstance(st, int):
                    registered = st == 1
                elif isinstance(st, dict):
                    if "registered" in st:
                        registered = bool(st.get("registered"))
                    elif "ready" in st:
                        registered = bool(st.get("ready"))
        except Exception:
            pass

        if dataCall and hasattr(dataCall, "getInfo"):
            for args in ((1, 0), (1, 1), (0, 0)):
                try:
                    info = dataCall.getInfo(args[0], args[1])
                    if isinstance(info, dict):
                        if "state" in info:
                            data_connected = bool(info.get("state"))
                        cand = info.get("ip") or info.get("IP")
                        if isinstance(cand, str) and cand.strip():
                            ip = cand.strip()
                    elif isinstance(info, (list, tuple)):
                        try:
                            v = info[2]
                            if (
                                isinstance(v, (list, tuple))
                                and len(v) >= 3
                                and isinstance(v[2], str)
                            ):
                                cand = v[2].strip()
                                if cand and cand != "::":
                                    ip = cand
                                    if "." in cand:
                                        data_connected = True
                        except Exception:
                            pass
                    if ip or data_connected is not None:
                        break
                except Exception:
                    pass

        if data_connected is None and dataCall and hasattr(dataCall, "getState"):
            try:
                st = dataCall.getState(1)
                if isinstance(st, int):
                    data_connected = st == 1
            except Exception:
                pass

        # 仅在明确“不就绪”时拦截；未知状态不阻塞重连，避免误判。
        if data_connected is False:
            return False
        if registered is False and data_connected is None:
            return False
        return True

    def _log_precheck_skip(self):
        now = utime.time()
        if now - self._last_net_precheck_warn_ts < 120:
            return
        self._last_net_precheck_warn_ts = now
        log_warn("[MQTT] Skip reconnect: network/data not ready")

    def check_logic_watchdog(self, max_idle_s=None):
        """
        三层防护之 L2：已连接但长期无收发活动 → 视为假死，断开以触发主循环重连。
        """
        if not self.connected:
            return
        if max_idle_s is None:
            max_idle_s = max(self.keepalive * 2 + 60, 120)
        if utime.time() - self._last_activity_ts > max_idle_s:
            log_warn(
                "[MQTT] Logic watchdog: idle > {}s, forcing disconnect".format(
                    max_idle_s
                )
            )
            self.connected = False
            try:
                self.client.disconnect()
            except Exception:
                pass

    def _load_registered_flag(self):
        try:
            uos.stat(self._reg_flag_path)
            return True
        except Exception:
            return False

    def _save_registered_flag(self, registered=True):
        """
        保存/清除注册标志文件。
        返回值：True=操作成功，False=失败（用于上报给服务器侧）。
        """
        try:
            if registered:
                
                try:
                    uos.mkdir("/usr")
                except Exception:
                    pass
                with open(self._reg_flag_path, "w") as f:
                    f.write("1")
                
                try:
                    uos.stat(self._reg_flag_path)
                    return True
                except Exception:
                    return False
            else:
                try:
                    uos.remove(self._reg_flag_path)
                except Exception:
                    pass
                
                try:
                    uos.stat(self._reg_flag_path)
                    return False
                except Exception:
                    return True
        except Exception:
            return False

    def sync_registered_runtime_state(self):
        """
        持久化已注册时：
        - 若仍为默认 Registration Model（或无持久化模式文件），SetMode normal 并恢复定位；
        - 若已从 /usr/.device_mode.json 恢复 normal / power_saving，同样恢复定位。
        """
        if not self._registered:
            return
        try:
            cur = publish_sync("System/GetMode", None)
        except Exception:
            cur = None
        if isinstance(cur, str):
            cur = cur.strip()
        if cur == "find_pet":
            try:
                publish_sync("System/SetMode", MODE_NORMAL)
            except Exception:
                pass
            cur = MODE_NORMAL

        if cur is None or cur == MODE_REGISTRATION:
            try:
                publish_sync("System/SetMode", MODE_NORMAL)
            except Exception:
                pass
            cur = MODE_NORMAL
        if cur in (MODE_NORMAL, MODE_POWER_SAVING):
            try:
                publish_sync("Positioning/Start", True)
            except Exception:
                pass
            log_info(
                "[MQTT] Restored runtime after boot (registered, mode={}).".format(cur)
            )

    

    def _do_connect_and_subscribe(self):
        """执行一次连接 + 订阅，成功返回 True，失败返回 False。"""
        attempt_ts = rtc_unix_ts()
        try:
            self._io_lock.acquire()
            self.client.connect()
            self._client_subscribe(self.sub_topic, qos=1)
            self._io_lock.release()
            self.connected = True
            self._touch_activity()
            log_info("MQTT connected and subscribed to", self.sub_topic)
            try:
                publish_sync(
                    "System/TimeSync",
                    {"source": "mqtt_connected", "ts": rtc_unix_ts()},
                )
            except Exception:
                pass
            
            try:
                record_mqtt_connect_attempt(
                    True, ts=attempt_ts, module="mqtt_client"
                )
            except Exception:
                pass
            
            try:
                import ntptime

                if ntptime.settime(timezone=8) == 0:
                    log_info("[MQTT] NTP time sync OK")
                    
                    ts_rtc = rtc_unix_ts()
                    if hasattr(utime, "mktime_ex"):
                        log_info(
                            "[MQTT] RTC-based timestamp for report: {}".format(ts_rtc)
                        )
                    else:
                        ts_boot = utime.time()
                        if ts_boot < 1000000:
                            log_warn(
                                "[MQTT] utime.time() still small after NTP: {} (use RTC ts in payload)".format(
                                    ts_boot
                                )
                            )
                    try:
                        publish_sync(
                            "System/TimeSync",
                            {"source": "mqtt_ntp", "ts": ts_rtc},
                        )
                    except Exception:
                        pass
                else:
                    log_warn("[MQTT] NTP time sync failed")
            except Exception as ntp_e:
                log_warn("[MQTT] NTP sync error:", ntp_e)
            return True
        except Exception as e:
            try:
                self._io_lock.release()
            except Exception:
                pass
            log_error("MQTT connect error:", e)
            diag = self._log_mqtt_error(e, "connect")
            
            try:
                record_mqtt_connect_attempt(
                    False,
                    ts=attempt_ts,
                    detail=diag,
                    module="mqtt_client",
                )
            except Exception:
                pass
            self.connected = False
            
            try:
                if self._offline_since_ts is None:
                    self._offline_since_ts = utime.time()
            except Exception:
                self._offline_since_ts = None
            try:
                self._connect_fail_streak += 1
            except Exception:
                self._connect_fail_streak = 1
            
            try:
                self._update_reconnect_backoff()
            except Exception:
                pass
            return False

    def _read_recover_flag_ts(self):
        """
        读取上次触发网络自愈（模块重启）的时间戳（以 RTC 秒为主）。
        返回：int 或 None
        """
        try:
            with open(self._net_recover_flag_path, "r") as f:
                s = f.read().strip()
            if not s:
                return None
            try:
                return int(s)
            except Exception:
                return None
        except Exception:
            return None

    def _write_recover_flag_ts(self, ts):
        try:
            try:
                uos.mkdir("/usr")
            except Exception:
                pass
            with open(self._net_recover_flag_path, "w") as f:
                f.write(str(int(ts)))
            return True
        except Exception:
            return False

    def _maybe_l3_network_recover(self, offline_s):
        """
        第 3 层：网络侧自愈（不重启整机）。
        尝试切换 modem 功能级别，让蜂窝协议栈重新附着/驻网。
        返回 True 表示已执行动作，False 表示未执行。
        """
        if net is None:
            return False
        if offline_s < self._l3_recover_offline_s:
            return False
        try:
            if self._connect_fail_streak < self._l3_recover_fail_count:
                return False
        except Exception:
            return False

        now_rtc = rtc_unix_ts()

        last = None
        try:
            with open(self._l3_recover_flag_path, "r") as f:
                s = f.read().strip()
                if s:
                    last = int(s)
        except Exception:
            last = None
        if isinstance(last, int):
            try:
                if now_rtc - last < self._l3_recover_cooldown_s:
                    return False
            except Exception:
                return False

        log_warn(
            "[MQTT] L3 network recover start (offline={}s, fail_streak={})".format(
                offline_s, self._connect_fail_streak
            )
        )
        done = False
        try:
            if hasattr(net, "setModemFun"):
                
                net.setModemFun(0)
                utime.sleep(2)
                net.setModemFun(1)
                done = True
            elif hasattr(net, "setCFUN"):
                net.setCFUN(0)
                utime.sleep(2)
                net.setCFUN(1)
                done = True
        except Exception as e:
            log_warn("[MQTT] L3 recover action failed:", e)
            done = False

        if done:
            try:
                with open(self._l3_recover_flag_path, "w") as f:
                    f.write(str(int(now_rtc)))
            except Exception:
                pass
            
            self._last_reconnect_ts = 0
            self._reconnect_interval = self._reconnect_base_interval
            log_info(
                "[MQTT] L3 network recover done, wait for re-attach then reconnect."
            )
            return True
        return False

    def maybe_recover_network(self):
        """
        断网自愈：当 MQTT 长时间离线且连续连接失败次数较多时，触发一次模块软件重启，
        用于处理 SIM 热插拔后蜂窝栈卡死/长期不驻网等极端场景。

        说明：
        - 该策略是“兜底”，正常弱网/无网不应频繁触发（有冷却时间）。
        - 触发前会写入 /usr/.net_recover_last，避免重启风暴。
        """
        if self.connected:
            return False

        
        try:
            if self._offline_since_ts is None:
                return False
            offline_s = utime.time() - self._offline_since_ts
        except Exception:
            return False

        if offline_s < self._net_recover_offline_s:
            
            self._maybe_l3_network_recover(offline_s)
            return False

        
        try:
            if self._connect_fail_streak < self._net_recover_fail_count:
                self._maybe_l3_network_recover(offline_s)
                return False
        except Exception:
            return False

        
        now_rtc = rtc_unix_ts()

        last = self._read_recover_flag_ts()
        if isinstance(last, int):
            try:
                if now_rtc - last < self._net_recover_cooldown_s:
                    return False
            except Exception:
                
                return False

        
        self._write_recover_flag_ts(now_rtc)
        log_warn(
            "[MQTT] Network offline too long ({}s, fail_streak={}), triggering Power.powerRestart()".format(
                offline_s, self._connect_fail_streak
            )
        )
        try:
            from misc import Power

            Power.powerRestart()
        except Exception as e:
            log_error("[MQTT] Power.powerRestart failed:", e)
        return True

    def start(self):
        """
        启动 MQTT 服务
        1. 建立连接（失败则重试若干次）
        2. 订阅主题
        3. 启动监听线程
        """
        self._adjust_stack()
        max_retry = 3
        for i in range(max_retry):
            if self._do_connect_and_subscribe():
                break
            if i < max_retry - 1:
                log_debug(
                    "[MQTT] Retry connect in 5s ({}/{}).".format(i + 2, max_retry)
                )
                utime.sleep(5)
        if not self.connected:
            log_warn(
                "[MQTT] Connect failed after {} attempts. Will retry in main loop.".format(
                    max_retry
                )
            )
            return

        
        if not self._listen_started:
            _thread.start_new_thread(self._listen, ())
            self._listen_started = True

    def try_reconnect(self):
        """
        若当前未连接，则按间隔尝试重连（供主循环周期性调用）。
        避免频繁重试，间隔由 _reconnect_interval 控制。
        """
        if self.connected:
            return
        if self._reconnect_in_progress:
            return
        now = utime.time()
        if now - self._last_reconnect_ts < self._reconnect_interval:
            return
        if not self._network_precheck_ok():
            self._last_reconnect_ts = now
            self._log_precheck_skip()
            return
        self._last_reconnect_ts = now
        self._reconnect_in_progress = True
        try:
            _thread.start_new_thread(self._reconnect_worker, ())
        except Exception:
            self._reconnect_in_progress = False
            log_warn("[MQTT] reconnect thread start failed, fallback sync")
            log_info("[MQTT] Trying reconnect...")
            if self._do_connect_and_subscribe():
                self._touch_activity()
                if not self._listen_started:
                    _thread.start_new_thread(self._listen, ())
                    self._listen_started = True

    def _reconnect_worker(self):
        """
        后台重连线程：避免主循环被 connect 阻塞拖死。
        """
        try:
            log_info("[MQTT] Trying reconnect...")
            if self._do_connect_and_subscribe():
                self._touch_activity()
                if not self._listen_started:
                    _thread.start_new_thread(self._listen, ())
                    self._listen_started = True
        finally:
            self._reconnect_in_progress = False

    def stop(self):
        """
        停止 MQTT 服务
        """
        self.connected = False
        try:
            self._io_lock.acquire()
            self.client.disconnect()
            self._io_lock.release()
        except:
            try:
                self._io_lock.release()
            except Exception:
                pass
            pass

    

    def _mqtt_ctrl_publish_error(self, reason, detail=None):
        """错误回执：type/cmd/val，便于云端统一处理。"""
        try:
            ts = rtc_unix_ts()
            payload = {
                "type": "err",
                "cmd": "bad_request",
                "val": {
                    "reason": reason,
                    "detail": detail,
                    "device_id": self.device_id,
                    "ts": ts,
                },
            }
            
            
            
            self.publish_raw(ujson.dumps(payload), qos=0)
        except Exception:
            pass

    def _mqtt_ctrl_extract_token(self, v):
        if not isinstance(v, dict):
            return None
        for k in ("token", "tk", "nonce"):
            x = v.get(k)
            if x is None:
                continue
            try:
                s = str(x).strip()
            except Exception:
                continue
            if s:
                return x if not isinstance(x, str) else s
        return None

    def _mqtt_strip_ctrl_meta(self, val):
        """去掉 val 中的 token/tk/nonce，供各命令读取业务字段。"""
        out = {}
        if not isinstance(val, dict):
            return out
        for k, v in val.items():
            if k in ("token", "tk", "nonce"):
                continue
            out[k] = v
        return out

    def _ctrl_gc_tokens(self, now=None):
        """清理过期 token，并做简单限长。"""
        if now is None:
            try:
                now = utime.time()
            except Exception:
                now = 0
        try:
            seen = self._ctrl_token_seen
        except Exception:
            return
        if not isinstance(seen, dict) or not seen:
            return
        
        try:
            for k, exp in list(seen.items()):
                try:
                    if int(exp) <= int(now):
                        del seen[k]
                except Exception:
                    
                    try:
                        del seen[k]
                    except Exception:
                        pass
        except Exception:
            pass
        
        try:
            max_n = int(self._ctrl_token_max)
        except Exception:
            max_n = 120
        try:
            if len(seen) > max_n:
                
                over = len(seen) - max_n
                for k in list(seen.keys())[:over]:
                    try:
                        del seen[k]
                    except Exception:
                        pass
        except Exception:
            pass

    def _ctrl_token_seen_before(self, token):
        """
        若 token 在 TTL 窗口内已见过，返回 True；否则登记并返回 False。
        """
        if token is None:
            return False
        try:
            tok = str(token)
        except Exception:
            return False
        if not tok:
            return False
        try:
            now = utime.time()
        except Exception:
            now = 0
        try:
            self._ctrl_gc_tokens(now)
        except Exception:
            pass
        try:
            exp = self._ctrl_token_seen.get(tok)
        except Exception:
            exp = None
        if exp is not None:
            try:
                if int(exp) > int(now):
                    return True
            except Exception:
                return True
        
        try:
            ttl = int(self._ctrl_token_ttl_s)
        except Exception:
            ttl = 600
        try:
            self._ctrl_token_seen[tok] = int(now) + ttl
        except Exception:
            pass
        return False

    def _mqtt_ctrl_publish_ack(self, req_type, req_cmd, req_val=None, ok=1, extra=None):
        """合法控制命令的统一 ack。"""
        try:
            ack_val = {
                "device_id": self.device_id,
                "ok": ok,
                "ts": rtc_unix_ts(),
                "req": {"type": req_type, "cmd": req_cmd},
            }
            token = self._mqtt_ctrl_extract_token(req_val)
            if token is not None:
                ack_val["token"] = token
            if extra is not None:
                ack_val["extra"] = extra
            
            self.publish_raw(ujson.dumps({"type": req_type, "cmd": "ack", "val": ack_val}), qos=0)
        except Exception:
            pass

    def _mqtt_publish_event(self, event_name, event_data=None):
        try:
            d = {"device_id": self.device_id, "event": event_name}
            if isinstance(event_data, dict):
                for k, v in event_data.items():
                    if k not in d:
                        d[k] = v
            payload = {"t": "evt", "d": d, "ts": rtc_unix_ts()}
            self.publish_raw(ujson.dumps(payload), qos=0)
        except Exception:
            pass

    def _on_find_car_auto_off(self, topic, msg):
        event_data = {}
        if isinstance(msg, dict):
            try:
                rm = msg.get("restored_mode")
                if isinstance(rm, str) and rm:
                    event_data["restored_mode"] = rm
            except Exception:
                pass
            try:
                rs = msg.get("reason")
                if isinstance(rs, str) and rs:
                    event_data["reason"] = rs
            except Exception:
                pass
        self._mqtt_publish_event("find_car_timeout_off", event_data)
        return True

    def _mqtt_pass_registration_gate(self, t, cmd):
        """未注册时仅允许 reg/register；否则回 err 并返回 False。"""
        if self._registered:
            return True
        try:
            cur_mode = publish_sync("System/GetMode", None)
        except Exception:
            cur_mode = None
        if isinstance(cur_mode, str):
            cur_mode = cur_mode.strip()
        if cur_mode == MODE_REGISTRATION and not (
            t == "reg" and (cmd == "register" or cmd == "reg")
        ):
            self._mqtt_ctrl_publish_error(
                "not_registered",
                {
                    "mode": cur_mode,
                    "allow": {"type": "reg", "cmd": ["register", "reg"]},
                },
            )
            return False
        return True

    def _mqtt_handle_reg(self, cmd, val):
        """注册：未注册 -> normal；已注册则幂等并可补同步。"""
        if cmd != "register" and cmd != "reg":
            return
        if self._registered:
            extra = {"already_registered": 1}
            try:
                cur_mode = publish_sync("System/GetMode", None)
            except Exception:
                cur_mode = None
            if isinstance(cur_mode, str):
                cur_mode = cur_mode.strip()
            if cur_mode == MODE_REGISTRATION:
                try:
                    publish_sync("System/SetMode", MODE_NORMAL)
                except Exception:
                    pass
                try:
                    publish_sync("Positioning/Start", True)
                except Exception:
                    pass
                extra["resynced_after_reboot"] = 1
                log_info(
                    "[MQTT] Re-synced mode (registered but mode was Registration Model)."
                )
            self._mqtt_ctrl_publish_ack("reg", cmd, val, ok=1, extra=extra)
            log_info("[MQTT] Registration ack (already registered).")
            return
        
        
        save_ok = self._save_registered_flag(True)
        self._registered = True if save_ok else False

        try:
            if self._registered:
                publish_sync("System/SetMode", MODE_NORMAL)
        except Exception:
            pass
        if self._registered:
            try:
                now_ms = utime.ticks_ms()
                if (
                    not self._last_register_beep_ms
                    or utime.ticks_diff(now_ms, self._last_register_beep_ms) > 5000
                ):
                    publish_sync("Buzzer/once", 1)
                    self._last_register_beep_ms = now_ms
            except Exception:
                pass
        try:
            publish_sync("Positioning/Start", True)
        except Exception:
            pass
        if self._registered:
            try:
                publish_sync("Heartbeat/TriggerNow", {"reason": "first_register"})
            except Exception:
                pass
        self._mqtt_ctrl_publish_ack(
            "reg", cmd, val, ok=1, extra={"persisted": 1 if save_ok else 0}
        )
        log_info("[MQTT] Registration confirmed, switched to normal mode.")

    def _mqtt_handle_mode(self, cmd, val):
        try:
            cur_mode = publish_sync("System/GetMode")
        except Exception:
            cur_mode = None
        if cmd == "find_car_off":
            ext_res = publish_sync("System/ExitFindCar", None)
            if isinstance(ext_res, dict) and int(ext_res.get("ok", 0)) == 1:
                try:
                    publish_sync("VehiclePolicy/ResyncHeartbeat", None)
                except Exception:
                    pass
                self._mqtt_ctrl_publish_ack(
                    "mode",
                    cmd,
                    val,
                    ok=1,
                    extra={"restored_mode": ext_res.get("restored_mode")},
                )
                return
            self._mqtt_ctrl_publish_ack(
                "mode",
                cmd,
                val,
                ok=1,
                extra={"already_off": 1},
            )
            return
        if cmd == "find_car_delay":
            ext_res = publish_sync("System/ExtendFindCar", {"extend_s": 300})
            if isinstance(ext_res, dict) and int(ext_res.get("ok", 0)) == 1:
                self._mqtt_ctrl_publish_ack(
                    "mode",
                    cmd,
                    val,
                    ok=1,
                    extra={
                        "extended_s": int(ext_res.get("extended_s", 300)),
                        "expires_in_s": int(ext_res.get("expires_in_s", 300)),
                    },
                )
                return
            self._mqtt_ctrl_publish_error(
                "find_car_not_active",
                {"cmd": cmd, "need_mode": MODE_FIND_CAR, "current_mode": cur_mode},
            )
            return
        mode_actions = {
            "normal": {
                "target_mode": MODE_NORMAL,
                "same_mode_msg": "[MQTT] Mode normal ignored (already in normal)",
                "enable_msg": "[MQTT] Enabling Normal Mode",
                "post_actions": [("Buzzer/once", 1), ("Positioning/Start", True)],
                "ack_on_same_mode": False,
                "same_mode_extra": None,
            },
            "power_saving": {
                "target_mode": MODE_POWER_SAVING,
                "same_mode_msg": "[MQTT] Mode power_saving ignored (already in power_saving)",
                "enable_msg": "[MQTT] Enabling Power Saving Mode",
                "post_actions": [("Buzzer/once", 0.2)],
                "ack_on_same_mode": False,
                "same_mode_extra": None,
            },
            "find_car": {
                "target_mode": MODE_FIND_CAR,
                "same_mode_msg": "[MQTT] Mode find_car ignored (already in find_car)",
                "enable_msg": "[MQTT] Enabling Find Car Mode",
                "post_actions": [("Buzzer/multiple", [3, 0.2])],
                "ack_on_same_mode": True,
                "same_mode_extra": {"already": 1},
            },
        }
        action = mode_actions.get(cmd)
        if action is None:
            self._mqtt_ctrl_publish_error("unknown_mode_cmd", {"cmd": cmd})
            return

        same_mode_check = action.get("same_mode_check")
        if same_mode_check is None:
            is_same_mode = cur_mode == action["target_mode"]
        else:
            try:
                is_same_mode = bool(same_mode_check(cur_mode))
            except Exception:
                is_same_mode = False
        if is_same_mode:
            log_debug(action["same_mode_msg"])
            if action.get("ack_on_same_mode"):
                self._mqtt_ctrl_publish_ack(
                    "mode", cmd, val, ok=1, extra=action.get("same_mode_extra")
                )
            return

        log_info(action["enable_msg"])
        try:
            publish_sync("System/SetMode", action["target_mode"])
        except Exception:
            pass
        for topic, payload in action.get("post_actions", []):
            try:
                publish_sync(topic, payload)
            except Exception:
                pass
        self._mqtt_ctrl_publish_ack("mode", cmd, val, ok=1)
        return

    def _mqtt_handle_ota(self, cmd, val):
        body = self._mqtt_strip_ctrl_meta(val)
        ota_payload = None
        if body.get("type") == "firmware" and body.get("url"):
            ota_payload = body
        elif body.get("type") == "archive" and body.get("url"):
            ota_payload = body
        elif body.get("files") or body.get("urls"):
            ota_payload = body
        if ota_payload:
            publish_sync("OTA/Start", ota_payload)
            try:
                record_power_event(
                    "ota_start",
                    {"source": "mqtt_act", "ota_type": ota_payload.get("type", "unknown")},
                    module="mqtt_client",
                )
            except Exception:
                pass
            self._mqtt_ctrl_publish_ack("ota", cmd, val, ok=1, extra={"accepted": 1})
            return
        self._mqtt_ctrl_publish_error(
            "bad_ota_val",
            {
                "hint": "expected firmware|archive url or files|urls",
                "got_keys": list(body.keys()),
            },
        )

    def _mqtt_act_report_cycle_logs(self, cmd, val):
        max_events = None
        if isinstance(val, dict) and val:
            try:
                max_events = val.get("max_events", None)
            except Exception:
                max_events = None
        token = self._mqtt_ctrl_extract_token(val)
        try:
            from service.cycle_log_service import report_and_clear_cycle_logs

            res = report_and_clear_cycle_logs(self, token=token, max_events=max_events)
        except Exception:
            res = {
                "ok": 0,
                "reported": 0,
                "pending_before": 0,
                "pending_after": 0,
                "reason": "exception",
            }
        ok_flag = 1 if res.get("ok") else 0
        self._mqtt_ctrl_publish_ack("act", cmd, val, ok=ok_flag, extra=res)

    def _mqtt_handle_act(self, cmd, val):
        if cmd == "report_cycle_logs":
            self._mqtt_act_report_cycle_logs(cmd, val)
            return
        if cmd == "gnss":
            body = self._mqtt_strip_ctrl_meta(val)
            en = None
            for k in ("enable", "v", "value", "on"):
                if k in body:
                    en = bool(body.get(k))
                    break
            if en is None:
                self._mqtt_ctrl_publish_error(
                    "bad_gnss_val",
                    {"need_one_of": ["enable", "v", "value", "on"], "got_keys": list(body.keys())},
                )
                return
            publish_sync("gnssEnable", en)
            self._mqtt_ctrl_publish_ack(
                "act", cmd, val, ok=1, extra={"enabled": en}
            )
            return
        if cmd == "buzzer":
            body = self._mqtt_strip_ctrl_meta(val)
            p = body.get("pattern", body.get("p", body.get("val")))
            if p == 1:
                publish_sync("Buzzer/once", 1)
                self._mqtt_ctrl_publish_ack(
                    "act", cmd, val, ok=1, extra={"pattern": 1}
                )
                return
            if p == 2:
                publish_sync("Buzzer/multiple", [10, 0.2])
                self._mqtt_ctrl_publish_ack(
                    "act", cmd, val, ok=1, extra={"pattern": 2}
                )
                return
            self._mqtt_ctrl_publish_error("bad_buzzer_val", {"pattern": p, "got_keys": list(body.keys())})
            return
        if cmd == "led":
            body = self._mqtt_strip_ctrl_meta(val)
            ledval = body.get("val", body.get("led", body.get("pattern")))
            if isinstance(ledval, list):
                if len(ledval) > 0 and isinstance(ledval[0], list):
                    for item in ledval:
                        publish_sync("ledControl", item)
                else:
                    publish_sync("ledControl", ledval)
                self._mqtt_ctrl_publish_ack("act", cmd, val, ok=1)
                return
            self._mqtt_ctrl_publish_error(
                "bad_led_val", {"detail": "val|led|pattern must be list", "got_keys": list(body.keys())}
            )
            return
        if cmd == "loc_once":
            once_val = self._mqtt_strip_ctrl_meta(val)
            ok = publish_sync("Positioning/LocOnce", once_val)
            if ok is not True:
                self._mqtt_ctrl_publish_error(
                    "loc_once_busy", {"detail": "already_in_progress"}
                )
                return
            self._mqtt_ctrl_publish_ack("act", cmd, val, ok=1, extra={"started": 1})
            return
        self._mqtt_ctrl_publish_error("unknown_act_cmd", {"cmd": cmd})

    def _mqtt_dispatch_control(self, t, cmd, val):
        """按 type 分发；未知 type 回错。"""
        if t == "reg" and (cmd == "register" or cmd == "reg"):
            self._mqtt_handle_reg(cmd, val)
            return
        if t == "mode":
            self._mqtt_handle_mode(cmd, val)
            return
        if t == "ota":
            self._mqtt_handle_ota(cmd, val)
            return
        if t == "act":
            self._mqtt_handle_act(cmd, val)
            return
        self._mqtt_ctrl_publish_error("unknown_type", {"type": t})

    def _on_message(self, topic, msg):
        """
        收到 MQTT 消息的回调
        严格协议：仅接受长键名 JSON
        - type: "mode" | "act" | "ota" | "reg"
        - cmd : 具体命令
        - val : 参数值

        注意：已收敛命令形式，不再兼容短键 {t,c,v}、旧扁平字段、旧格式注册/OTA。
        val 必须为 dict，且含非空 token/tk/nonce（由云端生成）；否则回 err/missing_token。
        """
        try:
            self._touch_activity()
            log_debug("[MQTT] Recv from {}: {}".format(topic, msg))
            try:
                data = ujson.loads(msg)
            except Exception as e:
                log_warn("JSON error:", e)
                return

            if not isinstance(data, dict):
                self._mqtt_ctrl_publish_error("payload_not_object")
                return
            if ("type" not in data) or ("cmd" not in data) or ("val" not in data):
                self._mqtt_ctrl_publish_error(
                    "missing_keys",
                    {"need": ["type", "cmd", "val"], "got": list(data.keys())},
                )
                return
            if ("t" in data) or ("c" in data) or ("v" in data):
                self._mqtt_ctrl_publish_error(
                    "short_keys_not_allowed",
                    {"got": [k for k in ("t", "c", "v") if k in data]},
                )
                return

            t = data.get("type")
            cmd = data.get("cmd")
            val = data.get("val")

            if not self._mqtt_pass_registration_gate(t, cmd):
                return

            
            if not isinstance(val, dict):
                self._mqtt_ctrl_publish_error(
                    "missing_token",
                    {
                        "detail": "val must be JSON object with token/tk/nonce",
                        "got_type": str(type(val).__name__),
                    },
                )
                return
            if self._mqtt_ctrl_extract_token(val) is None:
                self._mqtt_ctrl_publish_error(
                    "missing_token",
                    {"detail": "val must contain non-empty token, tk, or nonce"},
                )
                return

            token = self._mqtt_ctrl_extract_token(val)
            if self._ctrl_token_seen_before(token):
                try:
                    self._mqtt_ctrl_publish_ack(
                        t, cmd, val, ok=1, extra={"dup": 1}
                    )
                except Exception:
                    pass
                return

            self._mqtt_dispatch_control(t, cmd, val)
        except Exception as e:
            import usys

            log_error("[MQTT] Callback Error:")
            usys.print_exception(e)

    def publish_raw(self, payload, qos=0):
        """
        底层 MQTT 发布（不经业务队列与网络质检）。用于控制面 ack/err 及队列补发。
        :return: True 表示已发出；False 表示未连接或发送失败。
        """
        try:
            payload_len = len(payload) if payload is not None else 0
        except Exception:
            payload_len = 0
        if not self.connected:
            try:
                record_power_event(
                    "mqtt_tx",
                    {
                        "ok": 0,
                        "reason": "not_connected",
                        "bytes": int(payload_len),
                        "qos": int(qos),
                    },
                    module="mqtt_client",
                )
            except Exception:
                pass
            return False
        try:
            self._io_lock.acquire()
            self._client_publish(self.pub_topic, payload, qos=qos)
            self._io_lock.release()
            self._touch_activity()
            try:
                record_power_event(
                    "mqtt_tx",
                    {"ok": 1, "bytes": int(payload_len), "qos": int(qos)},
                    module="mqtt_client",
                )
            except Exception:
                pass
            return True
        except Exception as e:
            try:
                self._io_lock.release()
            except Exception:
                pass
            log_error("MQTT publish error:", e)
            diag = self._log_mqtt_error(e, "publish")
            try:
                record_power_event(
                    "mqtt_tx",
                    {
                        "ok": 0,
                        "reason": str(diag.get("category")),
                        "bytes": int(payload_len),
                        "qos": int(qos),
                    },
                    module="mqtt_client",
                )
            except Exception:
                pass
            self.connected = False
            return False

    def publish(self, payload):
        """
        与 publish_raw 相同，保留给协议回调等控制面发送。
        """
        self.publish_raw(payload, qos=0)

    def publish_telemetry(self, payload):
        """
        设备业务数据上报（hb/act/bat/loc/ver/ota 等）：载荷为 CBOR 编码的 bytes；
        先网络质量检测，质量好则直发，否则持久化队列，恢复后分批补发。
        """
        try:
            from service.report_queue import report_queue_submit

            report_queue_submit(self, payload)
        except Exception as e:
            log_error("[MQTT] publish_telemetry error:", e)

    

    def _client_publish(self, topic, payload, qos=0):
        """
        兼容不同 umqtt 版本的 publish() 参数签名：
        - publish(topic, msg)
        - publish(topic, msg, retain=False, qos=0)
        - publish(topic, msg, qos=0)（少数实现）
        """
        try:
            return self.client.publish(topic, payload, qos=qos)
        except TypeError:
            pass
        try:
            
            return self.client.publish(topic, payload, False, qos)
        except TypeError:
            pass
        try:
            
            return self.client.publish(topic, payload)
        except Exception:
            raise

    def _client_subscribe(self, topic, qos=0):
        """
        兼容不同 umqtt 版本的 subscribe() 参数签名：
        - subscribe(topic)
        - subscribe(topic, qos)
        - subscribe(topic, qos=1)
        """
        try:
            return self.client.subscribe(topic, qos=qos)
        except TypeError:
            pass
        try:
            return self.client.subscribe(topic, qos)
        except TypeError:
            pass
        return self.client.subscribe(topic)

    

    def _listen(self):
        """
        监听线程的主循环
        阻塞等待 MQTT 消息
        """
        utime.sleep(1)
        try:
            while self.connected:
                try:
                    
                    self.client.wait_msg()
                    self._touch_activity()
                except OSError as e:
                    
                    try:
                        code = e.args[0]
                    except Exception:
                        code = None
                    if code == 110:
                        continue
                    
                    
                    
                    log_warn(
                        "MQTT wait error (stop listen, will reconnect in main loop):", e
                    )
                    self._log_mqtt_error(e, "wait_msg")
                    self.connected = False
                    try:
                        self.client.disconnect()
                    except Exception:
                        pass
                    break
                except Exception as e:
                    log_warn(
                        "MQTT wait error (stop listen, will reconnect in main loop):", e
                    )
                    self._log_mqtt_error(e, "wait_msg")
                    self.connected = False
                    try:
                        self.client.disconnect()
                    except Exception:
                        pass
                    break
        finally:
            
            self._listen_started = False

    def _on_error(self, err):
        """
        底层错误回调
        """
        log_warn("MQTT error:", err)
        
        if err == "reconnect_success":
            self._touch_activity()
            try:
                self._client_subscribe(self.sub_topic, qos=1)
                log_info("Re-subscribed to", self.sub_topic)
            except Exception as e:
                log_error("Re-subscribe error:", e)

    def _adjust_stack(self):
        """
        根据硬件平台调整线程栈大小
        避免内存溢出或浪费
        """
        try:
            
            
            
            machine = uos.uname()[4]
            log_debug("[System] Machine info:", machine)

            
            if "EG800Z" in machine or "EC600E" in machine or "EC800E" in machine:
                _thread.stack_size(32 * 1024)  
            elif "FCM362K" in machine:
                _thread.stack_size(8 * 1024)
            else:
                _thread.stack_size(32 * 1024)

            log_debug("[System] Thread stack size set.")
        except Exception as e:
            
            log_warn("[System] Stack adjust error or default:", e)
            _thread.stack_size(16 * 1024)  



_mqtt_app = None


def mqtt_start():
    """
    模块级启动函数，供 main.py 调用
    """
    global _mqtt_app
    if _mqtt_app is None:
        
        _mqtt_app = MQTTClientApp()
        _mqtt_app.start()
    return _mqtt_app
