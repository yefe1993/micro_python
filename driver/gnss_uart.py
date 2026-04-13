import ure
import log
import utime
import _thread
import uos
import ujson
from machine import UART, Pin
from usr.driver.power_manager import PowerManager

from usr.utils.logger import log_debug, log_info, log_warn, log_error
from service.event_mesh import publish_sync as _event_publish_sync


class _LogShim:
    """把驱动层的 log 输出统一转发到 utils/logger.py，受 LOG_LEVEL 控制。"""

    def __init__(self, name):
        self._name = name

    def debug(self, *args):
        log_debug("{}:".format(self._name), *args)

    def info(self, *args):
        log_info("{}:".format(self._name), *args)

    def warn(self, *args):
        log_warn("{}:".format(self._name), *args)

    def error(self, *args):
        log_error("{}:".format(self._name), *args)


class UartDevice:
    """
    UART 设备基类
    封装串口基本读写操作
    """

    def __init__(self, uart_no=UART.UART0, baud=115200):
        self.uart = UART(uart_no, baud, 8, 0, 1, 0)

    def read(self):
        """
        读取串口数据
        :return: 字符串数据 或 None
        """
        size = self.uart.any()
        if size:
            try:
                
                return self.uart.read(size).decode("utf-8", "ignore")
            except:
                return None
        return None

    def write(self, data):
        """
        写入数据到串口
        """
        self.uart.write(data)


class ATGM336H(UartDevice):
    """
    ATGM336H GNSS 模块驱动
    继承自 UartDevice
    """

    def __init__(self):
        
        self.power = Pin(Pin.GPIO38, Pin.OUT, Pin.PULL_DISABLE, 0)
        super().__init__()

    def sleep(self):
        """
        让模块进入休眠（GPIO38 拉低）并关闭串口
        """
        self.power.write(0)
        self.uart.close()

    def wake(self):
        """
        唤醒模块（GPIO38 拉高）并初始化串口
        """
        self.power.write(1)
        
        self.uart.init(115200, 8, 0, 1, 0)

    def get_boot_mode(self):
        """
        判断启动模式 (Hot/Warm/Cold)
        通过发送 $PCAS10,2*1E 查询系统配置
        返回: 'COLD', 'WARM', 'HOT', 或 'UNKNOWN'
        注意：此方法需在 wake() 后调用，且会阻塞等待响应
        """
        
        cmd = "$PCAS10,2*1E\r\n"
        self.write(cmd)

        
        start_t = utime.ticks_ms()
        while utime.ticks_diff(utime.ticks_ms(), start_t) < 500:
            raw = self.read()
            if raw and "$PCAS10,2" in raw:
                
                
                try:
                    parts = raw.split(",")
                    if len(parts) > 2:
                        mode_val = parts[2]
                        if mode_val == "0":
                            return "COLD"
                        if mode_val == "1":
                            return "WARM"
                        if mode_val == "2":
                            return "HOT"
                except:
                    pass
            utime.sleep_ms(50)

        return "UNKNOWN"

    def query_config(self):
        """
        查询当前模块配置（通过 $PCAS05）。
        返回原始响应行（字符串）或 None。
        注意：此方法需在 wake() 后调用，且会阻塞等待响应。
        """
        try:
            
            self.write(self.nmea("PCAS05"))
        except Exception:
            return None

        start_t = utime.ticks_ms()
        while utime.ticks_diff(utime.ticks_ms(), start_t) < 500:
            raw = self.read()
            if raw and "$PCAS05" in raw:
                
                try:
                    for line in raw.split("\n"):
                        if "$PCAS05" in line:
                            return line.strip()
                except Exception:
                    return raw.strip()
            utime.sleep_ms(50)
        return None

    def nmea(self, cmd):
        """
        构造 NMEA 协议指令（带校验和）
        """
        checksum = 0
        for c in cmd:
            checksum ^= ord(c)
        return "${}*{:02X}\r\n".format(cmd, checksum)


class GNSS:
    """
    GNSS 业务逻辑层
    负责解析 NMEA 数据并提供定位结果
    """

    _log = _LogShim("GNSS")

    def __init__(self):
        self.dev = ATGM336H()
        self.data = None
        self.running = False
        self._rx_buffer = ""
        
        self._aid_state = {
            "rtc_valid": False,
            "has_last_fix": False,
            "last_fix_age_s": None,
            "last_off_age_s": None,
            "quality_ok": False,
            "context_ok": False,
            "dev_boot_mode": "UNKNOWN",
            "desired_mode": "UNKNOWN",
        }
        self._last_fix_path = "/usr/.gnss_last_fix.json"
        self._ctx_path = "/usr/.gnss_ctx.json"
        
        self._hot_fix_max_age_s = 30 * 60  
        self._hot_context_max_age_s = 5 * 60  
        self._hot_min_sat_used = 4  
        self._hot_min_snr_avg = 25.0  
        
        
        
        self._sat_used_cache = 0
        self._snr_avg_cache = 0.0
        
        self._sat_stats_ts = 0
        
        self._sat_stats_ttl_s = 120

    def _is_rtc_time_valid(self):
        """
        判断系统时间是否可信（用于 Warm/Hot 决策）。
        QuecPython 上若 RTC 未对时，localtime_ex/mktime_ex 可能不可用或返回异常年份。
        """
        try:
            if hasattr(utime, "localtime_ex"):
                t = utime.localtime_ex()
            else:
                t = utime.localtime()
            
            y = int(t[0]) if t and len(t) >= 1 else 0
            return y >= 2020
        except Exception:
            return False

    def _rtc_now_ts(self):
        """
        统一获取 RTC 绝对时间戳。
        失败时返回 None，不回退到 utime.time()，避免与“开机秒数”混用导致 age 异常。
        """
        try:
            if hasattr(utime, "mktime_ex") and hasattr(utime, "localtime_ex"):
                return int(utime.mktime_ex(utime.localtime_ex()))
        except Exception:
            pass
        return None

    def _load_last_fix(self):
        """
        读取上次有效定位（位置/时间），用于决定是否可 Warm/Hot。
        返回 (dict_or_none, age_s_or_none)
        """
        try:
            st = uos.stat(self._last_fix_path)
        except Exception:
            return (None, None)
        try:
            with open(self._last_fix_path, "r") as f:
                obj = ujson.loads(f.read() or "{}")
        except Exception:
            return (None, None)
        ts = None
        try:
            ts = int(obj.get("ts"))
        except Exception:
            ts = None
        age = None
        if ts is not None:
            now_ts = self._rtc_now_ts()
            if now_ts is not None:
                try:
                    age = int(now_ts) - int(ts)
                except Exception:
                    age = None
        return (obj if isinstance(obj, dict) else None, age)

    def _load_last_off_age(self):
        """
        读取上次 GNSS 关闭时间，估算上下文是否仍可用于 HOT。
        返回 age_s 或 None。
        """
        try:
            with open(self._ctx_path, "r") as f:
                obj = ujson.loads(f.read() or "{}")
        except Exception:
            return None
        try:
            off_ts = int(obj.get("off_ts"))
        except Exception:
            return None
        now_ts = self._rtc_now_ts()
        if now_ts is None:
            return None
        try:
            age = int(now_ts) - int(off_ts)
            return age if age >= 0 else None
        except Exception:
            return None

    def _save_last_off_ts(self):
        """
        记录本次 GNSS 关闭时刻，用于下次启动评估上下文可用性。
        """
        try:
            ts = self._rtc_now_ts()
            if ts is None:
                return
            with open(self._ctx_path, "w") as f:
                f.write(ujson.dumps({"off_ts": int(ts)}))
        except Exception:
            pass

    def _save_last_fix(self, data):
        """
        保存最近一次有效定位，供下次启动评估是否可 Hot/Warm。
        data: [lat, lng, speed, sat_used, snr_avg]
        """
        try:
            if not isinstance(data, (list, tuple)) or len(data) < 2:
                return
            lat = data[0]
            lng = data[1]
            ts = self._rtc_now_ts()
            if ts is None:
                
                return
            sat_used = 0
            snr_avg = 0.0
            if len(data) >= 4 and isinstance(data[3], (int, float)):
                sat_used = int(data[3])
            if len(data) >= 5 and isinstance(data[4], (int, float)):
                snr_avg = float(data[4])
            obj = {
                "lat": lat,
                "lng": lng,
                "ts": int(ts),
                "sat_used": sat_used,
                "snr_avg": snr_avg,
            }
            with open(self._last_fix_path, "w") as f:
                f.write(ujson.dumps(obj))
        except Exception:
            
            pass

    def _evaluate_startup_mode(self):
        """
        按“星历/位置/时间”可用性进行启动模式判断：
        - 有可信 RTC + 有近期 last_fix：倾向 HOT（或 Warm+位置辅助）
        - 有可信 RTC：倾向 WARM（时间辅助）
        - 否则：COLD
        注意：这里的 desired_mode 是“策略判断”，并不强制改变模块内部模式（避免下发未知指令导致风险）。
        """
        rtc_valid = self._is_rtc_time_valid()
        last_fix, age_s = self._load_last_fix()
        has_last_fix = (
            bool(last_fix)
            and ("lat" in last_fix)
            and ("lng" in last_fix)
            and isinstance(age_s, int)
            and age_s >= 0
        )
        off_age_s = self._load_last_off_age()

        sat_used = 0
        snr_avg = 0.0
        if isinstance(last_fix, dict):
            try:
                sat_used = int(last_fix.get("sat_used", 0) or 0)
            except Exception:
                sat_used = 0
            try:
                snr_avg = float(last_fix.get("snr_avg", 0.0) or 0.0)
            except Exception:
                snr_avg = 0.0

        desired = "COLD"
        quality_ok = (sat_used >= self._hot_min_sat_used) and (
            snr_avg >= self._hot_min_snr_avg
        )
        context_ok = isinstance(off_age_s, int) and (
            off_age_s <= self._hot_context_max_age_s
        )
        if rtc_valid:
            desired = "WARM"
            try:
                strict_hot_ok = (
                    has_last_fix
                    and age_s is not None
                    and age_s <= self._hot_fix_max_age_s
                    and quality_ok
                    and context_ok
                )
                hot_candidate = has_last_fix and age_s is not None and age_s <= 6 * 3600
                if strict_hot_ok:
                    desired = "HOT"
                elif hot_candidate:
                    desired = "HOT_CANDIDATE"
            except Exception:
                pass

        self._aid_state["rtc_valid"] = bool(rtc_valid)
        self._aid_state["has_last_fix"] = bool(has_last_fix)
        self._aid_state["last_fix_age_s"] = (
            int(age_s) if isinstance(age_s, int) else None
        )
        self._aid_state["last_off_age_s"] = (
            int(off_age_s) if isinstance(off_age_s, int) else None
        )
        self._aid_state["quality_ok"] = bool(quality_ok)
        self._aid_state["context_ok"] = bool(context_ok)
        self._aid_state["desired_mode"] = desired

        try:
            self._log.info(
                "AID eval: rtc_valid={}, has_last_fix={}, last_fix_age_s={}, last_off_age_s={}, quality_ok={}, context_ok={}, desired={}".format(
                    self._aid_state["rtc_valid"],
                    self._aid_state["has_last_fix"],
                    self._aid_state["last_fix_age_s"],
                    self._aid_state["last_off_age_s"],
                    self._aid_state["quality_ok"],
                    self._aid_state["context_ok"],
                    self._aid_state["desired_mode"],
                )
            )
        except Exception:
            pass

    def _starts_with_any(self, line, prefixes):
        """
        兼容部分运行时不支持 str.startswith(tuple) 的情况
        """
        for p in prefixes:
            if line.startswith(p):
                return True
        return False

    def _split_nmea_lines(self, raw):
        """
        兼容性分行：避免依赖 splitlines()
        """
        if not raw:
            return []
        lines = raw.split("\n")
        out = []
        for line in lines:
            line = line.strip()
            if line.endswith("\r"):
                line = line[:-1]
            if line:
                out.append(line)
        return out

    def _nmea_line_body(self, line):
        """去掉 * 校验段，避免 split 后末字段带 *xx 影响 GSA 槽位判断"""
        if not line:
            return line
        star = line.find("*")
        if star >= 0:
            return line[:star]
        return line

    def _extract_sat_stats(self, raw):
        """
        从 NMEA 数据中提取卫星使用数量和平均信噪比
        对应上报里的 sat_used / snr_avg
        sat_used 优先来自 GSA（参与解算）；若无 GSA 或解析为 0，则用 GSV 本句内
        带 PRN 的卫星槽位数近似「可见星数」（部分模块只发 GSV 不发 GSA）
        """
        sat_used = 0
        snr_sum = 0.0
        snr_cnt = 0
        gsv_slot_cnt = 0  

        for line in self._split_nmea_lines(raw):
            if not line.startswith("$"):
                continue
            line = self._nmea_line_body(line)

            
            if self._starts_with_any(line, ("$GPGSA", "$GNGSA", "$BDGSA", "$GLGSA")):
                parts = line.split(",")
                
                used = 0
                for i in range(3, min(len(parts), 15)):
                    p = parts[i].strip() if parts[i] else ""
                    if p:
                        used += 1
                if used > 0:
                    sat_used = used

            
            if self._starts_with_any(line, ("$GPGSV", "$GNGSV", "$BDGSV", "$GLGSV")):
                parts = line.split(",")
                
                
                idx = 4
                while idx + 3 < len(parts):
                    prn = (parts[idx] or "").strip()
                    snr_str = parts[idx + 3]
                    if prn:
                        gsv_slot_cnt += 1
                    if snr_str:
                        try:
                            snr_val = float(snr_str)
                            snr_sum += snr_val
                            snr_cnt += 1
                        except Exception:
                            pass
                    idx += 4

        snr_avg = 0.0
        if snr_cnt > 0:
            snr_avg = round(snr_sum / snr_cnt, 1)

        
        if sat_used <= 0 and gsv_slot_cnt > 0:
            sat_used = gsv_slot_cnt
        
        if sat_used <= 0 and snr_cnt > 0:
            sat_used = snr_cnt

        return sat_used, snr_avg

    def _ddmm_to_dddd(self, lat, lng):
        """
        坐标转换：度分格式 (DDMM.MMMM) -> 度格式 (DD.DDDD)
        """
        return (
            int(lat / 100) + (lat % 100) / 60,
            int(lng / 100) + (lng % 100) / 60,
        )

    def parse(self, raw):
        """
        解析 NMEA GNRMC 语句
        :param raw: 原始串口数据
        :return: 解析后的定位数组 或 None
                 [lat, lng, speed, sat_used, snr_avg]
        """
        sat_used, snr_avg = self._extract_sat_stats(raw)
        
        if sat_used > 0:
            self._sat_used_cache = sat_used
        if snr_avg > 0:
            self._snr_avg_cache = snr_avg
        if sat_used > 0 or snr_avg > 0:
            try:
                self._sat_stats_ts = utime.time()
            except Exception:
                self._sat_stats_ts = 0
        
        cache_fresh = False
        try:
            if self._sat_stats_ts > 0:
                cache_fresh = (
                    utime.time() - self._sat_stats_ts
                ) <= self._sat_stats_ttl_s
        except Exception:
            cache_fresh = False
        if cache_fresh:
            if sat_used <= 0:
                sat_used = self._sat_used_cache
            if snr_avg <= 0:
                snr_avg = self._snr_avg_cache
        else:
            
            
            
            if sat_used <= 0 and self._sat_used_cache > 0:
                sat_used = self._sat_used_cache
            if snr_avg <= 0 and self._snr_avg_cache > 0.0:
                snr_avg = self._snr_avg_cache

        
        rmc_prefixes = ("$GNRMC", "$GPRMC", "$GLRMC", "$BDRMC")
        for line in self._split_nmea_lines(raw):
            if not line or not self._starts_with_any(line, rmc_prefixes):
                continue

            parts = line.split(",")
            
            if len(parts) < 12:
                continue

            
            if parts[2] != "A":
                continue

            try:
                lat_raw = float(parts[3])
                lng_raw = float(parts[5])

                lat = int(lat_raw / 100) + (lat_raw % 100) / 60
                lng = int(lng_raw / 100) + (lng_raw % 100) / 60

                if parts[4] == "S":
                    lat = -lat
                if parts[6] == "W":
                    lng = -lng

                lat = round(lat, 5)
                lng = round(lng, 5)

                speed = float(parts[7]) * 1.852 if parts[7] else 0.0
                speed = round(speed, 2)

                return [lat, lng, speed, sat_used, snr_avg]
            except ValueError:
                continue

        return None

    def start(self):
        """
        启动 GNSS 线程
        """
        
        
        
        
        self.data = None
        self._rx_buffer = ""
        
        
        self._evaluate_startup_mode()
        try:
            _event_publish_sync(
                "GNSS/StartupMode",
                self._aid_state.get("desired_mode") or "UNKNOWN",
            )
        except Exception:
            pass
        if not self.running:
            self.running = True
            _thread.start_new_thread(self._run, ())

    def stop(self):
        """
        停止 GNSS 线程
        """
        self.running = False
        self._save_last_off_ts()

    def _run(self):
        """
        GNSS 读取线程主循环
        """
        
        PowerManager.acquire_wakelock("GNSS_LOCK")
        try:
            self.dev.wake()
            utime.sleep(1)  

            
            desired = (self._aid_state.get("desired_mode") or "UNKNOWN").upper()
            pcas06 = None
            if desired == "HOT":
                pcas06 = "PCAS06,1"
            elif desired == "HOT_CANDIDATE":
                
                pcas06 = "PCAS06,2"
            elif desired == "WARM":
                pcas06 = "PCAS06,2"
            elif desired == "COLD":
                pcas06 = "PCAS06,3"
            if pcas06:
                try:
                    self.dev.write(self.dev.nmea(pcas06))
                    self._log.info("Sent startup mode: {} ({})".format(desired, pcas06))
                    utime.sleep_ms(200)
                except Exception as e:
                    self._log.warn("Send {} failed: {}".format(pcas06, e))

            
            try:
                cfg = self.dev.query_config()
                if cfg:
                    self._log.info("Device config (PCAS05): {}".format(cfg))
                else:
                    self._log.warn("Device config (PCAS05) not available")
            except Exception as e:
                self._log.warn("PCAS05 query failed: {}".format(e))

            while self.running:
                try:
                    raw = self.dev.read()
                    if raw:
                        
                        self._rx_buffer += raw
                        while True:
                            idx = self._rx_buffer.find("\r\n")
                            if idx < 0:
                                break
                            line = self._rx_buffer[:idx]
                            self._rx_buffer = self._rx_buffer[idx + 2 :]

                            if not line:
                                continue
                            sentence = line + "\r\n"
                            data = self.parse(sentence)
                            if data:
                                
                                self.data = data
                                try:
                                    self._save_last_fix(data)
                                except Exception:
                                    pass
                                self._log.info("Location fix: {}".format(data))
                    
                    
                except Exception as e:
                    self._log.error("Parse error: {}".format(e))

                utime.sleep_ms(200)

            self.dev.sleep()
        finally:
            
            PowerManager.release_wakelock("GNSS_LOCK")

    def get(self):
        """
        获取最新的定位数据
        注意：获取后自动清除，确保下次获取的是新数据
        """
        data = self.data
        self.data = None
        return data
