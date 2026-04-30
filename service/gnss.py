import _thread
import uos
import ujson
import utime

from usr.driver.power_manager import PowerManager
from usr.utils.logger import log_debug, log_info, log_warn, log_error

from driver.gnss_uart import ATGM336H
from service.event_mesh import publish_sync as _event_publish_sync, subscribe as _event_subscribe
from service.gnss_sbas import GGA_Q_GPS, GGA_Q_UNKNOWN, SbasModule


class _LogShim:
    """把 GNSS 业务层 log 输出统一转发到 utils/logger.py，受 LOG_LEVEL 控制。"""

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


class GNSS:
    """
    GNSS 业务层：NMEA 解析、辅助定位策略、持久化、线程与事件。
    硬件访问通过 driver.gnss_uart.ATGM336H。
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
        self._aid_cache_path = "/usr/.gnss_aid_cache.json"

        self._hot_fix_max_age_s = 30 * 60
        self._hot_context_max_age_s = 5 * 60
        self._hot_min_sat_used = 4
        self._hot_min_snr_avg = 25.0

        self._sat_used_cache = 0
        self._snr_avg_cache = 0.0
        self._hdop_cache = 99.9

        self._sat_stats_ts = 0

        self._sat_stats_ttl_s = 120

        # 多星座：$PCAS04,mode（中科协议）。
        # 默认 7=GPS+北斗+GLONASS：兼顾海外（GPS/GLONASS 几何与可用性）与国内测试（北斗），
        # 具体以模块硬件/固件是否支持为准；不支持时模块通常会忽略不存在的系统。
        # 若需纯海外双模可改为 5=GPS+GLONASS；纯国内可改为 3=GPS+北斗。
        self._pcas04_mode = 7
        # PCAS15：SBAS/QZSS 独立模块（service.gnss_sbas）；伽利略不在 PCAS04 的 1~7 枚举里。
        self._sbas = SbasModule(
            enabled=True, sbas_enabled=True, qzss_enabled=True
        )
        # 下一次 start() 时强制覆盖热温冷策略（一次性，由 PositioningApp 等在 HOT 超时后改 WARM）
        self._startup_mode_override = None
        # 单行 RMC / GGA 时间窗：GGA 不抢占 RMC 决判，短窗口内聚合后优先 A，V 或超时再采信 GGA
        self._nmea_pending = None
        self._nmea_rmc_reject_ts = 0
        self._nmea_rmc_reject_st = None
        self._nmea_rmc_gga_window_ms = 300

        try:
            _event_subscribe("System/TimeSync", self._on_time_sync)
        except Exception:
            pass
        try:
            _event_subscribe("GNSS/AidEpo", self._on_aid_epo)
        except Exception:
            pass
        try:
            _event_subscribe("GNSS/SetConstellation", self._on_set_constellation)
        except Exception:
            pass
        try:
            _event_subscribe("GNSS/SetStartupOverride", self._on_set_startup_override)
        except Exception:
            pass
        try:
            _event_subscribe("GNSS/SetSbas", self._on_set_sbas)
        except Exception:
            pass

    def _on_set_startup_override(self, topic, msg):
        try:
            if msg is None:
                return
            s = str(msg).strip().upper()
            if s in ("HOT", "WARM", "COLD"):
                self._startup_mode_override = s
        except Exception:
            pass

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
        data: [lat, lng, speed, sat_used, snr_avg, hdop] 或含第 7 元 fix_quality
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
            hdop = 99.9
            if len(data) >= 4 and isinstance(data[3], (int, float)):
                sat_used = int(data[3])
            if len(data) >= 5 and isinstance(data[4], (int, float)):
                snr_avg = float(data[4])
            if len(data) >= 6 and isinstance(data[5], (int, float)):
                hdop = float(data[5])
            obj = {
                "lat": lat,
                "lng": lng,
                "ts": int(ts),
                "sat_used": sat_used,
                "snr_avg": snr_avg,
                "hdop": hdop,
            }
            if len(data) >= 7 and isinstance(data[6], int) and data[6] >= 0:
                obj["fix_quality"] = int(data[6])
            with open(self._last_fix_path, "w") as f:
                f.write(ujson.dumps(obj))
        except Exception:
            pass

    def _read_aid_cache(self):
        try:
            with open(self._aid_cache_path, "r") as f:
                obj = ujson.loads(f.read() or "{}")
            if isinstance(obj, dict):
                return obj
        except Exception:
            pass
        return {}

    def _write_aid_cache(self, obj):
        if not isinstance(obj, dict):
            return
        try:
            with open(self._aid_cache_path, "w") as f:
                f.write(ujson.dumps(obj))
        except Exception:
            pass

    def _update_aid_cache(self, patch):
        if not isinstance(patch, dict):
            return
        obj = self._read_aid_cache()
        obj.update(patch)
        self._write_aid_cache(obj)

    def _on_time_sync(self, topic, msg):
        ts = self._rtc_now_ts()
        if ts is None:
            return False
        src = "unknown"
        if isinstance(msg, dict):
            try:
                src = str(msg.get("source", "unknown"))
            except Exception:
                src = "unknown"
        self._update_aid_cache(
            {"last_time_sync_ts": int(ts), "last_time_sync_source": src}
        )
        return True

    def _on_set_constellation(self, topic, msg):
        """
        设置下次 GNSS 启动时下发的 PCAS04 工作模式（1~7）。
        msg: int 或 {"mode": int}；生效时机为下一次 gnss 线程 start（已运行则仅更新变量）。
        """
        m = None
        if isinstance(msg, int):
            m = msg
        elif isinstance(msg, dict):
            try:
                m = int(msg.get("mode"))
            except Exception:
                m = None
        if m is None or m < 1 or m > 7:
            return False
        self._pcas04_mode = int(m)
        self._log.info("GNSS constellation mode set to PCAS04 mode={}".format(self._pcas04_mode))
        return True

    def _on_set_sbas(self, topic, msg):
        """
        运行时调整 SBAS/QZSS 策略（PCAS15 在下次 GNSS 线程 start 时生效）。
        msg: True/False 等价于总开关 enabled；或 dict：
             enabled, sbas, qzss (bool)；sbas_body, qzss_body (str，可选)。
        """
        try:
            if isinstance(msg, dict):
                if "enabled" in msg:
                    self._sbas.enabled = bool(msg["enabled"])
                if "sbas" in msg:
                    self._sbas.sbas_enabled = bool(msg["sbas"])
                if "qzss" in msg:
                    self._sbas.qzss_enabled = bool(msg["qzss"])
                b = msg.get("sbas_body")
                if isinstance(b, str) and b.strip():
                    self._sbas.sbas_body = b.strip()
                b = msg.get("qzss_body")
                if isinstance(b, str) and b.strip():
                    self._sbas.qzss_body = b.strip()
            else:
                self._sbas.enabled = bool(msg)
            self._log.info(
                "SBAS policy: enabled={} sbas={} qzss={}".format(
                    self._sbas.enabled,
                    self._sbas.sbas_enabled,
                    self._sbas.qzss_enabled,
                )
            )
        except Exception:
            pass
        return True

    def _on_aid_epo(self, topic, msg):
        """
        记录外部下发的可用 EPO/星历数据（字符串或 {"cmd": "..."}）。
        具体注入指令由 _inject_cached_aid() 尝试执行。
        """
        cmd = None
        if isinstance(msg, str):
            cmd = msg.strip()
        elif isinstance(msg, dict):
            x = msg.get("cmd")
            if isinstance(x, str):
                cmd = x.strip()
        if not cmd:
            return False
        now_ts = self._rtc_now_ts()
        self._update_aid_cache(
            {
                "epo_cmd": cmd,
                "epo_saved_ts": int(now_ts) if isinstance(now_ts, int) else None,
            }
        )
        return True

    def _build_time_aid_candidates(self):
        """
        构造候选时间辅助指令（不同固件兼容性存在差异，逐条尝试）。
        """
        try:
            if hasattr(utime, "localtime_ex"):
                t = utime.localtime_ex()
            else:
                t = utime.localtime()
            y, mo, d, hh, mm, ss = (
                int(t[0]),
                int(t[1]),
                int(t[2]),
                int(t[3]),
                int(t[4]),
                int(t[5]),
            )
            yy = y % 100
            return [
                "PCAS11,{:04d},{:02d},{:02d},{:02d},{:02d},{:02d}".format(
                    y, mo, d, hh, mm, ss
                ),
                "PCAS11,{:02d}{:02d}{:02d}.00,{:02d}{:02d}{:02d}".format(
                    hh, mm, ss, d, mo, yy
                ),
            ]
        except Exception:
            return []

    def _build_pos_aid_candidates(self):
        """
        从上次有效定位构造候选位置辅助指令。
        """
        last_fix, age_s = self._load_last_fix()
        if not isinstance(last_fix, dict):
            return []
        try:
            if age_s is None or int(age_s) < 0 or int(age_s) > 24 * 3600:
                return []
        except Exception:
            return []
        try:
            lat = float(last_fix.get("lat"))
            lng = float(last_fix.get("lng"))
        except Exception:
            return []
        return [
            "PCAS12,{:.6f},{:.6f},0.0".format(lat, lng),
            "PCAS12,{:.6f},{:.6f}".format(lat, lng),
        ]

    def _send_aid_nmea_candidates(self, candidates, tag):
        if not isinstance(candidates, list) or not candidates:
            return False
        for body in candidates:
            try:
                self.dev.write(self.dev.nmea(body))
                self._log.info("AID {} injected: {}".format(tag, body))
                utime.sleep_ms(100)
                return True
            except Exception as e:
                self._log.warn("AID {} inject failed [{}]: {}".format(tag, body, e))
        return False

    def _inject_cached_aid(self):
        """
        在启动定位前尝试注入辅助信息：
        1) 已同步 RTC 时间
        2) 上次有效定位
        3) 缓存的 EPO/星历命令（若有）
        任一失败不影响后续定位流程。
        """
        if self._is_rtc_time_valid():
            self._send_aid_nmea_candidates(self._build_time_aid_candidates(), "time")
        self._send_aid_nmea_candidates(self._build_pos_aid_candidates(), "last_fix")

        cache = self._read_aid_cache()
        epo_cmd = cache.get("epo_cmd") if isinstance(cache, dict) else None
        if isinstance(epo_cmd, str) and epo_cmd:
            try:
                body = epo_cmd.strip()
                if body.startswith("$"):
                    self.dev.write(body + ("\r\n" if not body.endswith("\r\n") else ""))
                else:
                    self.dev.write(self.dev.nmea(body))
                self._log.info("AID epo injected.")
                utime.sleep_ms(100)
            except Exception as e:
                self._log.warn("AID epo inject failed: {}".format(e))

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
                if strict_hot_ok:
                    desired = "HOT"
            except Exception:
                pass

        override = self._startup_mode_override
        if override:
            try:
                ou = str(override).strip().upper()
                if ou in ("HOT", "WARM", "COLD"):
                    desired = ou
                    self._log.info("Startup mode override -> {}".format(desired))
            except Exception:
                pass
            self._startup_mode_override = None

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

    def _nmea_ms(self):
        try:
            return utime.ticks_ms()
        except Exception:
            return 0

    def _nmea_ticks_elapsed(self, t0, ms):
        if t0 == 0:
            return True
        try:
            return utime.ticks_diff(self._nmea_ms(), t0) >= int(ms)
        except Exception:
            return True

    def _nmea_reject_fresh_in_window(self):
        if self._nmea_rmc_reject_st == "V" and not self._nmea_ticks_elapsed(
            self._nmea_rmc_reject_ts, self._nmea_rmc_gga_window_ms
        ):
            return True
        return False

    def _nmea_clear_rmc_gga_defer(self):
        self._nmea_pending = None
        self._nmea_rmc_reject_ts = 0
        self._nmea_rmc_reject_st = None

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
        从 NMEA 数据中提取卫星使用数量、平均信噪比、HDOP
        对应上报里的 sat_used / snr_avg / hdop
        sat_used 优先来自 GSA（参与解算）；若无 GSA 或解析为 0，则用 GSV 本句内
        带 PRN 的卫星槽位数近似「可见星数」（部分模块只发 GSV 不发 GSA）
        """
        sat_used = 0
        snr_sum = 0.0
        snr_cnt = 0
        gsv_slot_cnt = 0
        hdop = 99.9

        for line in self._split_nmea_lines(raw):
            if not line.startswith("$"):
                continue
            line = self._nmea_line_body(line)

            if self._starts_with_any(
                line, ("$GPGSA", "$GNGSA", "$BDGSA", "$GLGSA", "$GAGSA")
            ):
                parts = line.split(",")
                used = 0
                for i in range(3, min(len(parts), 15)):
                    p = parts[i].strip() if parts[i] else ""
                    if p:
                        used += 1
                if used > 0:
                    sat_used = used
                if len(parts) >= 17:
                    try:
                        hd = float(parts[16].strip() if parts[16] else "")
                        if hd > 0:
                            hdop = round(hd, 1)
                    except Exception:
                        pass

            if self._starts_with_any(
                line, ("$GPGSV", "$GNGSV", "$BDGSV", "$GLGSV", "$GAGSV")
            ):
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

        return sat_used, snr_avg, hdop

    def parse(self, raw):
        """
        解析 NMEA 语句并产出定位结果。
        优先使用 RMC(A)。对「单行、非同一 burst」的 RMC/GGA 使用短窗口聚合：先挂起 GGA 决判，
        若窗口内出现 RMC(A) 则采信 RMC；若先出现 RMC(V) 或窗口超时，再采信 GGA，避免 GGA
        比 RMC 先到达时过早抢占。同一 raw 多行仍按行序一次性决判（同批观测量聚合）。
        GGA 单行到达时须从第 8 字段读 HDOP（_extract_sat_stats 仅扫 GSA/GSV，否则 HDOP 恒为无效）。
        :param raw: 原始串口数据
        :return: 解析后的定位数组 或 None
                 [lat, lng, speed, sat_used, snr_avg, hdop, fix_quality]
                 fix_quality: NMEA GGA 质量（见 service.gnss_sbas），无 GGA 时为 -1。
        """
        sat_used, snr_avg, hdop = self._extract_sat_stats(raw)
        fix_quality_out = SbasModule.fix_quality_from_nmea(raw)

        if sat_used > 0:
            self._sat_used_cache = sat_used
        if snr_avg > 0:
            self._snr_avg_cache = snr_avg
        if hdop > 0 and hdop < 99:
            self._hdop_cache = hdop
        if sat_used > 0 or snr_avg > 0 or (hdop > 0 and hdop < 99):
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
            if hdop <= 0 or hdop >= 99:
                hdop = self._hdop_cache
        else:
            if sat_used <= 0 and self._sat_used_cache > 0:
                sat_used = self._sat_used_cache
            if snr_avg <= 0 and self._snr_avg_cache > 0.0:
                snr_avg = self._snr_avg_cache
            if (hdop <= 0 or hdop >= 99) and self._hdop_cache > 0:
                hdop = self._hdop_cache

        def _to_deg(raw_v, hemi, is_lat):
            x = float(raw_v)
            deg = int(x / 100)
            mins = x - deg * 100
            val = deg + mins / 60.0
            if hemi in ("S", "W"):
                val = -val
            return round(val, 5)

        rmc_prefixes = ("$GNRMC", "$GPRMC", "$GLRMC", "$BDRMC", "$GARMC")
        gga_prefixes = ("$GNGGA", "$GPGGA", "$BDGGA", "$GLGGA", "$GAGGA")
        nmea_lines = self._split_nmea_lines(raw)
        single_nmea = len(nmea_lines) == 1

        rmc_status = None
        rmc_seen = False
        gga_fix_flag = 0
        gga_num_sv = 0
        gga_lat = None
        gga_lng = None
        gga_found = False
        gga_hdop = None

        for line in nmea_lines:
            if not line:
                continue

            if self._starts_with_any(line, rmc_prefixes):
                parts = line.split(",")
                if len(parts) < 12:
                    continue
                rmc_seen = True
                rmc_status = parts[2]
                if parts[2] != "A":
                    self._nmea_rmc_reject_ts = self._nmea_ms()
                    self._nmea_rmc_reject_st = (parts[2] or "?").strip()
                    continue
                try:
                    self._nmea_clear_rmc_gga_defer()
                    lat = _to_deg(parts[3], parts[4], True)
                    lng = _to_deg(parts[5], parts[6], False)
                    speed = float(parts[7]) * 1.852 if parts[7] else 0.0
                    speed = round(speed, 2)
                    self._log.info("NMEA: 采用 RMC 有效位(A)，优先于 GGA 挂起/兜底")
                    return [
                        lat,
                        lng,
                        speed,
                        sat_used,
                        snr_avg,
                        hdop,
                        fix_quality_out,
                    ]
                except Exception:
                    continue

            if self._starts_with_any(line, gga_prefixes):
                parts = line.split(",")
                if len(parts) < 10:
                    continue
                try:
                    fs = int(parts[6]) if parts[6] else 0
                except Exception:
                    fs = 0
                try:
                    nsv = int(parts[7]) if parts[7] else 0
                except Exception:
                    nsv = 0
                gga_fix_flag = fs
                gga_num_sv = nsv
                if len(parts) > 8:
                    try:
                        gh = (parts[8] or "").strip()
                        if gh:
                            fv = float(gh)
                            if 0 < fv < 99:
                                gga_hdop = round(fv, 1)
                    except Exception:
                        pass
                if fs <= 0:
                    continue
                try:
                    gga_lat = _to_deg(parts[2], parts[3], True)
                    gga_lng = _to_deg(parts[4], parts[5], False)
                    gga_found = True
                except Exception:
                    gga_found = False

        def _gga_satisfied():
            if not gga_found:
                return None
            sv = max(int(sat_used or 0), int(gga_num_sv or 0))
            sv_ok = sv >= 3
            eff_h = None
            if gga_hdop is not None:
                eff_h = float(gga_hdop)
            elif isinstance(hdop, (int, float)) and 0 < float(hdop) < 99:
                eff_h = float(hdop)
            if eff_h is not None:
                h_ok = eff_h <= 5.0
            else:
                h_ok = (gga_fix_flag >= 2) or (sv >= 4)
            if not (sv_ok and h_ok):
                return None
            if eff_h is not None:
                ohd = eff_h
            elif isinstance(hdop, (int, float)) and 0 < float(hdop) < 99:
                ohd = float(hdop)
            else:
                ohd = 0.0
            fq0 = fix_quality_out
            if fq0 == GGA_Q_UNKNOWN or (
                isinstance(gga_fix_flag, int) and gga_fix_flag > fq0
            ):
                fq0 = int(gga_fix_flag)
            return [gga_lat, gga_lng, 0.0, sat_used, snr_avg, ohd, fq0]

        res = _gga_satisfied()
        if not single_nmea:
            if res:
                ohd0 = res[5]
                self._log.info(
                    "NMEA(多行同批): 聚合决判, GGA 定位 RMC={} fs={} nsv={} hdop={}".format(
                        rmc_status, gga_fix_flag, gga_num_sv, ohd0
                    )
                )
                self._nmea_clear_rmc_gga_defer()
                return res
            if rmc_seen and rmc_status != "A":
                pass
            return None

        # —— 单行入参：时间窗 + 跨句决判，避免 GGA 早于 RMC(V) 时过早输出 ——
        if rmc_seen and rmc_status != "A" and self._nmea_pending:
            out = self._nmea_pending["res"]
            st = rmc_status if rmc_status is not None else "?"
            self._log.info(
                "NMEA(窗内): 本行 RMC={}, 采用先前挂起 GGA 定位(RMC 非 A) lat≈{:.5f}".format(
                    st, float(out[0])
                )
            )
            self._nmea_clear_rmc_gga_defer()
            return out

        if self._nmea_pending and not rmc_seen:
            pt = self._nmea_pending.get("t", 0)
            if self._nmea_ticks_elapsed(pt, self._nmea_rmc_gga_window_ms):
                if gga_found and res:
                    self._log.info(
                        "NMEA(窗内): 挂起已超时(>{}ms), 以本行新 GGA 为准 fs={} nsv={}".format(
                            self._nmea_rmc_gga_window_ms,
                            gga_fix_flag,
                            gga_num_sv,
                        )
                    )
                    self._nmea_clear_rmc_gga_defer()
                    return res
                out = self._nmea_pending["res"]
                self._nmea_clear_rmc_gga_defer()
                self._log.info(
                    "NMEA(窗内): 挂起 GGA 超时(>{}ms), 采用挂起结果".format(
                        self._nmea_rmc_gga_window_ms
                    )
                )
                return out

        if gga_found and res:
            if self._nmea_reject_fresh_in_window():
                ohd0 = res[5]
                self._log.info(
                    "NMEA(窗内): 本窗口内先见 RMC=V, GGA 可立即采信, fs={} nsv={} hdop={}".format(
                        gga_fix_flag, gga_num_sv, ohd0
                    )
                )
                self._nmea_rmc_reject_st = None
                self._nmea_rmc_reject_ts = 0
                return res
            self._nmea_pending = {"t": self._nmea_ms(), "res": res}
            ohd0 = res[5]
            self._log.info(
                "NMEA(窗内): GGA 已可定位, 暂挂起 {}ms 等 RMC(A) 或 RMC(V) 采用/超时, fs={} nsv={} hdop={}".format(
                    self._nmea_rmc_gga_window_ms,
                    gga_fix_flag,
                    gga_num_sv,
                    ohd0,
                )
            )
            return None

        if self._nmea_pending and self._nmea_ticks_elapsed(
            self._nmea_pending.get("t", 0), self._nmea_rmc_gga_window_ms
        ):
            out = self._nmea_pending["res"]
            self._nmea_clear_rmc_gga_defer()
            self._log.info(
                "NMEA(窗内): 本句非 GGA, 挂起超时(>{}ms) 故输出挂起 GGA 结果".format(
                    self._nmea_rmc_gga_window_ms
                )
            )
            return out

        if rmc_seen and rmc_status != "A":
            pass
        return None

    def _coords_same_burst(self, a, b):
        try:
            dlat = abs(float(a[0]) - float(b[0]))
            dlng = abs(float(a[1]) - float(b[1]))
            return dlat <= 0.003 and dlng <= 0.003
        except Exception:
            return False

    def _normalize_fix_len7(self, row):
        if not isinstance(row, (list, tuple)) or len(row) < 2:
            return None
        r = list(row[:7])
        while len(r) < 7:
            i = len(r)
            if i == 2:
                r.append(0.0)
            elif i == 3:
                r.append(0)
            elif i == 4:
                r.append(0.0)
            elif i == 5:
                r.append(0.0)
            else:
                r.append(GGA_Q_UNKNOWN)
        return r

    def _merge_hdop_pick(self, a, b):
        candidates = []
        for h in (a, b):
            try:
                v = float(h)
            except Exception:
                continue
            if 0 < v < 99:
                candidates.append(v)
        if not candidates:
            return 0.0
        return round(min(candidates), 1)

    def _merge_fix_snapshots(self, old, new):
        """
        同一上星会话内 successive NMEA 行可能先后给出 RMC(速度)/GGA(质量/精度) 等字段；
        将 self.data 按坐标簇合并，避免首个有效句抢占后后继字段永远无法进入上传缓冲区。
        坐标漂移超过阈值则视为新的一次定位，整条替换。
        """
        n = self._normalize_fix_len7(new)
        if not n:
            return old
        if old is None:
            return n
        o = self._normalize_fix_len7(old)
        if not o:
            return n
        if not self._coords_same_burst(o, n):
            return n

        lat = round(float(n[0]), 5)
        lng = round(float(n[1]), 5)
        try:
            os = float(o[2] or 0)
        except Exception:
            os = 0.0
        try:
            ns = float(n[2] or 0)
        except Exception:
            ns = 0.0
        if ns > 0:
            sp = ns
        elif os > 0:
            sp = os
        else:
            sp = 0.0
        sp = round(sp, 2)
        sat_used = int(max(int(o[3] or 0), int(n[3] or 0)))
        try:
            snr = max(float(o[4] or 0), float(n[4] or 0))
        except Exception:
            snr = 0.0
        snr = round(snr, 1)
        hdop = self._merge_hdop_pick(o[5], n[5])

        def _fq(x):
            try:
                v = int(x)
            except Exception:
                return GGA_Q_UNKNOWN
            return v

        fq_o = _fq(o[6]) if len(o) > 6 else GGA_Q_UNKNOWN
        fq_n = _fq(n[6]) if len(n) > 6 else GGA_Q_UNKNOWN
        fq_vals = []
        for x in (fq_o, fq_n):
            if x != GGA_Q_UNKNOWN and x >= GGA_Q_GPS:
                fq_vals.append(x)
        if not fq_vals:
            fq_vals = [x for x in (fq_o, fq_n) if x != GGA_Q_UNKNOWN]
        fq = max(fq_vals) if fq_vals else GGA_Q_UNKNOWN

        return [lat, lng, sp, sat_used, snr, hdop, fq]

    def start(self):
        """
        启动 GNSS 线程
        """
        self.data = None
        self._rx_buffer = ""
        self._nmea_clear_rmc_gga_defer()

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

            try:
                m = int(self._pcas04_mode)
            except Exception:
                m = 7
            if m < 1 or m > 7:
                m = 7
            try:
                self.dev.write(self.dev.nmea("PCAS04,{}".format(m)))
                self._log.info(
                    "Multi-constellation PCAS04,{} (1=GPS 2=BDS 3=GPS+BDS 4=GLN 5=GPS+GLN 6=BDS+GLN 7=GPS+BDS+GLN)".format(
                        m
                    )
                )
                utime.sleep_ms(200)
            except Exception as e:
                self._log.warn("PCAS04 constellation set failed: {}".format(e))

            self._sbas.apply_to_device(self.dev, self._log)

            # 热/温/冷启动：CASIC 手册 $PCAS10,rs（接收机重启）
            # rs: 0=Hot 1=Warm 2=Cold 3=Factory（勿用 3 除非恢复出厂）
            desired = (self._aid_state.get("desired_mode") or "UNKNOWN").upper()
            pcas10_rs = None
            if desired == "HOT":
                pcas10_rs = 0
            elif desired == "WARM":
                pcas10_rs = 1
            elif desired == "COLD":
                pcas10_rs = 2
            if pcas10_rs is not None:
                try:
                    body = "PCAS10,{}".format(pcas10_rs)
                    self.dev.write(self.dev.nmea(body))
                    self._log.info(
                        "Sent receiver restart: {} ($PCAS10,{} 0=Hot 1=Warm 2=Cold)".format(
                            desired, pcas10_rs
                        )
                    )
                    utime.sleep_ms(200)
                except Exception as e:
                    self._log.warn("Send {} failed: {}".format(body, e))

            try:
                cfg = self.dev.query_config()
                if cfg:
                    self._log.info("Device config (PCAS05): {}".format(cfg))
                else:
                    self._log.warn("Device config (PCAS05) not available")
            except Exception as e:
                self._log.warn("PCAS05 query failed: {}".format(e))

            try:
                self._inject_cached_aid()
            except Exception as e:
                self._log.warn("Inject cached aid failed: {}".format(e))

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
                                self.data = self._merge_fix_snapshots(self.data, data)
                                merged = self.data
                                try:
                                    self._save_last_fix(merged)
                                except Exception:
                                    pass
                                self._log.info("Location fix: {}".format(merged))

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

    def peek(self):
        """
        查看最新合并后的定位点副本，不清除缓冲区（可与 get() 配合在保活期补全字段）。
        """
        d = self.data
        if d is None:
            return None
        try:
            return list(d)
        except Exception:
            return d
