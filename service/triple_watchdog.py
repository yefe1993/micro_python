"""
三层防护（看门狗）

L1 — 自研主循环监视：独立线程检测主循环是否长时间未 tick（防 Python 卡死、阻塞、死循环导致的“假存活”）。
L2 — 业务逻辑监视：MQTT 长时间无收发活动则强制断连重连；GNSS 搜星状态异常超时则复位定位状态机。
L3 — 模组 machine.WDT：QuecPython 软件看门狗，主循环定期 feed，防底层异常挂死。

说明：主线程若纯空转占满 CPU，可能饿死监视线程，此时仍依赖 L3 硬件/软件 WDT。
"""

import utime
import machine
import _thread

from usr.utils.logger import log_info, log_warn, log_error



MAIN_LOOP_STUCK_S = 180
_MAIN_MONITOR_INTERVAL_MS = 10000


MQTT_IDLE_DEFAULT_MULT = 2


GNSS_STUCK_GRACE_S = 90


HW_WDT_PERIOD_S = 120
_HW_WDT_OVERRIDE_PATH = "/usr/.wdt_period_s"


def _safe_reset():
    # 优先软复位；若平台不支持 reset 或调用异常，则兜底为模组级重启。
    reset_fn = getattr(machine, "reset", None)
    if callable(reset_fn):
        for i in range(2):
            try:
                reset_fn()
                return
            except Exception as e:
                log_warn("[Watchdog] machine.reset failed (try {}): {}".format(i + 1, e))
    else:
        log_warn("[Watchdog] machine.reset unavailable on this platform")
    try:
        from misc import Power

        log_error("[Watchdog] fallback to Power.powerRestart()")
        Power.powerRestart()
    except Exception as e:
        log_error("[Watchdog] Power.powerRestart failed: {}".format(e))


class TripleWatchdog:
    def __init__(
        self,
        main_stuck_s=MAIN_LOOP_STUCK_S,
        hw_wdt_period_s=HW_WDT_PERIOD_S,
        gnss_grace_s=GNSS_STUCK_GRACE_S,
    ):
        self._main_stuck_s = main_stuck_s
        self._hw_period_s = hw_wdt_period_s
        self._gnss_grace_s = gnss_grace_s

        self._main_tick_ts = 0
        self._hw_wdt = None
        self._monitor_started = False
        self._enabled = True
        self._busy_until_ts = 0
        self._busy_reason = None

    
    def start_hw_wdt(self):
        """创建并启用 machine.WDT；失败则仅打日志，不阻断启动。"""
        try:
            from machine import WDT

            
            try:
                import uos

                try:
                    uos.stat(_HW_WDT_OVERRIDE_PATH)
                    with open(_HW_WDT_OVERRIDE_PATH, "r") as f:
                        s = f.read().strip()
                    if s:
                        v = int(s)
                        
                        if v >= 60:
                            self._hw_period_s = v
                except Exception:
                    pass
            except Exception:
                pass

            self._hw_wdt = WDT(self._hw_period_s)
            log_info(
                "[Watchdog L3] machine.WDT enabled, period={}s".format(
                    self._hw_period_s
                )
            )
        except Exception as e:
            self._hw_wdt = None
            log_warn("[Watchdog L3] machine.WDT unavailable: {}".format(e))

    def feed_hw(self):
        if self._hw_wdt is None:
            return
        try:
            self._hw_wdt.feed()
        except Exception as e:
            log_warn("[Watchdog L3] feed failed: {}".format(e))

    def stop_hw_wdt(self):
        if self._hw_wdt is None:
            return
        try:
            self._hw_wdt.stop()
        except Exception:
            pass
        self._hw_wdt = None

    
    def tick_main(self):
        """主循环每圈调用一次，表示 Python 主线程仍在推进。"""
        self._main_tick_ts = utime.time()

    def mark_busy(self, grace_s, reason=None):
        """
        标记主循环进入可预期长耗时阶段（如网络重连），在 grace_s 内放宽 L1 触发。
        该窗口到期后自动恢复正常检测，避免无限豁免。
        """
        try:
            gs = int(grace_s)
        except Exception:
            gs = 0
        if gs <= 0:
            return
        now = utime.time()
        until_ts = now + gs
        if until_ts > self._busy_until_ts:
            self._busy_until_ts = until_ts
            self._busy_reason = reason if reason else "busy"

    def clear_busy(self):
        self._busy_until_ts = 0
        self._busy_reason = None

    def start_main_monitor(self):
        """启动独立线程，周期性检查主循环是否卡死。"""
        if self._monitor_started:
            return
        self.tick_main()
        try:
            _thread.start_new_thread(self._main_monitor_thread, ())
            self._monitor_started = True
            log_info(
                "[Watchdog L1] main-loop monitor started, stuck_threshold={}s".format(
                    self._main_stuck_s
                )
            )
        except Exception as e:
            log_warn("[Watchdog L1] monitor thread start failed: {}".format(e))

    def _main_monitor_thread(self):
        utime.sleep_ms(2000)
        while self._enabled:
            try:
                utime.sleep_ms(_MAIN_MONITOR_INTERVAL_MS)
                if not self._enabled:
                    break
                now = utime.time()
                last = self._main_tick_ts
                if last <= 0:
                    continue
                if self._busy_until_ts > now:
                    continue
                if now - last > self._main_stuck_s:
                    log_error(
                        "[Watchdog L1] main loop silent for {}s (threshold {}s), reset".format(
                            now - last, self._main_stuck_s
                        )
                    )
                    
                    try:
                        from service.cycle_log_service import record_watchdog_trigger

                        record_watchdog_trigger(
                            reason="L1_main_stuck", module="triple_watchdog"
                        )
                    except Exception:
                        pass
                    _safe_reset()
            except Exception as e:
                log_warn("[Watchdog L1] monitor error: {}".format(e))

    
    def check_logic_mqtt(self, mqtt_client, max_idle_s=None):
        """
        MQTT 假死：仍显示 connected 但长期无任何收发活动，强制断开以便主循环 try_reconnect。
        """
        if mqtt_client is None:
            return
        try:
            fn = getattr(mqtt_client, "check_logic_watchdog", None)
            if fn is not None:
                fn(max_idle_s)
        except Exception as e:
            log_warn("[Watchdog L2] MQTT check failed: {}".format(e))

    def check_logic_gnss(self, positioning_app):
        """GNSS 卡在搜星状态过久则复位状态机（不阻塞）。"""
        if positioning_app is None:
            return
        try:
            fn = getattr(positioning_app, "recover_if_gnss_stuck", None)
            if fn is not None:
                fn(self._gnss_grace_s)
        except Exception as e:
            log_warn("[Watchdog L2] GNSS check failed: {}".format(e))

    def feed_all(self, mqtt_client=None, positioning_app=None, mqtt_max_idle_s=None):
        """主循环一圈：喂 L3 + L2 检查。"""
        self.feed_hw()
        self.check_logic_mqtt(mqtt_client, mqtt_max_idle_s)
        self.check_logic_gnss(positioning_app)


def default_mqtt_idle_seconds(mqtt_client):
    """根据 MQTT keepalive 推导默认空闲阈值（秒）。"""
    if mqtt_client is None:
        return 300
    try:
        ka = int(getattr(mqtt_client, "keepalive", 300))
    except Exception:
        ka = 300
    return max(MQTT_IDLE_DEFAULT_MULT * ka + 60, 120)
