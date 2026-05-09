import log
import math
import utime
import osTimer
import _thread
from pm import WakeUp
from misc import Power
from usr.utils.logger import log_debug, log_info, log_warn, log_error


def _noop_wake_level_cb(level):
    """出厂沉睡 disarm 时占位，避免在 ISR 路径做业务。"""
    pass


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


class BatteryManager:
    """
    电池驱动层
    提供电压、电量百分比、充电状态的监控
    定期更新电池状态
    """

    _log = _LogShim("BatteryManager")

    def __init__(self):
        # CN3 磁吸座检测脚接 WAKEUP0：吸合/有充电器时为低电平；内部上拉，read 为低表示在充。
        self.charging_io = None
        try:
            obj = WakeUp(WakeUp.WAKEUP0, WakeUp.PULL_PU)
            self.charging_io = obj
            self.charging_io.enable()
            self.charging = not bool(self.charging_io.read())
            self._log.info("WAKEUP0/CN3 charging detect init success")
        except Exception as e:
            self._log.error("WAKEUP0 charging init failed: {}".format(e))
            self.charging_io = None
            self.charging = False

        # 出厂沉睡深睡唤醒：WakeUp 边沿回调里只置位，主线程再清标志/复位
        self._ship_wake_edge = False

        self.bat_value = [0.0, 0, 1]
        
        self._display_pct = None
        self.lock = _thread.allocate_lock()

        
        self.timer = osTimer()
        self.timer.start(30000, 1, self._timer_cb)

        
        try:
            self.update()
        except Exception as e:
            self._log.error("Initial battery update failed: {}".format(e))

    

    def get_voltage(self):
        """
        获取电池电压（多次采样取平均值）
        去掉最大值和最小值，提高准确性
        """
        try:
            samples = []
            for _ in range(10):
                samples.append(Power.getVbatt())

            if len(samples) > 2:
                samples.remove(min(samples))
                samples.remove(max(samples))

            if len(samples) > 0:
                voltage = round(sum(samples) / len(samples) / 1000, 3)
            else:
                voltage = 0.0
            return voltage
        except Exception as e:
            self._log.error("Get voltage failed: {}".format(e))
            return 0.0

    def voltage_to_percent(self, voltage):
        """
        根据电压计算电量百分比
        基于预定义的放电曲线表
        """
        table = {
            4.20: 100,
            4.10: 90,
            3.95: 80,
            3.85: 70,
            3.78: 60,
            3.72: 50,
            3.67: 40,
            3.37: 30,
            3.31: 20,
            3.25: 10,
            3.00: 0,
        }

        keys = sorted(table.keys())
        if voltage >= keys[-1]:
            return 100
        if voltage <= keys[0]:
            return 0

        
        low = max(v for v in keys if v <= voltage)
        high = min(v for v in keys if v >= voltage)

        if low == high:
            return table[low]

        
        percent = table[low] + (table[high] - table[low]) * (voltage - low) / (
            high - low
        )
        return int(percent)

    def _smooth_percent(self, raw):
        """
        展示策略：单调不降（不因电压瞬时回升而增加）；仅当瞬时值低于当前展示时，
        每轮最多下降 1%（与定时器周期一致，约 30s）。
        """
        if self._display_pct is None:
            self._display_pct = raw
            if self._display_pct < 0:
                self._display_pct = 0
            elif self._display_pct > 100:
                self._display_pct = 100
            return self._display_pct
        if raw >= self._display_pct:
            return self._display_pct
        d = raw - self._display_pct
        if d < -1:
            d = -1
        out = self._display_pct + d
        if out < 0:
            out = 0
        self._display_pct = out
        return out

    def update(self):
        """
        更新电池状态
        计算电压、百分比和电量等级
        """
        voltage = self.get_voltage()
        raw_pct = self.voltage_to_percent(voltage)
        percent = self._smooth_percent(raw_pct)

        if percent >= 80:
            gear = 4
        elif percent >= 50:
            gear = 3
        elif percent >= 20:
            gear = 2
        else:
            gear = 1

        self.bat_value = [voltage, percent, gear]
        return self.bat_value

    

    def get(self):
        """
        获取当前电池信息
        :return: [电压, 百分比, 等级]
        """
        return self.bat_value

    def is_charging(self):
        """
        判断是否正在充电（CN3 → WAKEUP0，低电平为充电中）
        """
        if hasattr(self, "charging_io") and self.charging_io:
            try:
                if hasattr(self.charging_io, "read"):
                    self.charging = not bool(self.charging_io.read())
                else:
                    self.charging = False
            except Exception as e:
                if not hasattr(self, "_charging_error_logged"):
                    self._log.error("Read charging IO error: {}".format(e))
                    self._charging_error_logged = True
        return self.charging

    def arm_ship_wakeup_listener(self):
        """
        出厂沉睡等待阶段：CN3 拉低（level=0）时置 _ship_wake_edge，便于与 pm.autosleep 配合唤醒后主线程处理。
        回调内不做文件 IO / reset。
        """
        self._ship_wake_edge = False
        if not self.charging_io:
            return False

        def _cb(level):
            try:
                if int(level) == 0:
                    self._ship_wake_edge = True
            except Exception:
                pass

        try:
            self.charging_io.set_callback(_cb)
            self.charging_io.enable()
            return True
        except Exception as e:
            self._log.error("arm_ship_wakeup_listener: {}".format(e))
            return False

    def take_ship_wakeup_edge(self):
        """主线程取走一次边沿唤醒标志（读后即清）。"""
        if getattr(self, "_ship_wake_edge", False):
            self._ship_wake_edge = False
            return True
        return False

    def disarm_ship_wakeup_listener(self):
        """退出出厂沉睡等待：去掉业务回调，保留 enable 供 read() 充电检测。"""
        self._ship_wake_edge = False
        if not self.charging_io:
            return
        try:
            if hasattr(self.charging_io, "set_callback"):
                self.charging_io.set_callback(_noop_wake_level_cb)
            self.charging_io.enable()
        except Exception as e:
            self._log.warn("disarm_ship_wakeup_listener: {}".format(e))

    def pause_periodic_update_for_ship(self):
        """沉睡等待时停掉 30s 电压轮询，减少从 autosleep 被周期性拉起的次数。"""
        try:
            if getattr(self, "timer", None) is not None and hasattr(self.timer, "stop"):
                self.timer.stop()
        except Exception:
            pass

    def resume_periodic_update_after_ship(self):
        try:
            if getattr(self, "timer", None) is not None and hasattr(self.timer, "start"):
                self.timer.start(30000, 1, self._timer_cb)
        except Exception as e:
            self._log.warn("resume_periodic_update_after_ship: {}".format(e))

    

    def _timer_cb(self, args):
        """
        定时器回调，用于定期更新电池状态
        """
        if not self.lock.locked():
            self.lock.acquire()
            try:
                self.update()
            except Exception as e:
                self._log.error("Update error: {}".format(e))
            finally:
                self.lock.release()
