import log
import math
import utime
import osTimer
import _thread
from pm import WakeUp
from misc import Power , USB
from usr.utils.logger import log_debug, log_info, log_warn, log_error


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
        # 初始化 USB 插入检测
        if USB:
            try:
                self.usb = USB()
                self.usb.setCallback(self._usb_cb)
            except Exception as e:
                self._log.error("USB init failed: {}".format(e))
                self.usb = None
        else:
            self._log.warn("USB module not supported")
            self.usb = None

        # 初始化充电状态检测引脚
        try:
            # 针对日志报错 `charging_io invalid type`
            # 某些固件版本 WakeUp 可能返回 tuple (None, ...)
            
            # 默认状态
            self.charging_io = None
            self.charging = False
            
            try:
                from pm import WakeUp
                # 尝试初始化
                obj = WakeUp(WakeUp.WAKEUP0, WakeUp.PULL_PU)
                
                # 检查返回对象是否有效
                if hasattr(obj, 'read') and hasattr(obj, 'enable'):
                    self.charging_io = obj
                    self.charging_io.enable()
                    self.charging = not bool(self.charging_io.read())
                    self._log.info("WakeUp init success")
                else:
                    self._log.warn("WakeUp init returned invalid object: {}, type: {}".format(obj, type(obj)))
                    self.charging_io = None
                    
            except ImportError:
                 self._log.warn("pm.WakeUp not found")
            except Exception as e:
                self._log.error("WakeUp init failed: {}".format(e))
                self.charging_io = None
                self.charging = False
                
        except Exception as e:
            self._log.error("Charging IO init failed: {}".format(e))
            self.charging = False

        # [电压(V), 百分比(%), 电量等级(1-4)]
        self.bat_value = [0.0, 0, 1]
        self.lock = _thread.allocate_lock()

        # 启动定时器定期更新电量信息（每 30 秒）
        self.timer = osTimer()
        self.timer.start(30000, 1, self._timer_cb)

        # 立即执行一次更新
        try:
            self.update()
        except Exception as e:
            self._log.error("Initial battery update failed: {}".format(e))

    # ------------------- 基础能力 -------------------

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

        # 寻找电压所在的区间
        low = max(v for v in keys if v <= voltage)
        high = min(v for v in keys if v >= voltage)

        if low == high:
            return table[low]

        # 线性插值计算
        percent = table[low] + (table[high] - table[low]) * \
            (voltage - low) / (high - low)
        return int(percent)

    def update(self):
        """
        更新电池状态
        计算电压、百分比和电量等级
        """
        voltage = self.get_voltage()
        percent = self.voltage_to_percent(voltage)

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

    # ------------------- 对外接口 -------------------

    def get(self):
        """
        获取当前电池信息
        :return: [电压, 百分比, 等级]
        """
        return self.bat_value

    def is_charging(self):
        """
        判断是否正在充电
        """
        # 如果硬件IO支持，可以实时读取
        # 这里假设初始化后状态不变，或者需要定期更新 charging 状态
        if hasattr(self, 'charging_io') and self.charging_io:
            try:
                # 兼容性处理：如果 charging_io 是 list（某些固件版本可能出现），则无法读取
                if hasattr(self.charging_io, 'read'):
                    self.charging = not bool(self.charging_io.read())
                else:
                    self.charging = False
            except Exception as e:
                # 避免重复打印错误日志
                if not hasattr(self, '_charging_error_logged'):
                    self._log.error("Read charging IO error: {}".format(e))
                    self._charging_error_logged = True
                
        return self.charging

    # ------------------- 内部 -------------------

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

    def _usb_cb(self, status):
        """
        USB 插入/拔出回调
        """
        # 驱动层暂不处理 USB 事件，仅留空接口
        pass
