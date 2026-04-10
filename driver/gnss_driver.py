import utime
from machine import UART, Pin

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
                # 尝试读取并解码，忽略错误以免程序崩溃
                return self.uart.read(size).decode("utf-8", "ignore")
            except Exception:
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
        # GPIO38：模块休眠控制引脚（低电平有效）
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
        # 重新初始化串口
        self.uart.init(115200, 8, 0, 1, 0)

    def send_nmea(self, cmd):
        """
        发送已带 PCAS 前缀的命令字符串（不含 $ 和校验和），自动封装为标准 NMEA 指令。
        例如传入 'PCAS22,1'，实际下发 '$PCAS22,1*CS\\r\\n'。
        """
        try:
            self.write(self.nmea(cmd))
        except Exception:
            pass

    def get_boot_mode(self):
        """
        判断启动模式 (Hot/Warm/Cold)
        通过发送 $PCAS10,2*1E 查询系统配置
        返回: 'COLD', 'WARM', 'HOT', 或 'UNKNOWN'
        注意：此方法需在 wake() 后调用，且会阻塞等待响应
        """
        # 查询指令：$PCAS10,2*1E\r\n
        cmd = "$PCAS10,2*1E\r\n"
        self.write(cmd)

        # 简单等待响应 (超时 500ms)
        start_t = utime.ticks_ms()
        while utime.ticks_diff(utime.ticks_ms(), start_t) < 500:
            raw = self.read()
            if raw and "$PCAS10,2" in raw:
                # 响应格式: $PCAS10,2,mode,fix_rate,baud,meas_rate*xx
                # mode: 0=Cold, 1=Warm, 2=Hot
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
                except Exception:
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
            # 使用标准 NMEA 校验和格式，避免写死 *00 导致模块忽略
            self.write(self.nmea("PCAS05"))
        except Exception:
            return None

        start_t = utime.ticks_ms()
        while utime.ticks_diff(utime.ticks_ms(), start_t) < 500:
            raw = self.read()
            if raw and "$PCAS05" in raw:
                # 可能一次读到多行，取包含 PCAS05 的那一行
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
