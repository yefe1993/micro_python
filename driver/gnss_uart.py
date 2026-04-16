import utime
from machine import UART, Pin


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
