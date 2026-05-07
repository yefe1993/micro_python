import utime
from machine import UART, Pin


class UartDevice:
    """
    UART 设备基类
    封装串口基本读写操作
    """

    def __init__(self, uart_no=UART.UART2, baud=115200):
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
        self.power = Pin(Pin.GPIO28, Pin.OUT, Pin.PULL_DISABLE, 0)
        super().__init__()

    def sleep(self):
        """
        让模块进入休眠（GPIO28 拉低）并关闭串口
        """
        self.power.write(0)
        self.uart.close()

    def wake(self):
        """
        唤醒模块（GPIO28 拉高）并初始化串口
        """
        self.power.write(1)
        self.uart.init(115200, 8, 0, 1, 0)

    def get_boot_mode(self):
        """
        兼容占位：CASIC 手册中 $PCAS10,rs 为「接收机重启」（0 热 / 1 温 / 2 冷 / 3 出厂），
        并非查询当前启动模式。旧实现发送 $PCAS10,2 会触发冷启动，已移除。
        若需查询内部状态请以对应型号《编程指南》中的查询指令为准。
        返回: 恒为 'UNKNOWN'（当前工程未调用此方法）。
        """
        return "UNKNOWN"

    def query_config(self):
        """
        查询模块产品信息（CASIC 协议 V4.2：$PCAS06,info；info=0 查固件版本）。
        应答为 $GPTXT 语句（如 SW=/MA=/IC=），非 $PCAS06 回显。
        返回匹配到的 $GPTXT 行或 None。需在 wake() 后调用，会短暂阻塞。
        说明：$PCAS05 仅用于设置 NMEA 协议类型（须带 ver 参数），不能作为无参查询。
        """
        try:
            self.write(self.nmea("PCAS06,0"))
        except Exception:
            return None

        start_t = utime.ticks_ms()
        while utime.ticks_diff(utime.ticks_ms(), start_t) < 500:
            raw = self.read()
            if raw and "GPTXT" in raw:
                try:
                    for line in raw.split("\n"):
                        line = line.strip()
                        if line.startswith("$") and "GPTXT" in line:
                            return line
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
