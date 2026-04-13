import osTimer
from machine import Pin


class Led:
    """
    LED 驱动
    控制 LED 的开关和闪烁
    """

    def __init__(self, gpio, active_level=1):
        """
        :param gpio: GPIO 引脚号
        :param active_level: 激活电平（1=高电平亮，0=低电平亮）
        """
        self.pin = Pin(gpio, Pin.OUT, Pin.PULL_DISABLE, 0)
        self.on_level = 1 if active_level else 0
        self.off_level = 0 if active_level else 1
        self.timer = osTimer()

    def on(self):
        """
        点亮 LED
        """
        self.pin.write(self.on_level)

    def off(self):
        """
        熄灭 LED
        """
        self.pin.write(self.off_level)

    def toggle(self):
        """
        翻转 LED 状态
        """
        self.pin.write(0 if self.pin.read() else 1)
