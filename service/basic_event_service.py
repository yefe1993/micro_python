from driver.led import Led
from driver.buzzer import Buzzer
from driver.battery import BatteryManager
from service.event_mesh import subscribe
from usr.utils.logger import log_error


class BasicEventService:
    """
    基础事件服务层

    职责：
    1. 管理底层硬件资源（LED, Buzzer, Battery）。
    2. 将 EventMesh 的业务指令转换为具体的硬件操作。
    """

    def __init__(self):
        self.leds = [Led(40), Led(41)]

        self.buzzer = Buzzer()
        try:
            self.buzzer.start_worker()
        except Exception:
            pass

        self.battery = BatteryManager()

        subscribe("ledControl", self._on_led_control)
        subscribe("Buzzer/once", self._on_buzzer_once)
        subscribe("Buzzer/multiple", self._on_buzzer_multiple)
        subscribe("getSysBatt", self._on_get_batt)
        subscribe("getChargingStatus", self._on_get_charge)

    def _on_led_control(self, topic, msg):
        """
        处理 LED 控制事件

        :param msg: [index, command]
                    index: LED 序号 (1-based)
                    command: "on" | "off" | "toggle"
        """
        try:
            idx = msg[0] - 1
            cmd = msg[1]

            if idx < 0 or idx >= len(self.leds):
                return

            led = self.leds[idx]

            if cmd == "on":
                led.on()
            elif cmd == "off":
                led.off()
            elif cmd == "toggle":
                led.toggle()
        except Exception as e:
            log_error("LED control error:", e)

    def _on_buzzer_once(self, topic, msg):
        """
        蜂鸣器鸣叫一次
        :param msg: 持续时间（秒），默认 1秒
        """
        duration = msg if msg else 1

        try:
            self.buzzer.enqueue_beep(duration)
        except Exception:
            pass

    def _on_buzzer_multiple(self, topic, msg):
        """
        蜂鸣器鸣叫多次
        :param msg: [次数, 间隔时间]
        """
        try:
            times = msg[0]
            interval = msg[1] if len(msg) > 1 else 0.5

            try:
                times = int(times)
            except Exception:
                times = 0
            if times <= 0:
                return
            for _ in range(times):
                self.buzzer.enqueue_beep(0.1)
                self.buzzer.enqueue_sleep(interval)
        except Exception as e:
            log_error("Buzzer error:", e)

    def _on_get_batt(self, topic, msg):
        """
        获取当前电池信息
        :return: [电压, 百分比, 等级]
        """
        return self.battery.get()

    def _on_get_charge(self, topic, msg):
        """
        获取充电状态
        :return: bool (True=充电中)
        """
        return self.battery.is_charging()
