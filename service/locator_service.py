from service.gnss import GNSS
from service.event_mesh import subscribe
from service.cycle_log_service import record_power_event
from usr.utils.logger import log_info


class LocatorService:
    """
    定位服务层
    封装 GNSS 业务（service.gnss），通过 EventMesh 提供统一的定位能力
    """

    def __init__(self):
        
        self.locator = GNSS()

        
        subscribe("gnssEnable", self.on_enable)
        subscribe("gnssGetData", self.on_get_data)
        subscribe("gnssPeekData", self.on_peek_data)

    def on_enable(self, topic, msg):
        """
        处理 GNSS 开关指令
        :param msg: bool, True=开启, False=关闭
        """
        if msg:
            log_info("Enabling GNSS...")
            self.locator.start()
            try:
                record_power_event(
                    "gnss_toggle",
                    {"on": 1, "source": "gnssEnable"},
                    module="locator_service",
                )
            except Exception:
                pass
        else:
            log_info("Disabling GNSS...")
            self.locator.stop()
            try:
                record_power_event(
                    "gnss_toggle",
                    {"on": 0, "source": "gnssEnable"},
                    module="locator_service",
                )
            except Exception:
                pass

    def on_get_data(self, topic, msg):
        """
        获取当前定位数据
        :return: 字典格式的定位数据 或 None
        """
        return self.locator.get()

    def on_peek_data(self, topic, msg):
        """获取 GNSS 层当前合并后的定位点（读走 get 前补全 RMC/GGA 等字段用）。"""
        return self.locator.peek()
