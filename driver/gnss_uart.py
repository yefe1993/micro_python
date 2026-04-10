"""
GNSS 兼容入口（向后兼容）：
- 底层驱动在 `driver.gnss_driver`
- 核心服务在 `service.gnss_service`
- 事件适配在 `app.gnss_event_adapter`
"""

from driver.gnss_driver import _LogShim, UartDevice, ATGM336H
from app.gnss_event_adapter import GNSS

__all__ = ["_LogShim", "UartDevice", "ATGM336H", "GNSS"]
