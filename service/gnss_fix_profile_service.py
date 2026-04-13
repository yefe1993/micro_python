"""
GNSS 单次搜星超时与定位后保活：按本轮启动策略（HOT/WARM/COLD 等）下发，
与心跳周期解耦；心跳间隔由 HeartbeatApp 按模式定时决定。

订阅 GNSS/StartupMode（由 driver.gnss_uart.GNSS.start 在评估 aid 后同步发出）。
"""

from service.event_mesh import subscribe, publish_sync
from usr.utils.logger import log_info


def _bucket(mode_str):
    if mode_str == "power_saving":
        return "power_saving"
    return "normal"



_PROFILES = {
    "normal": {
        "HOT": (6, 5),
        "WARM": (35, 5),
        "HOT_CANDIDATE": (35, 5),
        "COLD": (45, 5),
        "UNKNOWN": (45, 5),
    },
    "power_saving": {
        "HOT": (6, 5),
        "WARM": (35, 5),
        "HOT_CANDIDATE": (35, 5),
        "COLD": (45, 5),
        "UNKNOWN": (45, 5),
    },
}


def _normalize_startup(msg):
    if msg is None:
        return "UNKNOWN"
    try:
        s = str(msg).strip().upper()
    except Exception:
        return "UNKNOWN"
    if s in _PROFILES["normal"]:
        return s
    return "UNKNOWN"


class GnssFixProfileService(object):
    def __init__(self):
        subscribe("GNSS/StartupMode", self._on_startup_mode)

    def _on_startup_mode(self, topic, msg):
        startup = _normalize_startup(msg)
        try:
            m = publish_sync("System/GetMode")
        except Exception:
            m = None
        if m is None:
            m = "normal"
        b = _bucket(m)
        row = _PROFILES.get(b) or _PROFILES["normal"]
        fix_s, warm_s = row.get(startup) or row["UNKNOWN"]
        try:
            publish_sync("Positioning/SetFixTimeout", int(fix_s))
        except Exception:
            pass
        try:
            publish_sync("Positioning/SetWarmHold", int(warm_s))
        except Exception:
            pass
        log_info(
            "[GnssFixProfile] startup={} mode={} -> fix={}s warm_hold={}s".format(
                startup, m, fix_s, warm_s
            )
        )
        return True
