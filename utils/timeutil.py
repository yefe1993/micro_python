
"""QuecPython / MicroPython：上报用时间戳优先 RTC（mktime_ex），否则 utime.time()。"""
import utime


def rtc_unix_ts():
    try:
        if hasattr(utime, "mktime_ex") and hasattr(utime, "localtime_ex"):
            return utime.mktime_ex(utime.localtime_ex())
    except Exception:
        pass
    try:
        return utime.time()
    except Exception:
        return 0


def rtc_unix_ts_int():
    try:
        return int(rtc_unix_ts())
    except Exception:
        return 0
