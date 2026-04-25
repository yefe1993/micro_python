import uos
import ujson

from usr.utils.logger import log_warn, log_info
from usr.utils.timeutil import rtc_unix_ts_int

_STATE_PATH = "/usr/.boot_guard_state.json"
_WINDOW_S = 10 * 60
_TRIGGER_COUNT = 4
_PROTECT_S = 15 * 60

_protect_until = 0


def _load_state():
    try:
        with open(_STATE_PATH, "r") as f:
            raw = f.read()
        obj = ujson.loads(raw) if raw else {}
        return obj if isinstance(obj, dict) else {}
    except Exception:
        return {}


def _save_state(obj):
    if not isinstance(obj, dict):
        return
    try:
        try:
            uos.mkdir("/usr")
        except Exception:
            pass
        with open(_STATE_PATH, "w") as f:
            f.write(ujson.dumps(obj))
    except Exception:
        pass


def boot_guard_on_boot(now_ts=None):
    """
    开机风暴检测：
    - 短时间多次重启自动进入保护模式，避免反复重启风暴导致“看起来变砖”。
    """
    global _protect_until
    if now_ts is None:
        now_ts = rtc_unix_ts_int()
    st = _load_state()
    boots = st.get("boots")
    if not isinstance(boots, list):
        boots = []
    clean = []
    for x in boots:
        try:
            t = int(x)
            if now_ts - t <= _WINDOW_S:
                clean.append(t)
        except Exception:
            pass
    clean.append(int(now_ts))
    while len(clean) > 16:
        clean.pop(0)

    protect_until = 0
    try:
        protect_until = int(st.get("protect_until", 0) or 0)
    except Exception:
        protect_until = 0

    if len(clean) >= _TRIGGER_COUNT:
        pu = int(now_ts) + _PROTECT_S
        if pu > protect_until:
            protect_until = pu
            log_warn(
                "[BootGuard] reboot storm detected: {} boots/{}s, protect {}s".format(
                    len(clean), _WINDOW_S, _PROTECT_S
                )
            )
    _protect_until = protect_until
    _save_state({"boots": clean, "protect_until": int(protect_until)})
    if in_protection_mode(now_ts):
        log_info(
            "[BootGuard] protection mode active, remain={}s".format(
                int(_protect_until) - int(now_ts)
            )
        )
    return in_protection_mode(now_ts)


def in_protection_mode(now_ts=None):
    if now_ts is None:
        now_ts = rtc_unix_ts_int()
    try:
        return int(now_ts) < int(_protect_until)
    except Exception:
        return False

