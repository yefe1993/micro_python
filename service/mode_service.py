"""
模式状态服务

提供设备当前模式的全局存取（EventMesh）：
- System/SetMode: 设置模式（str）
- System/GetMode: 获取模式（str）

普通模式 normal、省电模式 power_saving 持久化到 /usr/.device_mode.json，切换时写入；
寻宠、注册等模式仅驻内存，不写文件。启动时若文件合法则恢复 normal / power_saving。
"""

import ujson

try:
    import uos
except Exception:
    uos = None

from service.event_mesh import subscribe
from service.cycle_log_service import record_mode_switch
from service.mode_constants import (
    MODE_REGISTRATION,
    MODE_NORMAL,
    MODE_POWER_SAVING,
    MODE_FIND_CAR,
)

MODE_PERSIST_PATH = "/usr/.device_mode.json"

REGISTERED_FLAG_PATH = "/usr/.registered_flag"

# 模式白名单：统一管理所有合法模式
_ALLOWED_MODES = frozenset(
    (MODE_REGISTRATION, MODE_NORMAL, MODE_POWER_SAVING, MODE_FIND_CAR)
)

# 持久化策略表：True=写入持久化，False=仅内存态
_PERSIST_POLICY = {
    MODE_REGISTRATION: False,
    MODE_NORMAL: True,
    MODE_POWER_SAVING: True,
    MODE_FIND_CAR: False,
}


class ModeService:
    def __init__(self, default_mode="normal"):
        default_v = default_mode or MODE_NORMAL
        self._mode = default_v if default_v in _ALLOWED_MODES else MODE_NORMAL
        self._load_persisted()
        subscribe("System/SetMode", self._on_set_mode)
        subscribe("System/GetMode", self._on_get_mode)

    def _is_registered(self):
        if uos is None:
            return False
        try:
            uos.stat(REGISTERED_FLAG_PATH)
            return True
        except Exception:
            return False

    def _load_persisted(self):
        if uos is None:
            return
        try:
            uos.stat(MODE_PERSIST_PATH)
        except Exception:
            return
        try:
            with open(MODE_PERSIST_PATH, "r") as f:
                raw = f.read()
            if not raw:
                return
            obj = ujson.loads(raw)
            if not isinstance(obj, dict):
                return
            m = obj.get("mode")
            if (
                isinstance(m, str)
                and m in _ALLOWED_MODES
                and bool(_PERSIST_POLICY.get(m, False))
            ):
                self._mode = m
        except Exception:
            pass

    def _persist(self, mode_str):
        if uos is None:
            return
        if not bool(_PERSIST_POLICY.get(mode_str, False)):
            return
        try:
            try:
                uos.mkdir("/usr")
            except Exception:
                pass
            payload = ujson.dumps({"mode": mode_str})
            tmp = MODE_PERSIST_PATH + ".tmp"
            with open(tmp, "w") as f:
                f.write(payload)
            try:
                uos.remove(MODE_PERSIST_PATH)
            except Exception:
                pass
            try:
                uos.rename(tmp, MODE_PERSIST_PATH)
            except Exception:
                try:
                    with open(MODE_PERSIST_PATH, "w") as f:
                        f.write(payload)
                except Exception:
                    pass
                try:
                    uos.remove(tmp)
                except Exception:
                    pass
        except Exception:
            pass

    def _on_set_mode(self, topic, msg):
        if isinstance(msg, str) and msg:
            if msg not in _ALLOWED_MODES:
                return self._mode

            if (not self._is_registered()) and msg != MODE_REGISTRATION:
                self._mode = MODE_REGISTRATION
                return self._mode
            self._mode = msg
            if bool(_PERSIST_POLICY.get(msg, False)):
                self._persist(msg)
            
            try:
                record_mode_switch(msg, module="mode_service")
            except Exception:
                pass
        return self._mode

    def _on_get_mode(self, topic, msg):
        return self._mode
