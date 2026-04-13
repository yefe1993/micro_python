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

MODE_PERSIST_PATH = "/usr/.device_mode.json"

REGISTERED_FLAG_PATH = "/usr/.registered_flag"

_PERSISTABLE = frozenset(("normal", "power_saving"))


class ModeService:
    def __init__(self, default_mode="normal"):
        self._mode = default_mode or "normal"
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
            if isinstance(m, str) and m in _PERSISTABLE:
                self._mode = m
        except Exception:
            pass

    def _persist(self, mode_str):
        if uos is None:
            return
        if mode_str not in _PERSISTABLE:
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
            
            if (not self._is_registered()) and msg != "Registration Model":
                self._mode = "Registration Model"
                return self._mode
            self._mode = msg
            if msg in _PERSISTABLE:
                self._persist(msg)
            
            try:
                record_mode_switch(msg)
            except Exception:
                pass
        return self._mode

    def _on_get_mode(self, topic, msg):
        return self._mode
