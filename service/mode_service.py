"""
模式状态服务

提供设备当前模式的全局存取（EventMesh）：
- System/SetMode: 设置模式（str）
- System/GetMode: 获取模式（str）

普通模式 normal、省电模式 power_saving 持久化到 /usr/.device_mode.json，切换时写入；
寻宠、注册等模式仅驻内存，不写文件。启动时若文件合法则恢复 normal / power_saving。
find_car 进入后默认 5 分钟自动退回 normal，可通过 System/ExtendFindCar 延长。
"""

import ujson
import utime

try:
    import uos
except Exception:
    uos = None

from service.event_mesh import subscribe, publish_sync
from service.cycle_log_service import record_mode_switch
from service.mode_constants import (
    MODE_REGISTRATION,
    MODE_NORMAL,
    MODE_POWER_SAVING,
    MODE_FIND_CAR,
)

MODE_PERSIST_PATH = "/usr/.device_mode.json"
FIND_CAR_TIMEOUT_S = 300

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
        self._find_car_deadline_ts = 0
        self._find_car_prev_mode = None
        self._load_persisted()
        subscribe("System/SetMode", self._on_set_mode)
        subscribe("System/GetMode", self._on_get_mode)
        subscribe("System/ExtendFindCar", self._on_extend_find_car)
        subscribe("System/ExitFindCar", self._on_exit_find_car)

    def _resolve_find_car_restore_mode(self):
        m = self._find_car_prev_mode
        if isinstance(m, str) and (m in _ALLOWED_MODES) and (m != MODE_FIND_CAR):
            return m
        return MODE_NORMAL

    def _set_mode_internal(self, mode_str):
        if mode_str == MODE_FIND_CAR:
            if self._mode != MODE_FIND_CAR:
                self._find_car_prev_mode = self._mode
        elif self._mode == MODE_FIND_CAR:
            self._find_car_prev_mode = None
        self._mode = mode_str
        if mode_str == MODE_FIND_CAR:
            self._find_car_deadline_ts = int(utime.time()) + FIND_CAR_TIMEOUT_S
        else:
            self._find_car_deadline_ts = 0
        if bool(_PERSIST_POLICY.get(mode_str, False)):
            self._persist(mode_str)
        try:
            record_mode_switch(mode_str, module="mode_service")
        except Exception:
            pass

    def _notify_find_car_auto_off(self, restore_mode, reason="timeout"):
        try:
            publish_sync(
                "Mode/FindCarAutoOff",
                {
                    "restored_mode": restore_mode,
                    "reason": reason,
                    "ts": int(utime.time()),
                },
            )
        except Exception:
            pass

    def _apply_find_car_timeout_if_needed(self):
        if self._mode != MODE_FIND_CAR:
            return
        deadline = int(self._find_car_deadline_ts or 0)
        if deadline <= 0:
            restore_mode = self._resolve_find_car_restore_mode()
            self._set_mode_internal(restore_mode)
            self._notify_find_car_auto_off(restore_mode, reason="deadline_invalid")
            return
        now_ts = int(utime.time())
        if now_ts >= deadline:
            restore_mode = self._resolve_find_car_restore_mode()
            self._set_mode_internal(restore_mode)
            self._notify_find_car_auto_off(restore_mode, reason="timeout")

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
                self._find_car_deadline_ts = 0
                self._find_car_prev_mode = None
                return self._mode
            self._set_mode_internal(msg)
        return self._mode

    def _on_get_mode(self, topic, msg):
        self._apply_find_car_timeout_if_needed()
        return self._mode

    def _on_extend_find_car(self, topic, msg):
        self._apply_find_car_timeout_if_needed()
        if self._mode != MODE_FIND_CAR:
            return {"ok": 0, "reason": "not_in_find_car"}

        extend_s = FIND_CAR_TIMEOUT_S
        if isinstance(msg, dict):
            try:
                extend_s = int(msg.get("extend_s", FIND_CAR_TIMEOUT_S))
            except Exception:
                extend_s = FIND_CAR_TIMEOUT_S
        if extend_s <= 0:
            extend_s = FIND_CAR_TIMEOUT_S

        now_ts = int(utime.time())
        base = self._find_car_deadline_ts if self._find_car_deadline_ts > now_ts else now_ts
        self._find_car_deadline_ts = base + extend_s
        return {
            "ok": 1,
            "mode": self._mode,
            "extended_s": extend_s,
            "expires_in_s": self._find_car_deadline_ts - now_ts,
        }

    def _on_exit_find_car(self, topic, msg):
        self._apply_find_car_timeout_if_needed()
        if self._mode != MODE_FIND_CAR:
            return {"ok": 0, "reason": "not_in_find_car", "mode": self._mode}
        restore_mode = self._resolve_find_car_restore_mode()
        self._set_mode_internal(restore_mode)
        return {"ok": 1, "mode": self._mode, "restored_mode": restore_mode}
