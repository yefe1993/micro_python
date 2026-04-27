"""
周期日志（事件）收集、掉电持久化、服务器命令触发上报并清除。

目标：
1. 持久化不丢失：掉电/重启后仍可补发
2. 收到服务器命令后上报：上报成功（publish_raw 返回 True）后清除队列

实现要点：
- 队列与状态使用 CBOR 二进制文件：/usr/.cycle_log_queue.cbor、/usr/.cycle_log_state.cbor
- 首次启动若仅有旧版 .json 文件则自动迁移并删除旧文件
- 写入采用 tmp + bak + rename + 兜底覆盖，尽量避免掉电半截文件
- 上报 `data.vehicle_events` 仅含车辆业务状态机切换（`kind=vehicle_state`）；功耗等不再写入周期队列
"""

import uos
import ujson
import utime
import gc

try:
    import _thread as _thread_mod
except Exception:
    _thread_mod = None

try:
    import machine as _machine
except Exception:
    _machine = None

from usr.service.device_info import get_device_id
from usr.utils.logger import log_info, log_warn, log_error
from usr.utils.timeutil import rtc_unix_ts_int
from usr.utils.cbor_min import dumps as cbor_dumps, loads as cbor_loads


QUEUE_PATH = "/usr/.cycle_log_queue.cbor"
STATE_PATH = "/usr/.cycle_log_state.cbor"
JOURNAL_PATH = "/usr/.cycle_log_journal.jsonl"
QUEUE_PATH_LEGACY = "/usr/.cycle_log_queue.json"
STATE_PATH_LEGACY = "/usr/.cycle_log_state.json"



MAX_EVENTS = 1500
DEFAULT_MODULE = "unknown"
JOURNAL_COMPACT_KEYS = {"etype": "e", "ts": "t", "module": "m", "data": "d"}
JOURNAL_ETYPE_TO_CODE = {
    "device_reboot": 1,
    "mqtt_connect_attempt": 2,
    "mode_switch": 3,
    "gnss_attempt": 4,
    "charging_session": 5,
    "vehicle_event": 6,
    "watchdog_trigger": 7,
    "power_event": 8,
}
JOURNAL_CODE_TO_ETYPE = {}
for _k, _v in JOURNAL_ETYPE_TO_CODE.items():
    JOURNAL_CODE_TO_ETYPE[_v] = _k

JOURNAL_MODULE_TO_CODE = {
    "cycle_log_service": 1,
    "mqtt_client": 2,
    "mode_service": 3,
    "positioning_app": 4,
    "battery_app": 5,
    "vehicle_state_machine_service": 6,
    "imu_motion_service": 7,
    "triple_watchdog": 8,
    "ota_app": 9,
    "locator_service": 10,
}
JOURNAL_CODE_TO_MODULE = {}
for _k, _v in JOURNAL_MODULE_TO_CODE.items():
    JOURNAL_CODE_TO_MODULE[_v] = _k

JOURNAL_DATA_KEY_TO_CODE = {
    "total_reboots": "tr",
    "event": "ev",
    "ok": "ok",
    "bytes": "by",
    "reason": "rs",
    "detail": "dt",
    "mode": "mo",
    "success": "sc",
    "open_ts": "os",
    "end_ts": "es",
    "ttff_s": "tf",
    "method": "md",
    "start_ts": "ss",
    "new_state": "ns",
    "old_state": "od",
    "kind": "kd",
    "lin_mag_mps2": "lm",
    "category": "cg",
    "action": "ac",
    "etype": "et",
    "stage": "sg",
    "errno": "er",
}
JOURNAL_DATA_CODE_TO_KEY = {}
for _k, _v in JOURNAL_DATA_KEY_TO_CODE.items():
    JOURNAL_DATA_CODE_TO_KEY[_v] = _k

JOURNAL_DATA_VALUE_TO_CODE = {
    "ev": {"connect": 1, "tx": 2},
    "mo": {"normal": 1, "power_saving": 2, "find_car": 3, "Registration Model": 4},
    "md": {"periodic": 1, "loc_once": 2, "find_car": 3, "unknown": 4},
    "kd": {"vehicle_state": 1, "minor_disturbance": 2, "harsh_dynamics": 3, "impact_collision": 4},
    "ns": {"unknown": 1, "stopped": 2, "driving": 3},
    "od": {"unknown": 1, "stopped": 2, "driving": 3},
}
JOURNAL_DATA_CODE_TO_VALUE = {}
for _k, _m in JOURNAL_DATA_VALUE_TO_CODE.items():
    _rev = {}
    for _vk, _vv in _m.items():
        _rev[_vv] = _vk
    JOURNAL_DATA_CODE_TO_VALUE[_k] = _rev


if _thread_mod is not None:
    _queue_lock = _thread_mod.allocate_lock()
else:
    _queue_lock = None


def _safe_mkdir_usr():
    try:
        uos.mkdir("/usr")
    except Exception:
        pass


def _atomic_save_cbor(path, obj):
    """
    原子写入 CBOR 二进制（尽量避免掉电导致文件半截）：
    - 写 tmp
    - 尝试将旧文件 rename 成 path+".bak"
    - rename tmp -> path
    - 成功后删除 bak；失败则回滚或兜底覆盖写
    """
    try:
        _safe_mkdir_usr()
        try:
            payload = cbor_dumps(obj)
        except MemoryError:
            gc.collect()
            payload = cbor_dumps(obj)
        tmp = path + ".tmp"
        bak = path + ".bak"
        with open(tmp, "wb") as f:
            f.write(payload)

        try:
            uos.remove(bak)
        except Exception:
            pass
        try:
            uos.rename(path, bak)
        except Exception:
            pass
        try:
            uos.rename(tmp, path)
            try:
                uos.remove(bak)
            except Exception:
                pass
        except Exception:
            try:
                uos.rename(bak, path)
            except Exception:
                pass
            try:
                with open(path, "wb") as f:
                    f.write(payload)
            except Exception:
                pass
            try:
                uos.remove(tmp)
            except Exception:
                pass
            try:
                uos.remove(bak)
            except Exception:
                pass
    except Exception as e:
        log_warn("[CycleLog] atomic save failed:", e)


def _atomic_clear_queue():
    _atomic_save_cbor(QUEUE_PATH, [])
    _clear_journal_file()


def _clear_journal_file():
    """
    清理 journal 文件：
    1) 优先直接截断为 0 字节并校验
    2) 失败时再尝试删除重建
    """
    try:
        _safe_mkdir_usr()
        with open(JOURNAL_PATH, "wb") as f:
            f.write(b"")
        try:
            st = uos.stat(JOURNAL_PATH)
            if isinstance(st, tuple) and len(st) > 6 and int(st[6]) == 0:
                return True
        except Exception:
            return True
    except Exception:
        pass
    try:
        try:
            uos.remove(JOURNAL_PATH)
        except Exception:
            pass
        with open(JOURNAL_PATH, "wb") as f:
            f.write(b"")
        return True
    except Exception:
        pass
    log_warn("[CycleLog] clear journal failed")
    return False


def _rewrite_journal_events(events):
    """
    用给定事件列表重写 journal（通常用于上报成功后清空）。
    采用 tmp + rename，尽量避免旧内容残留。
    """
    tmp = JOURNAL_PATH + ".tmp"
    try:
        _safe_mkdir_usr()
        with open(tmp, "w") as f:
            if isinstance(events, list) and events:
                for ev in events:
                    try:
                        row = _encode_journal_event(ev)
                        f.write(ujson.dumps(row))
                        f.write("\n")
                    except Exception:
                        pass
        try:
            uos.remove(JOURNAL_PATH)
        except Exception:
            pass
        uos.rename(tmp, JOURNAL_PATH)
        return True
    except Exception as e:
        log_warn("[CycleLog] rewrite journal failed:", e)
        try:
            uos.remove(tmp)
        except Exception:
            pass
        return False


def _append_journal_event(event):
    try:
        _safe_mkdir_usr()
        ev = _encode_journal_event(event)
        with open(JOURNAL_PATH, "a") as f:
            f.write(ujson.dumps(ev))
            f.write("\n")
        return True
    except Exception:
        return False


def _encode_journal_event(event):
    """
    journal 轻量瘦身：仅压缩顶层键名，保持代码简单。
    """
    if not isinstance(event, dict):
        return event
    out = {}
    for k, v in event.items():
        nk = JOURNAL_COMPACT_KEYS.get(k, k)
        nv = v
        if k == "etype" and isinstance(v, str):
            nv = JOURNAL_ETYPE_TO_CODE.get(v, v)
        elif k == "module" and isinstance(v, str):
            nv = JOURNAL_MODULE_TO_CODE.get(v, v)
        elif k == "data":
            nv = _encode_journal_data(v)
        out[nk] = nv
    return out


def _encode_journal_data(obj):
    if isinstance(obj, dict):
        out = {}
        for k, v in obj.items():
            nk = JOURNAL_DATA_KEY_TO_CODE.get(k, k)
            nv = _encode_journal_data(v)
            if isinstance(nv, str):
                m = JOURNAL_DATA_VALUE_TO_CODE.get(nk)
                if isinstance(m, dict):
                    nv = m.get(nv, nv)
            out[nk] = nv
        return out
    if isinstance(obj, list):
        out = []
        for item in obj:
            out.append(_encode_journal_data(item))
        return out
    return obj


def _decode_journal_data(obj):
    if isinstance(obj, dict):
        out = {}
        for k, v in obj.items():
            nk = JOURNAL_DATA_CODE_TO_KEY.get(k, k)
            nv = _decode_journal_data(v)
            if isinstance(v, int):
                m = JOURNAL_DATA_CODE_TO_VALUE.get(k)
                if isinstance(m, dict):
                    nv = m.get(v, v)
            out[nk] = nv
        return out
    if isinstance(obj, list):
        out = []
        for item in obj:
            out.append(_decode_journal_data(item))
        return out
    return obj


def _decode_journal_event(event):
    """
    读取 journal：优先解析当前压缩格式，无法识别则按原格式透传。
    """
    if not isinstance(event, dict):
        return None
    if "e" in event and "t" in event and "d" in event:
        etype = event.get("e")
        if isinstance(etype, int):
            etype = JOURNAL_CODE_TO_ETYPE.get(etype, etype)
        module = event.get("m")
        if isinstance(module, int):
            module = JOURNAL_CODE_TO_MODULE.get(module, module)
        out = {
            "etype": etype,
            "ts": event.get("t"),
            "data": _decode_journal_data(event.get("d")),
        }
        if "m" in event:
            out["module"] = module
        for k, v in event.items():
            if k in ("e", "t", "d", "m"):
                continue
            out[k] = v
        return out
    if "etype" in event and "ts" in event and "data" in event:
        return event
    return None


def _load_journal_events():
    out = []
    try:
        # 流式读取，避免大文件或碎片化内存下 read() 触发内存异常而返回空队列。
        with open(JOURNAL_PATH, "r") as f:
            while True:
                line = f.readline()
                if not line:
                    break
                if isinstance(line, str):
                    line = line.strip()
                if not line:
                    continue
                try:
                    ev = ujson.loads(line)
                    ev = _decode_journal_event(ev)
                    if isinstance(ev, dict):
                        out.append(ev)
                except Exception:
                    pass
    except Exception:
        return out
    return out


def _compact_journal_if_needed(base_items):
    """
    增量持久化：journal 达到一定规模后再合并到 CBOR 主文件，降低每次写入开销与内存峰值。
    """
    try:
        st = uos.stat(JOURNAL_PATH)
        sz = int(st[6]) if isinstance(st, tuple) and len(st) > 6 else 0
    except Exception:
        sz = 0
    if sz <= 16 * 1024:
        return
    items = base_items if isinstance(base_items, list) else []
    j = _load_journal_events()
    if j:
        items.extend(j)
    if len(items) > MAX_EVENTS:
        items = items[-MAX_EVENTS:]
    _atomic_save_cbor(QUEUE_PATH, items)
    _rewrite_journal_events([])


def _load_queue():
    def _read_list_cbor(path):
        with open(path, "rb") as f:
            raw = f.read()
        if not raw:
            return []
        data = cbor_loads(raw)
        return data if isinstance(data, list) else []

    items = []
    try:
        uos.stat(QUEUE_PATH)
        items = _read_list_cbor(QUEUE_PATH)
    except Exception:
        try:
            bak = QUEUE_PATH + ".bak"
            uos.stat(bak)
            uos.rename(bak, QUEUE_PATH)
            items = _read_list_cbor(QUEUE_PATH)
        except Exception:
            try:
                with open(QUEUE_PATH_LEGACY, "r") as f:
                    raw = f.read()
                if raw:
                    data = ujson.loads(raw)
                    if isinstance(data, list):
                        items = data
                        _atomic_save_cbor(QUEUE_PATH, data)
                        try:
                            uos.remove(QUEUE_PATH_LEGACY)
                        except Exception:
                            pass
            except Exception:
                items = []

    # 无论主队列读取是否成功，都合并 journal 增量事件，避免“journal 有数据但 pending=0”。
    j = _load_journal_events()
    if j:
        items.extend(j)
        if len(items) > MAX_EVENTS:
            items = items[-MAX_EVENTS:]
        _compact_journal_if_needed(items)
    return items


def _load_state():
    default_state = {
        "pending_charge_start_ts": None,
        "pending_charge_end_ts": None,
        "pending_charge_module": None,
        "pending_gnss_open_ts": None,
        "pending_gnss_method": None,
        "pending_gnss_module": None,
        "reboot_total": 0,
        "watchdog_trigger_total": 0,
        "last_reset_cause": None,
    }

    def _merge(obj):
        if not isinstance(obj, dict):
            return dict(default_state)
        out = obj
        for k, v in default_state.items():
            if k not in out:
                out[k] = v
        return out

    try:
        uos.stat(STATE_PATH)
        with open(STATE_PATH, "rb") as f:
            raw = f.read()
        if not raw:
            return dict(default_state)
        obj = cbor_loads(raw)
        return _merge(obj)
    except Exception:
        pass
    try:
        bak = STATE_PATH + ".bak"
        uos.stat(bak)
        uos.rename(bak, STATE_PATH)
        with open(STATE_PATH, "rb") as f:
            raw = f.read()
        if not raw:
            return dict(default_state)
        obj = cbor_loads(raw)
        return _merge(obj)
    except Exception:
        pass
    try:
        with open(STATE_PATH_LEGACY, "r") as f:
            raw = f.read()
        if not raw:
            return dict(default_state)
        obj = ujson.loads(raw)
        obj = _merge(obj)
        _atomic_save_cbor(STATE_PATH, obj)
        try:
            uos.remove(STATE_PATH_LEGACY)
        except Exception:
            pass
        return obj
    except Exception:
        return dict(default_state)


def _enqueue_event(event):
    """
    event 需要包含：
    - etype: str
    - ts: int
    - data: object (dict)
    """
    lock = _queue_lock
    if lock is not None:
        lock.acquire()
    try:
        gc.collect()
        if _append_journal_event(event):
            return
        # journal 失败时回退旧路径，保证数据尽力保存
        items = _load_queue()
        items.append(event)
        if len(items) > MAX_EVENTS:
            items = items[-MAX_EVENTS:]
        try:
            _atomic_save_cbor(QUEUE_PATH, items)
        except MemoryError:
            gc.collect()
            if len(items) > 32:
                items = items[-32:]
            _atomic_save_cbor(QUEUE_PATH, items)
    except Exception as e:
        log_error("[CycleLog] enqueue failed:", e)
    finally:
        if lock is not None:
            try:
                lock.release()
            except Exception:
                pass


def _normalize_module(module):
    if not isinstance(module, str):
        return DEFAULT_MODULE
    m = module.strip()
    return m if m else DEFAULT_MODULE


def record_mode_switch(mode_str, ts=None, module=None):
    if not isinstance(mode_str, str) or not mode_str:
        return
    if ts is None:
        ts = rtc_unix_ts_int()
    _enqueue_event(
        {
            "etype": "mode_switch",
            "ts": int(ts),
            "module": _normalize_module(module),
            "data": {"mode": mode_str},
        }
    )


def record_mqtt_connect_attempt(ok, ts=None, detail=None, module=None):
    if ts is None:
        ts = rtc_unix_ts_int()
    try:
        ok_i = 1 if ok else 0
    except Exception:
        ok_i = 0
    data = {"ok": ok_i, "event": "connect"}
    if isinstance(detail, dict) and detail:
        data["detail"] = detail
    _enqueue_event(
        {
            "etype": "mqtt_connect_attempt",
            "ts": int(ts),
            "module": _normalize_module(module),
            "data": data,
        }
    )


def record_gnss_attempt(open_ts, method, ttff_s, success, end_ts=None, module=None):
    if open_ts is None:
        open_ts = rtc_unix_ts_int()
    if end_ts is None:
        end_ts = rtc_unix_ts_int()
    if not isinstance(method, str) or not method:
        method = "unknown"
    try:
        success_i = 1 if success else 0
    except Exception:
        success_i = 0
    try:
        ttff_f = float(ttff_s)
    except Exception:
        ttff_f = None
    data = {
        "method": method,
        "success": success_i,
        "open_ts": int(open_ts),
        "end_ts": int(end_ts),
        "ttff_s": ttff_f,
    }
    _enqueue_event(
        {
            "etype": "gnss_attempt",
            "ts": int(open_ts),
            "module": _normalize_module(module),
            "data": data,
        }
    )

    
    try:
        st = _load_state()
        if (
            st.get("pending_gnss_open_ts") is not None
            and st.get("pending_gnss_method") == method
            and int(st.get("pending_gnss_open_ts")) == int(open_ts)
        ):
            st["pending_gnss_open_ts"] = None
            st["pending_gnss_method"] = None
            _atomic_save_cbor(STATE_PATH, st)
    except Exception:
        pass


def gnss_attempt_open(method, open_ts=None, module=None):
    """
    GNSS 尝试开启：先把 pending 写入状态文件，确保断电不丢“开启次数/时间戳”。
    """
    if not isinstance(method, str) or not method:
        method = "unknown"
    if open_ts is None:
        open_ts = rtc_unix_ts_int()
    try:
        st = _load_state()
        st["pending_gnss_method"] = method
        st["pending_gnss_open_ts"] = int(open_ts)
        st["pending_gnss_module"] = _normalize_module(module)
        _atomic_save_cbor(STATE_PATH, st)
    except Exception:
        pass


def record_charging_start(ts=None, module=None):
    if ts is None:
        ts = rtc_unix_ts_int()
    st = _load_state()
    st["pending_charge_start_ts"] = int(ts)
    st["pending_charge_end_ts"] = None
    st["pending_charge_module"] = _normalize_module(module)
    _atomic_save_cbor(STATE_PATH, st)


def record_charging_end(ts=None, module=None):
    if ts is None:
        ts = rtc_unix_ts_int()
    st = _load_state()
    start_ts = st.get("pending_charge_start_ts")
    try:
        if start_ts is not None:
            start_ts = int(start_ts)
    except Exception:
        start_ts = None
    end_ts = int(ts)
    if start_ts is None:
        
        start_ts = end_ts
        st["pending_charge_start_ts"] = start_ts

    
    st["pending_charge_end_ts"] = end_ts
    mod = _normalize_module(module or st.get("pending_charge_module"))
    _atomic_save_cbor(STATE_PATH, st)

    
    _enqueue_event(
        {
            "etype": "charging_session",
            "ts": end_ts,
            "module": mod,
            "data": {"start_ts": int(start_ts), "end_ts": end_ts},
        }
    )

    
    st["pending_charge_start_ts"] = None
    st["pending_charge_end_ts"] = None
    st["pending_charge_module"] = None
    _atomic_save_cbor(STATE_PATH, st)


def record_vehicle_event(kind, data=None, ts=None, module=None):
    """
    轻量记录车辆相关事件到周期日志队列。
    :param kind: 支持 "vehicle_state"/"minor_disturbance"/"harsh_dynamics"/"impact_collision"
    :param data: 可选详情（须可被 CBOR 序列化）；会过滤 ts_ms/reason/event_level 字段，
                 且 lin_mag_mps2 统一保留两位小数
    :param ts: Unix 秒时间戳，默认当前 RTC
    """
    allowed_kinds = (
        "vehicle_state",
        "minor_disturbance",
        "harsh_dynamics",
        "impact_collision",
    )
    if not isinstance(kind, str) or kind not in allowed_kinds:
        return
    if ts is None:
        ts = rtc_unix_ts_int()
    body = {"kind": kind}
    if isinstance(data, dict) and data:
        for k, v in data.items():
            if k in ("ts_ms", "reason", "event_level"):
                continue
            if k == "lin_mag_mps2":
                try:
                    v = round(float(v), 2)
                except Exception:
                    pass
            body[k] = v
    _enqueue_event(
        {
            "etype": "vehicle_event",
            "ts": int(ts),
            "module": _normalize_module(module),
            "data": body,
        }
    )


def record_power_event(kind, data=None, ts=None, module=None):
    """
    兼容旧调用点：
    - MQTT 报文发送归档到 mqtt_connect_attempts
    - 其它 power_* 事件忽略
    """
    if not isinstance(kind, str) or not kind:
        return
    k = str(kind).strip().lower()
    if not k:
        return
    if not k.startswith("power_"):
        k = "power_" + k
    if k != "power_mqtt_tx":
        return
    if ts is None:
        ts = rtc_unix_ts_int()
    d = data if isinstance(data, dict) else {}
    if k == "power_mqtt_tx":
        ok_v = 1 if int(d.get("ok", 0) or 0) == 1 else 0
        _enqueue_event(
            {
                "etype": "mqtt_connect_attempt",
                "ts": int(ts),
                "module": _normalize_module(module),
                "data": {
                    "ok": ok_v,
                    "event": "tx",
                    "bytes": d.get("bytes", None),
                    "reason": d.get("reason", None),
                },
            }
        )
        return
    return


def record_watchdog_trigger(reason=None, ts=None, module=None):
    if ts is None:
        ts = rtc_unix_ts_int()
    st = _load_state()
    st["watchdog_trigger_total"] = int(st.get("watchdog_trigger_total", 0)) + 1
    _atomic_save_cbor(STATE_PATH, st)
    data = {}
    if isinstance(reason, str) and reason:
        data["reason"] = reason
    _enqueue_event(
        {
            "etype": "watchdog_trigger",
            "ts": int(ts),
            "module": _normalize_module(module),
            "data": data,
        }
    )


def _get_reset_cause_snapshot():
    """
    获取本次启动的复位原因快照（尽量兼容不同固件）。
    返回 dict 或 None。
    """
    m = _machine
    if m is None:
        return None
    cause_val = None
    try:
        fn = getattr(m, "reset_cause", None)
        if fn is not None:
            cause_val = fn()
    except Exception:
        cause_val = None
    out = {"raw": cause_val}
    
    try:
        if cause_val is not None:
            name = None
            for k in dir(m):
                if k.endswith("_RESET"):
                    try:
                        if getattr(m, k) == cause_val:
                            name = k
                            break
                    except Exception:
                        pass
            if name:
                out["name"] = name
    except Exception:
        pass
    return out


def record_reset_cause(ts=None, detail=None, module=None):
    """
    开机记录复位原因：用于区分 WDT vs 掉电/上电 vs 软件复位等。
    """
    return


def on_boot(ts=None):
    if ts is None:
        ts = rtc_unix_ts_int()
    st = _load_state()

    
    try:
        pending_end_ts = st.get("pending_charge_end_ts")
        pending_start_ts = st.get("pending_charge_start_ts")
        if pending_end_ts is not None and pending_start_ts is not None:
            pending_end_ts = int(pending_end_ts)
            pending_start_ts = int(pending_start_ts)
            _enqueue_event(
                {
                    "etype": "charging_session",
                    "ts": pending_end_ts,
                    "module": _normalize_module(st.get("pending_charge_module")),
                    "data": {"start_ts": pending_start_ts, "end_ts": pending_end_ts},
                }
            )
            st["pending_charge_start_ts"] = None
            st["pending_charge_end_ts"] = None
            st["pending_charge_module"] = None
            _atomic_save_cbor(STATE_PATH, st)
    except Exception:
        pass

    
    try:
        pending_open_ts = st.get("pending_gnss_open_ts")
        pending_method = st.get("pending_gnss_method")
        if pending_open_ts is not None and pending_method:
            pending_open_ts = int(pending_open_ts)
            
            ttff_s = float(ts - pending_open_ts) if ts >= pending_open_ts else 0.0
            record_gnss_attempt(
                pending_open_ts,
                pending_method,
                ttff_s,
                False,
                end_ts=ts,
                module=st.get("pending_gnss_module"),
            )
            
            st["pending_gnss_open_ts"] = None
            st["pending_gnss_method"] = None
            st["pending_gnss_module"] = None
    except Exception:
        pass

    st["reboot_total"] = int(st.get("reboot_total", 0)) + 1
    reboot_total = st["reboot_total"]
    _atomic_save_cbor(STATE_PATH, st)
    _enqueue_event(
        {
            "etype": "device_reboot",
            "ts": int(ts),
            "module": "cycle_log_service",
            "data": {"total_reboots": int(reboot_total)},
        }
    )


def _aggregate_for_payload(items):
    """
    将队列事件聚合成云端更易解析的结构。
    """
    out = {
        "mode_switches": [],
        "mqtt_connect_attempts": {
            "connect_ok": 0,
            "connect_fail": 0,
            "tx_ok": 0,
            "tx_fail": 0,
            "tx_bytes_total": 0,
            "connect_fail_ts": [],
            "tx_fail_ts": [],
        },
        "gnss_attempts": [],
        "charging_sessions": [],
        "watchdog_triggers": [],
        "device_reboots": [],
        "vehicle_events": [],
    }
    for ev in items:
        if not isinstance(ev, dict):
            continue
        etype = ev.get("etype")
        ts = ev.get("ts")
        data = ev.get("data") or {}
        try:
            ts = int(ts)
        except Exception:
            continue
        if etype == "mode_switch":
            if isinstance(data, dict) and "mode" in data:
                out["mode_switches"].append({"ts": ts, "mode": data.get("mode")})
        elif etype == "mqtt_connect_attempt":
            if isinstance(data, dict):
                try:
                    ok_v = 1 if int(data.get("ok", 0) or 0) == 1 else 0
                except Exception:
                    ok_v = 0
                ev_name = data.get("event", "connect")
                if ev_name == "tx":
                    if ok_v == 1:
                        out["mqtt_connect_attempts"]["tx_ok"] = (
                            int(out["mqtt_connect_attempts"].get("tx_ok", 0)) + 1
                        )
                    else:
                        out["mqtt_connect_attempts"]["tx_fail"] = (
                            int(out["mqtt_connect_attempts"].get("tx_fail", 0)) + 1
                        )
                        out["mqtt_connect_attempts"]["tx_fail_ts"].append(ts)
                    try:
                        b = int(data.get("bytes", 0) or 0)
                    except Exception:
                        b = 0
                    if b > 0:
                        out["mqtt_connect_attempts"]["tx_bytes_total"] = (
                            int(out["mqtt_connect_attempts"].get("tx_bytes_total", 0))
                            + b
                        )
                else:
                    if ok_v == 1:
                        out["mqtt_connect_attempts"]["connect_ok"] = (
                            int(out["mqtt_connect_attempts"].get("connect_ok", 0)) + 1
                        )
                    else:
                        out["mqtt_connect_attempts"]["connect_fail"] = (
                            int(out["mqtt_connect_attempts"].get("connect_fail", 0)) + 1
                        )
                        out["mqtt_connect_attempts"]["connect_fail_ts"].append(ts)
        elif etype == "gnss_attempt":
            if isinstance(data, dict):
                
                ga = {
                    "open_ts": int(data.get("open_ts", ts)),
                    "method": data.get("method", "unknown"),
                    "success": int(data.get("success", 0) or 0),
                    "ttff_s": data.get("ttff_s", None),
                }
                if data.get("on", None) is not None:
                    ga["on"] = data.get("on")
                out["gnss_attempts"].append(ga)
        elif etype == "charging_session":
            if isinstance(data, dict) and "start_ts" in data and "end_ts" in data:
                out["charging_sessions"].append(
                    {
                        "start_ts": int(data.get("start_ts")),
                        "end_ts": int(data.get("end_ts")),
                    }
                )
        elif etype == "watchdog_trigger":
            if isinstance(data, dict):
                out["watchdog_triggers"].append(
                    {"ts": ts, "reason": data.get("reason", None)}
                )
        elif etype == "device_reboot":
            if isinstance(data, dict):
                out["device_reboots"].append(
                    {
                        "ts": ts,
                        "total_reboots": int(data.get("total_reboots", 0) or 0),
                    }
                )
        elif etype == "vehicle_event":
            if isinstance(data, dict):
                row = dict(data)
                # 历史存量兼容：即使旧数据里有 ts_ms/reason/event_level，上报前也移除
                try:
                    row.pop("ts_ms", None)
                    row.pop("reason", None)
                    row.pop("event_level", None)
                except Exception:
                    pass
                if "lin_mag_mps2" in row:
                    try:
                        row["lin_mag_mps2"] = round(float(row.get("lin_mag_mps2")), 2)
                    except Exception:
                        pass
                row["ts"] = ts
                try:
                    row.pop("module", None)
                    row.pop("source", None)
                    row.pop("state", None)
                except Exception:
                    pass
                if row.get("kind") == "power_mqtt_tx":
                    try:
                        ok_v = 1 if int(row.get("ok", 0) or 0) == 1 else 0
                    except Exception:
                        ok_v = 0
                    if ok_v == 1:
                        out["mqtt_connect_attempts"]["tx_ok"] = (
                            int(out["mqtt_connect_attempts"].get("tx_ok", 0)) + 1
                        )
                    else:
                        out["mqtt_connect_attempts"]["tx_fail"] = (
                            int(out["mqtt_connect_attempts"].get("tx_fail", 0)) + 1
                        )
                        out["mqtt_connect_attempts"]["tx_fail_ts"].append(ts)
                    try:
                        b = int(row.get("bytes", 0) or 0)
                    except Exception:
                        b = 0
                    if b > 0:
                        out["mqtt_connect_attempts"]["tx_bytes_total"] = (
                            int(out["mqtt_connect_attempts"].get("tx_bytes_total", 0))
                            + b
                        )
                    continue
                if row.get("kind") not in (
                    "vehicle_state",
                    "minor_disturbance",
                    "harsh_dynamics",
                    "impact_collision",
                ):
                    continue
                out["vehicle_events"].append(row)
    return out


def report_and_clear_cycle_logs(mqtt_app, token=None, max_events=None):
    """
    服务器命令触发：上报当前 pending 队列，并在 publish_raw 成功后清除已发送事件。
    :return: dict
    """
    lock = _queue_lock
    items = []
    pending_before = 0
    items_to_send = []
    try:
        # Phase 1: 在锁内拍快照并组包，避免并发改动导致统计抖动
        if lock is not None:
            lock.acquire()
        try:
            if mqtt_app is None or not getattr(mqtt_app, "connected", False):
                items = _load_queue()
                return {
                    "ok": 0,
                    "reported": 0,
                    "pending_before": len(items),
                    "pending_after": len(items),
                    "reason": "mqtt_not_connected",
                }

            items = _load_queue()
            pending_before = len(items)
            if pending_before <= 0:
                return {
                    "ok": 1,
                    "reported": 0,
                    "pending_before": 0,
                    "pending_after": 0,
                }

            if max_events is not None:
                try:
                    max_events = int(max_events)
                except Exception:
                    max_events = None
            if max_events is not None and max_events > 0:
                items_to_send = items[:max_events]
            else:
                items_to_send = items

            st = _load_state()
            pending_total_reboots = int(st.get("reboot_total", 0) or 0)
            pending_total_watchdog = int(st.get("watchdog_trigger_total", 0) or 0)

            agg = _aggregate_for_payload(items_to_send)

            payload_d = {
                "device_id": get_device_id(),
                "token": token,
                "totals": {
                    "reboot_total": pending_total_reboots,
                    "watchdog_trigger_total": pending_total_watchdog,
                },
                "data": agg,
            }
            payload = {"t": "cycle_log", "d": payload_d, "ts": rtc_unix_ts_int()}
            payload_bin = cbor_dumps(payload)
            log_info(
                "[CycleLog] report snapshot ready: pending_before={}, send_count={}".format(
                    pending_before, len(items_to_send)
                )
            )
        finally:
            if lock is not None:
                try:
                    lock.release()
                except Exception:
                    pass

        # Phase 2: 锁外发送，避免 publish_raw 内记录功耗事件时递归拿同一把锁导致死锁
        ok = mqtt_app.publish_raw(payload_bin)
        if not ok:
            try:
                cur = _load_queue()
            except Exception:
                cur = items
            return {
                "ok": 0,
                "reported": 0,
                "pending_before": pending_before,
                "pending_after": len(cur),
                "reason": "publish_raw_failed",
            }
        log_info("[CycleLog] report publish ok")

        # Phase 3: 发送成功后再锁内扣减已发送前缀，并重写 journal
        if lock is not None:
            lock.acquire()
        try:
            cur = _load_queue()
            sent_n = len(items_to_send)
            if sent_n < 0:
                sent_n = 0
            if sent_n > len(cur):
                sent_n = len(cur)
            remain = cur[sent_n:]
            _atomic_save_cbor(QUEUE_PATH, remain)
            _rewrite_journal_events([])
            log_info(
                "[CycleLog] report cleanup done: reported={}, pending_after={}".format(
                    len(items_to_send), len(remain)
                )
            )
            return {
                "ok": 1,
                "reported": len(items_to_send),
                "pending_before": pending_before,
                "pending_after": len(remain),
            }
        finally:
            if lock is not None:
                try:
                    lock.release()
                except Exception:
                    pass
    except Exception as e:
        log_error("[CycleLog] report failed:", e)
        try:
            cur = _load_queue()
        except Exception:
            cur = []
        return {
            "ok": 0,
            "reported": 0,
            "pending_before": pending_before if pending_before > 0 else len(cur),
            "pending_after": len(cur),
            "reason": "exception",
        }
