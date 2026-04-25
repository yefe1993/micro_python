import uos
import ujson
import utime
import _thread

from usr.utils.logger import log_debug, log_warn
from usr.utils.timeutil import rtc_unix_ts_int
from usr.utils.cbor_min import dumps as cbor_dumps, loads as cbor_loads
from service.cycle_log_service import record_power_event

QUEUE_PATH = "/usr/.data_report_queue.cbor"
QUEUE_PATH_LEGACY = "/usr/.data_report_queue.json"
MAX_ITEMS = 100
MAX_AGE_S = 6 * 3600
RSRP_GOOD_MIN = -115
CSQ_GOOD_MIN = 8

_cached_quality_ok = None
_flush_in_progress = False
_flush_lock = _thread.allocate_lock()


def _b64_to_bytes(s):
    import ubinascii

    if not isinstance(s, str):
        s = str(s)
    s = s.replace("\n", "").strip()
    return ubinascii.a2b_base64(s)


def _telemetry_wire_bytes(payload):
    if isinstance(payload, bytes):
        return payload
    if isinstance(payload, str):
        if not payload:
            return None
        c0 = payload[0]
        if c0 == "{" or c0 == "[":
            try:
                return cbor_dumps(ujson.loads(payload))
            except Exception:
                return None
        return None
    return None


def _telemetry_as_dict(wire):
    try:
        o = cbor_loads(wire)
        return o if isinstance(o, dict) else None
    except Exception:
        return None


def _import_net_self_test():
    try:
        import tools.net_self_test as nst

        return nst.read_network_status, nst.read_signal_strength
    except Exception:
        pass
    try:
        import net_self_test as nst

        return nst.read_network_status, nst.read_signal_strength
    except Exception:
        pass
    return None, None


def _data_link_ok(ns):
    if not isinstance(ns, dict):
        return False
    if ns.get("data_connected") is True:
        return True
    ip = ns.get("ip")
    if isinstance(ip, str):
        s = ip.strip()
        if s and s != "::" and s != "0.0.0.0" and "." in s:
            return True
    return False


def _signal_ok(sig):
    if not isinstance(sig, dict):
        return True
    rsrp = sig.get("rsrp_dbm")
    if isinstance(rsrp, int) and rsrp != 99:
        return rsrp >= RSRP_GOOD_MIN
    rssi = sig.get("rssi_dbm")
    if isinstance(rssi, int) and rssi != 99:
        return rssi >= RSRP_GOOD_MIN
    csq = sig.get("csq")
    if isinstance(csq, int) and 0 <= csq <= 31:
        return csq >= CSQ_GOOD_MIN
    return True


def _evaluate_network_quality_now(mqtt_app):
    if mqtt_app is None or not getattr(mqtt_app, "connected", False):
        return False
    read_ns, read_sig = _import_net_self_test()
    if not read_ns or not read_sig:
        return True
    try:
        ns = read_ns()
    except Exception:
        ns = {}
    if not _data_link_ok(ns):
        return False
    try:
        sig = read_sig()
    except Exception:
        return True
    if not _signal_ok(sig):
        return False
    return True


def report_queue_refresh_quality(mqtt_app):
    global _cached_quality_ok
    try:
        _cached_quality_ok = bool(_evaluate_network_quality_now(mqtt_app))
    except Exception:
        _cached_quality_ok = False


def is_network_good_for_report(mqtt_app):
    return _evaluate_network_quality_now(mqtt_app)


def _batch_size():
    try:
        import urandom

        return 3 + (urandom.getrandbits(8) % 3)
    except Exception:
        return 4


def _record_to_wire(rec):
    """
    将磁盘/兼容格式转为 MQTT 待发 bytes。
    新格式：{"ts", "w": bytes}
    旧 JSON：{"ts", "p": str, "cbor": 0|1}
    """
    if not isinstance(rec, dict):
        return None
    w = rec.get("w")
    if isinstance(w, (bytes, bytearray)):
        b = bytes(w)
        return b if b else None
    if isinstance(w, str):
        try:
            return _b64_to_bytes(w)
        except Exception:
            return None
    p = rec.get("p")
    if not isinstance(p, str) or not p:
        return None
    if rec.get("cbor"):
        try:
            return _b64_to_bytes(p)
        except Exception:
            return None
    return p.encode("utf-8")


def _normalize_queue(items, now_ts):
    if not items:
        return []
    out = []
    for rec in items:
        if not isinstance(rec, dict):
            continue
        ts = rec.get("ts")
        try:
            ts = int(ts)
        except Exception:
            continue
        if now_ts - ts > MAX_AGE_S:
            continue
        wire = _record_to_wire(rec)
        if not wire:
            continue
        out.append({"ts": ts, "w": wire})
    out.sort(key=lambda x: x["ts"])
    while len(out) > MAX_ITEMS:
        out.pop(0)
    return out


def _load_queue():
    try:
        uos.stat(QUEUE_PATH)
        with open(QUEUE_PATH, "rb") as f:
            raw = f.read()
        if not raw:
            return []
        data = cbor_loads(raw)
        if isinstance(data, list):
            return data
    except Exception:
        pass
    try:
        with open(QUEUE_PATH_LEGACY, "r") as f:
            raw = f.read()
        if not raw:
            return []
        data = ujson.loads(raw)
        if isinstance(data, list):
            now_ts = rtc_unix_ts_int()
            norm = _normalize_queue(data, now_ts)
            _save_queue(norm)
            try:
                uos.remove(QUEUE_PATH_LEGACY)
            except Exception:
                pass
            return norm
    except Exception:
        pass
    return []


def _save_queue(items):
    try:
        try:
            uos.mkdir("/usr")
        except Exception:
            pass
        payload = cbor_dumps(items)
        tmp = QUEUE_PATH + ".tmp"
        with open(tmp, "wb") as f:
            f.write(payload)
        try:
            uos.remove(QUEUE_PATH)
        except Exception:
            pass
        try:
            uos.rename(tmp, QUEUE_PATH)
        except Exception:
            try:
                with open(QUEUE_PATH, "wb") as f:
                    f.write(payload)
            except Exception:
                pass
            try:
                uos.remove(tmp)
            except Exception:
                pass
    except Exception as e:
        log_warn("[ReportQueue] save failed:", e)


def _payload_should_cache_dict(o):
    if not isinstance(o, dict):
        return False
    if o.get("loc_once") == 1 or o.get("loc_once") is True:
        return True
    t = o.get("t")
    if t == "ver" or t == "ota":
        return True
    if t == "hb":
        d = o.get("d")
        if isinstance(d, dict) and "location" in d:
            loc = d.get("location")
            if loc is not None:
                return True
        return False
    return False


def report_queue_submit(mqtt_app, payload):
    wire = _telemetry_wire_bytes(payload)
    if not wire:
        return

    o = _telemetry_as_dict(wire)

    if isinstance(o, dict) and o.get("t") == "loc":
        if mqtt_app is not None and getattr(mqtt_app, "connected", False):
            try:
                mqtt_app.publish_raw(wire)
            except Exception:
                pass
        return

    cache = _payload_should_cache_dict(o) if o is not None else False

    if mqtt_app is None:
        if cache:
            _enqueue_only(wire)
        return

    if not getattr(mqtt_app, "connected", False):
        if cache:
            _enqueue_only(wire)
        return

    if _cached_quality_ok is None:
        report_queue_refresh_quality(mqtt_app)

    if _cached_quality_ok:
        ok = mqtt_app.publish_raw(wire)
        if ok:
            return
    if cache:
        _enqueue_only(wire)


def _enqueue_only(wire):
    now_ts = rtc_unix_ts_int()
    items = _load_queue()
    items = _normalize_queue(items, now_ts)
    items.append({"ts": now_ts, "w": wire})
    items = _normalize_queue(items, now_ts)
    _save_queue(items)
    try:
        record_power_event(
            "mqtt_queue_enqueue",
            {"bytes": len(wire), "pending": len(items)},
            module="report_queue",
        )
    except Exception:
        pass
    try:
        log_debug("[ReportQueue] enqueued, pending={}".format(len(items)))
    except Exception:
        pass


def report_queue_flush(mqtt_app):
    if mqtt_app is None or not getattr(mqtt_app, "connected", False):
        return
    if not _cached_quality_ok:
        return
    now_ts = rtc_unix_ts_int()
    items = _normalize_queue(_load_queue(), now_ts)
    if not items:
        return
    n = _batch_size()
    sent = 0
    while sent < n and items:
        rec = items[0]
        w = rec.get("w")
        if not isinstance(w, bytes) or not w:
            items.pop(0)
            continue
        ok = mqtt_app.publish_raw(w)
        if not ok:
            break
        items.pop(0)
        sent += 1
    _save_queue(items)
    try:
        if sent > 0:
            record_power_event(
                "mqtt_queue_flush",
                {"sent": int(sent), "remain": len(items), "batch": int(n)},
                module="report_queue",
            )
    except Exception:
        pass


def _flush_worker(mqtt_app):
    global _flush_in_progress
    try:
        report_queue_flush(mqtt_app)
    finally:
        try:
            _flush_lock.acquire()
            _flush_in_progress = False
            _flush_lock.release()
        except Exception:
            _flush_in_progress = False


def report_queue_flush_nonblocking(mqtt_app, min_interval_s=2):
    """
    非阻塞触发补发：主循环只负责发起，不等待网络发送完成。
    """
    global _flush_in_progress
    if mqtt_app is None or not getattr(mqtt_app, "connected", False):
        return
    try:
        now = utime.time()
        last = getattr(report_queue_flush_nonblocking, "_last_start_ts", 0)
        if now - int(last) < int(min_interval_s):
            return
    except Exception:
        now = 0
    try:
        _flush_lock.acquire()
        if _flush_in_progress:
            _flush_lock.release()
            return
        _flush_in_progress = True
        _flush_lock.release()
    except Exception:
        if _flush_in_progress:
            return
        _flush_in_progress = True
    try:
        _thread.start_new_thread(_flush_worker, (mqtt_app,))
        report_queue_flush_nonblocking._last_start_ts = now
    except Exception:
        _flush_in_progress = False
        report_queue_flush(mqtt_app)
