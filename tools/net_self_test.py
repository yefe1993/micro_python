"""
蜂窝网络质量探测（QuecPython / MicroPython）

供业务层（如 service.report_queue）判断「数据面是否可用」「信号是否过弱」：
- read_network_status() → data_connected、ip、registered
- read_signal_strength() → csq、rssi_dbm、rsrp_dbm、rsrq_db

无 SIM 自检、无控制台输出、不保留大块 raw 调试字段。
"""


def _safe_import(name):
    try:
        return __import__(name)
    except Exception:
        return None


def _first_int_negative_rssi(cell):
    try:
        for v in reversed(cell):
            if isinstance(v, int) and v < 0:
                return v
    except Exception:
        pass
    return None


def _valid_lte_dbm(v):
    if not isinstance(v, int):
        return False
    if v == 99:
        return False
    return -140 <= v <= -44


def _parse_cell_tuple_signal(cell):
    if not isinstance(cell, tuple):
        return None
    n = len(cell)
    try:
        if n == 8:
            v = cell[7]
            if isinstance(v, int):
                if v == 99:
                    return None
                if 0 <= v <= 63:
                    return v - 111
                if -121 <= v <= -25:
                    return v
            return None
        if n == 9:
            a7, a8 = cell[7], cell[8]
            if _valid_lte_dbm(a7):
                return a7
            if isinstance(a8, int) and a8 != 99 and -122 <= a8 <= -24:
                return a8
            if isinstance(a7, int) and -122 <= a7 <= -24:
                return a7
    except Exception:
        pass
    return None


def _flatten_cellinfo(cells):
    flat = []
    if not isinstance(cells, list):
        return flat
    for item in cells:
        if isinstance(item, tuple):
            flat.append(item)
        elif isinstance(item, list):
            for sub in item:
                if isinstance(sub, tuple):
                    flat.append(sub)
    return flat


def read_signal_strength():
    """
    返回 dict：csq, rssi_dbm, rsrp_dbm, rsrq_db（无则 None）。
    LTE 优先 net.getSignal 的 RSRP；否则 CSQ / getCellInfo。
    """
    net = _safe_import("net")
    out = {
        "csq": None,
        "rssi_dbm": None,
        "rsrp_dbm": None,
        "rsrq_db": None,
    }
    if not net:
        return out

    if hasattr(net, "getSignal"):
        for call in (
            lambda: net.getSignal(),
            lambda: net.getSignal(0),
            lambda: net.getSignal(1),
        ):
            try:
                sig = call()
                if isinstance(sig, tuple) and len(sig) >= 2:
                    lte = sig[1]
                    if isinstance(lte, (list, tuple)) and len(lte) >= 2:
                        rssi_lte = lte[0]
                        rsrp = lte[1]
                        rsrq = lte[2] if len(lte) > 2 else None
                        if _valid_lte_dbm(rsrp):
                            out["rsrp_dbm"] = rsrp
                            out["rssi_dbm"] = rsrp
                            if isinstance(rsrq, int) and -21 <= rsrq <= -2:
                                out["rsrq_db"] = rsrq
                            return out
                        if _valid_lte_dbm(rssi_lte):
                            out["rssi_dbm"] = rssi_lte
                            return out
            except TypeError:
                continue
            except Exception:
                break

    if hasattr(net, "csqQueryPoll"):
        try:
            v = net.csqQueryPoll()
            if isinstance(v, int) and v != -1:
                out["csq"] = v
        except Exception:
            pass

    if out["csq"] is None and hasattr(net, "csq"):
        try:
            v = net.csq()
            if isinstance(v, (list, tuple)) and len(v) >= 1:
                out["csq"] = v[0]
            else:
                out["csq"] = v
        except Exception:
            pass

    if out["rssi_dbm"] is None:
        try:
            if isinstance(out["csq"], int) and 0 <= out["csq"] <= 31:
                out["rssi_dbm"] = -113 + 2 * out["csq"]
        except Exception:
            pass

    if out["rssi_dbm"] is None and hasattr(net, "getCellInfo"):
        try:
            cells = net.getCellInfo()
            flat = _flatten_cellinfo(cells)
            best = None
            for cell in flat:
                dbm = _parse_cell_tuple_signal(cell)
                if isinstance(dbm, int):
                    if best is None or dbm > best:
                        best = dbm
            if isinstance(best, int):
                out["rssi_dbm"] = best
            if out["rssi_dbm"] is None:
                fbest = None
                for cell in flat:
                    rssi = _first_int_negative_rssi(cell)
                    if isinstance(rssi, int) and rssi < -25:
                        if fbest is None or rssi > fbest:
                            fbest = rssi
                if isinstance(fbest, int):
                    out["rssi_dbm"] = fbest
        except Exception:
            pass

    return out


def read_network_status():
    """
    返回 dict：registered, data_connected, ip（无则 None）。
    """
    net = _safe_import("net")
    dataCall = _safe_import("dataCall")
    checkNet = _safe_import("checkNet")

    out = {
        "registered": None,
        "data_connected": None,
        "ip": None,
    }

    def _parse_net_state_tuple(st):
        try:
            if isinstance(st, (list, tuple)) and len(st) >= 2:
                b = st[1]
                if (
                    isinstance(b, (list, tuple))
                    and len(b) >= 1
                    and isinstance(b[0], int)
                ):
                    return b[0] == 1
        except Exception:
            pass
        return None

    def _parse_datacall_info_tuple(info):
        ip = None
        connected = None
        try:
            if isinstance(info, (list, tuple)) and len(info) >= 3:
                v = info[2]
                if (
                    isinstance(v, (list, tuple))
                    and len(v) >= 3
                    and isinstance(v[2], str)
                ):
                    cand = v[2].strip()
                    if cand and cand != "::":
                        ip = cand
                    if ip and "." in ip:
                        connected = True
        except Exception:
            pass
        return connected, ip

    if checkNet and hasattr(checkNet, "getState"):
        try:
            st = checkNet.getState()
            if isinstance(st, int):
                out["registered"] = st == 1
            elif isinstance(st, dict):
                if "registered" in st:
                    out["registered"] = bool(st.get("registered"))
                elif "ready" in st:
                    out["registered"] = bool(st.get("ready"))
        except Exception:
            pass

    if out["registered"] is None and net:
        for fn in ("getState", "getNetStatus", "getNetworkState"):
            if hasattr(net, fn):
                try:
                    st = getattr(net, fn)()
                    if isinstance(st, int):
                        out["registered"] = st == 1
                    elif isinstance(st, dict):
                        if "registered" in st:
                            out["registered"] = bool(st.get("registered"))
                        elif "state" in st and isinstance(st.get("state"), int):
                            out["registered"] = st.get("state") == 1
                    elif fn == "getState":
                        parsed = _parse_net_state_tuple(st)
                        if parsed is not None:
                            out["registered"] = parsed
                    break
                except Exception:
                    pass

    if dataCall and hasattr(dataCall, "getInfo"):
        for args in ((1, 0), (1, 1), (0, 0)):
            try:
                info = dataCall.getInfo(args[0], args[1])
                if isinstance(info, dict):
                    out["ip"] = info.get("ip") or info.get("IP") or out["ip"]
                    if "state" in info:
                        out["data_connected"] = bool(info.get("state"))
                elif isinstance(info, (list, tuple)):
                    parsed_conn, parsed_ip = _parse_datacall_info_tuple(info)
                    if out["data_connected"] is None and parsed_conn is not None:
                        out["data_connected"] = parsed_conn
                    if out["ip"] is None and parsed_ip is not None:
                        out["ip"] = parsed_ip
                    if out["ip"] is None:
                        for v in info:
                            if isinstance(v, str) and "." in v:
                                out["ip"] = v
                                break
                if out["ip"] or out["data_connected"] is not None:
                    break
            except Exception:
                pass

        if out["data_connected"] is None and hasattr(dataCall, "getState"):
            try:
                st = dataCall.getState(1)
                if isinstance(st, int):
                    out["data_connected"] = st == 1
            except Exception:
                pass

    if out["ip"] is None and net:
        for fn in ("getIP", "getIp", "getLocalIP"):
            if hasattr(net, fn):
                try:
                    ip = getattr(net, fn)()
                    if ip not in (None, -1, "", b""):
                        out["ip"] = str(ip).strip()
                    break
                except Exception:
                    pass

    return out
