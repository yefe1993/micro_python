"""
OTA 应用
负责接收升级指令，下载升级包并触发重启
- Archive OTA: 单包 tar.gz 下载；OTA 前始终清空业务代码腾出空间，有 previous.tar.gz 时可回滚
"""

import _thread
import utime
import ujson
import uos
import uzlib
import gc
from driver.power_manager import PowerManager
from service.event_mesh import subscribe, publish_sync
from service import rollback_service
from service.device_info import get_device_id
from service.cycle_log_service import record_power_event
from usr.utils.timeutil import rtc_unix_ts
from usr.utils.cbor_min import dumps as cbor_dumps


_WBITS_GZIP = 31


APP_VERSION = "1.1.9"


BATTERY_THRESHOLD = 20


OTA_ARCHIVE_PATH = "/usr/ota_temp/update.tar.gz"

OTA_BACKUP_ARCHIVE = "/usr/ota_backup/previous.tar.gz"

MIN_ARCHIVE_SIZE = 1024


_SOCKET_RECV_SIZE = 2048

_OTA_DEBUG = False


REQUEST_RELOAD_AFTER_OTA = False

OTA_RELOAD_PENDING_FILE = "/usr/.ota_reload_pending"


OTA_LAST_REQUEST_STATE_FILE = "/usr/.ota_last_request_state"

OTA_DUP_WINDOW_SEC = 3600


def _fnv1a_32(s):
    """
    生成确定性 32-bit hash（避免 Python hash() 在不同进程随机化）。
    """
    if s is None:
        return 0
    try:
        if not isinstance(s, str):
            s = str(s)
        data = s.encode("utf-8")
    except Exception:
        data = b""
    h = 0x811C9DC5
    for b in data:
        h ^= b
        h = (h * 0x01000193) & 0xFFFFFFFF
    return h


def _build_ota_fingerprint(ota_payload):
    """
    从 OTA payload 构造“请求指纹”，用于 retained/replay 去重。
    只提取和“内容是否一致”强相关的字段。
    """
    if not isinstance(ota_payload, dict):
        return None

    ota_type = ota_payload.get("type") or ""
    version = ota_payload.get("version") or ota_payload.get("target_version") or ""
    force = ota_payload.get("force")
    force_part = "force=1" if force is True else "force=0"

    
    if ota_payload.get("url"):
        url = ota_payload.get("url") or ""
        raw = "{}|{}|{}|{}".format(ota_type, url, version, force_part)
        return _fnv1a_32(raw)

    
    files = ota_payload.get("files") or []
    if isinstance(files, list) and files:
        parts = []
        for it in files:
            if isinstance(it, dict):
                p = it.get("path") or ""
                u = it.get("url") or ""
                parts.append("{}:{}".format(p, u))
            else:
                parts.append(str(it))
        raw = "{}|{}|{}|files={}".format(ota_type, version, force_part, ",".join(parts))
        return _fnv1a_32(raw)

    return None


def _read_last_ota_request_state():
    """
    返回 (fp, status, ts)；未找到或解析失败返回 (None, None, 0)。
    """
    try:
        with open(OTA_LAST_REQUEST_STATE_FILE, "r") as f:
            s = f.read()
        if not s:
            return (None, None, 0)
        
        parts = s.split("|")
        if len(parts) >= 3:
            fp_str = parts[0].strip()
            status = parts[1].strip()
            ts = 0
            try:
                ts = int(parts[2].strip())
            except Exception:
                ts = 0
            try:
                fp = int(fp_str)
            except Exception:
                fp = None
            return (fp, status, ts)
    except Exception:
        pass
    return (None, None, 0)


def _write_last_ota_request_state(fp, status):
    """
    status: inprogress|ok|error|skip
    """
    try:
        now = utime.time()
        with open(OTA_LAST_REQUEST_STATE_FILE, "w") as f:
            f.write(
                "{}|{}|{}".format(int(fp) if fp is not None else -1, status, int(now))
            )
    except Exception:
        pass


def _do_restart():
    """
    设备硬件重启（仅当进程内重载不可用时作备用）。
    优先由 main 主循环做进程内重载，无需固件自动执行 main.py。
    """
    try:
        from misc import Power

        Power.powerRestart()
    except Exception:
        try:
            import machine

            machine.reset()
        except Exception:
            pass


def _parse_version_to_ints(ver_str):
    """将版本字符串解析为可比较的整数列表，如 \"1.2.3\" -> [1, 2, 3]；支持 x.y、x 及 -beta 等后缀。"""
    if not ver_str or not isinstance(ver_str, str):
        return [0]
    s = ver_str.strip()
    for sep in ("-", "_", " "):
        if sep in s:
            s = s.split(sep)[0]
    result = []
    for p in s.split("."):
        p = p.strip()
        num = 0
        for c in p:
            if c.isdigit():
                num = num * 10 + (ord(c) - ord("0"))
            else:
                break
        result.append(num)
    return result if result else [0]


def compare_versions(current, target):
    """
    比较两个语义化版本号。
    :return: -1 current < target（需升级）；0 相等；1 current > target（可跳过）
    """
    if not current and not target:
        return 0
    if not target:
        return 1
    if not current:
        return -1
    a, b = _parse_version_to_ints(current), _parse_version_to_ints(target)
    n = max(len(a), len(b))
    for i in range(n):
        va = a[i] if i < len(a) else 0
        vb = b[i] if i < len(b) else 0
        if va < vb:
            return -1
        if va > vb:
            return 1
    return 0


def _is_version_triplet(s):
    """判断字符串是否为 x.y.z 形式（三位数字版本号）"""
    if not s or not isinstance(s, str):
        return False
    parts = s.split(".")
    if len(parts) != 3:
        return False
    for p in parts:
        if not p.isdigit():
            return False
    return True


def _parse_version_from_url(url):
    """
    从 OTA 下载 URL 的路径中解析出版本号，如 http://host/ota/1.1.3.tar.gz -> "1.1.3"。
    只检查路径部分，避免把主机名中的数字（如 IP）误判为版本。
    """
    if not url or not isinstance(url, str):
        return None
    try:
        if "://" in url:
            rest = url.split("://", 1)[1]
            path = rest.split("/", 1)[1] if "/" in rest else ""
        else:
            path = url
    except Exception:
        path = url
    for seg in path.split("/"):
        seg = seg.strip()
        if not seg:
            continue
        base = seg
        for suf in (".tar.gz", ".zip", ".tar"):
            if seg.endswith(suf):
                base = seg[: -len(suf)]
                break
        if base and len(base) > 1 and base[0].lower() == "v":
            base = base[1:]
        if _is_version_triplet(base):
            return base
    return None


def _check_ota_version(msg, ota_type_desc, url=None):
    """
    根据目标版本与当前设备版本比较，决定是否继续执行 OTA。
    目标版本来源（优先级）：payload 的 version/target_version > 从 url 路径解析（如 .../1.1.3.tar.gz -> 1.1.3）；force 为 True 时跳过版本检查。
    :param msg: OTA 指令 dict，可含 version/target_version、force
    :param ota_type_desc: 用于日志的 OTA 类型描述
    :param url: 可选，OTA 下载地址，用于从路径解析版本（如 .../ota/1.1.3.tar.gz）
    :return: (True, None) 表示可以继续；(False, "原因") 表示应跳过并上报
    """
    if not isinstance(msg, dict):
        return (True, None)
    if msg.get("force") is True:
        return (True, None)
    target = msg.get("version") or msg.get("target_version")
    if not target and url:
        target = _parse_version_from_url(url)
    if not target:
        return (True, None)
    try:
        target_str = str(target).strip()
    except Exception:
        return (True, None)
    cmp = compare_versions(APP_VERSION, target_str)
    if cmp > 0:
        return (False, "current({}) > target({}), skip".format(APP_VERSION, target_str))
    if cmp == 0:
        return (False, "already same version ({})".format(APP_VERSION))
    
    if _OTA_DEBUG:
        print(
            "[OTAApp] {} version check: {} -> {}".format(
                ota_type_desc, APP_VERSION, target_str
            )
        )
    return (True, None)


def _get_http_body(resp):
    """
    从 request 响应中提取 body 为 bytes。兼容多种固件（raw/content/body/read 等）。
    :return: (data, None) 成功，(None, "错误描述") 失败
    """
    try:
        data = getattr(resp, "raw", None) or getattr(resp, "content", None)
        if not data:
            data = getattr(resp, "body", None) or getattr(resp, "text", None)
        if not data:
            for name in ("content", "body", "raw", "text"):
                attr = getattr(resp, name, None)
                if attr is not None and callable(attr):
                    data = attr()
                    if data:
                        break
        if not data:
            data = resp
        if data and not isinstance(data, (bytes, bytearray, str)):
            for fn_name in ("getvalue", "get_content", "getcontent"):
                fn = getattr(data, fn_name, None)
                if fn is not None and callable(fn):
                    try:
                        data = fn()
                        if data:
                            break
                    except Exception:
                        pass
        if not data:
            return (None, "Download empty")
        read_fn = getattr(data, "read", None)
        
        if (
            read_fn
            and callable(read_fn)
            and not isinstance(data, (bytes, bytearray, str))
        ):
            chunks = []
            try:
                while True:
                    try:
                        c = read_fn(4096)
                    except TypeError:
                        c = read_fn()
                    if not c:
                        break
                    if isinstance(c, str):
                        c = c.encode("latin-1")
                    elif not isinstance(c, (bytes, bytearray)):
                        c = bytes([c]) if isinstance(c, int) and 0 <= c <= 255 else None
                    if c is not None:
                        chunks.append(c)
                data = b"".join(chunks) if chunks else b""
            except Exception as e:
                
                if chunks:
                    data = b"".join(chunks)
                else:
                    return (None, "Read: {}".format(str(e)))
        elif not isinstance(data, (bytes, bytearray)):
            chunks = []
            try:
                while True:
                    c = read_fn(4096) if read_fn and callable(read_fn) else None
                    if not c:
                        break
                    chunks.append(c)
                data = b"".join(chunks)
            except Exception as e:
                if chunks:
                    data = b"".join(chunks)
                else:
                    return (None, "Read: {}".format(str(e)))
        if hasattr(data, "__iter__") and not isinstance(data, (str, bytes, bytearray)):
            chunks = []
            for c in data:
                if isinstance(c, (bytes, bytearray)):
                    chunks.append(c)
                elif isinstance(c, str):
                    chunks.append(c.encode("latin-1"))
                elif isinstance(c, int) and 0 <= c <= 255:
                    chunks.append(bytes([c]))
            data = b"".join(chunks)
        if isinstance(data, str):
            data = data.encode("latin-1")
        if not isinstance(data, (bytes, bytearray)):
            return (None, "Unsupported body type")
        return (data, None)
    except Exception as e:
        return (None, "Response: {}".format(str(e)))


def _write_data_to_file(data, path, step=512):
    """
    将 data（bytes/bytearray/str/可切片/可迭代）分块写入文件。
    :return: (total_bytes, None) 成功，(0, "错误描述") 失败
    """
    try:
        with open(path, "wb") as f:
            total = 0
            if isinstance(data, (bytes, bytearray)) or (
                hasattr(data, "__len__") and hasattr(data, "__getitem__")
            ):
                n = int(len(data))
                i = 0
                while i < n:
                    end = min(i + step, n)
                    f.write(data[int(i) : int(end)])
                    total += end - i
                    i = end
            elif isinstance(data, str):
                for i in range(0, len(data), step):
                    b = data[i : i + step].encode("latin-1")
                    f.write(b)
                    total += len(b)
            elif hasattr(data, "__iter__") and not isinstance(
                data, (str, bytes, bytearray)
            ):
                for c in data:
                    if isinstance(c, (bytes, bytearray)):
                        f.write(c)
                        total += len(c)
                    elif isinstance(c, str):
                        b = c.encode("latin-1")
                        f.write(b)
                        total += len(b)
                    else:
                        break
            else:
                return (0, "Unsupported body type")
        return (total, None)
    except Exception as e:
        return (0, "Write: {}".format(str(e)))


def _calc_sha256_hex(filepath):
    """
    计算文件 SHA256（小写十六进制），失败返回 None。
    """
    try:
        import uhashlib
    except Exception:
        return None
    try:
        h = uhashlib.sha256()
        with open(filepath, "rb") as f:
            while True:
                b = f.read(1024)
                if not b:
                    break
                h.update(b)
        d = h.digest()
        return "".join("{:02x}".format(x if isinstance(x, int) else ord(x)) for x in d)
    except Exception:
        return None


def _download_archive_via_socket(url, filepath, timeout_sec=30):
    """
    使用 usocket 做 HTTP GET 并流式写入文件，绕过 request 模块 body 只读 256 字节的问题。
    仅支持 http（无 TLS）。
    :return: (ok, total_bytes, content_length_or_none, err_or_none)
    """
    if not url.startswith("http://"):
        return (False, 0, None, "only http:// is supported")
    url = url[7:].lstrip("/")
    host = ""
    port = 80
    path = "/"
    if "/" in url:
        host, path = url.split("/", 1)
        path = "/" + path
    else:
        host = url
    if ":" in host:
        host, port_str = host.rsplit(":", 1)
        try:
            port = int(port_str)
        except Exception:
            port = 80
    try:
        sock = __import__("usocket").socket(
            __import__("usocket").AF_INET, __import__("usocket").SOCK_STREAM
        )
        try:
            sock.settimeout(timeout_sec)
            addr = __import__("usocket").getaddrinfo(host, port)[0][-1]
            sock.connect(addr)
            req = (
                "GET {} HTTP/1.1\r\n"
                "Host: {}\r\n"
                "User-Agent: Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36\r\n"
                "Accept: application/octet-stream,*/*\r\n"
                "Connection: close\r\n\r\n"
            ).format(path, host)
            sock.send(req.encode("ascii"))
            header_buf = b""
            while b"\r\n\r\n" not in header_buf:
                chunk = sock.recv(256)
                if not chunk:
                    return (False, 0, None, "socket closed before headers")
                header_buf += chunk
                if len(header_buf) > 8192:
                    return (False, 0, None, "headers too large")
            head_end = header_buf.index(b"\r\n\r\n")
            body_start = head_end + 4
            headers_str = header_buf[:head_end].decode("ascii", "ignore")
            lines = headers_str.split("\r\n")
            if not lines or "200" not in lines[0]:
                return (False, 0, None, "http status not 200")
            content_length = None
            chunked = False
            for line in lines[1:]:
                low = line.lower().strip()
                if low.startswith("content-length:"):
                    try:
                        content_length = int(line.split(":", 1)[1].strip())
                    except Exception:
                        pass
                if low.startswith("transfer-encoding:") and "chunked" in low:
                    chunked = True
            with open(filepath, "wb") as f:
                total = 0
                if chunked:
                    
                    buf = (
                        header_buf[body_start:] if body_start < len(header_buf) else b""
                    )
                    while True:
                        while b"\r\n" not in buf:
                            r = sock.recv(_SOCKET_RECV_SIZE)
                            if not r:
                                break
                            buf = buf + r
                        if b"\r\n" not in buf:
                            break
                        idx = buf.index(b"\r\n")
                        line = buf[:idx].decode("ascii", "ignore").strip()
                        buf = buf[idx + 2 :]
                        try:
                            chunk_size = int(line.split(";", 1)[0].strip(), 16)
                        except Exception:
                            break
                        if chunk_size == 0:
                            break
                        while len(buf) < chunk_size:
                            r = sock.recv(_SOCKET_RECV_SIZE)
                            if not r:
                                break
                            buf = buf + r
                        if len(buf) < chunk_size:
                            break
                        f.write(buf[:chunk_size])
                        total += chunk_size
                        buf = buf[chunk_size:]
                        while len(buf) < 2:
                            r = sock.recv(256)
                            if not r:
                                break
                            buf = buf + r
                        if len(buf) >= 2 and buf[:2] == b"\r\n":
                            buf = buf[2:]
                else:
                    if body_start < len(header_buf):
                        first_chunk = header_buf[body_start:]
                        f.write(first_chunk)
                        total += len(first_chunk)
                    while True:
                        if content_length is not None and total >= content_length:
                            break
                        chunk = sock.recv(_SOCKET_RECV_SIZE)
                        if not chunk:
                            break
                        f.write(chunk)
                        total += len(chunk)
                        if content_length is not None and total >= content_length:
                            break
            if (
                (not chunked)
                and (content_length is not None)
                and (int(total) != int(content_length))
            ):
                return (
                    False,
                    total,
                    content_length,
                    "download incomplete: got {}, want {}".format(
                        total, content_length
                    ),
                )
            return (True, total, content_length, None)
        finally:
            try:
                sock.close()
            except Exception:
                pass
    except Exception as e:
        if _OTA_DEBUG:
            print("[OTAApp] Socket download error:", e)
        return (False, 0, None, "socket: {}".format(e))


def _ota_tar_parse_size(size_str):
    """从 tar 头 12 字节解析文件大小（八进制），仅用 0-7 字符，避免异常导致 str->int 错误"""
    if not size_str or not isinstance(size_str, str):
        return 0
    size_str = size_str.strip()
    digits = []
    for c in size_str:
        if c in "01234567":
            digits.append(c)
        else:
            break
    if not digits:
        return 0
    try:
        return int("".join(digits), 8)
    except Exception:
        return 0


def _ota_tar_mkdir_for_file(file_path):
    """确保目标文件所在目录存在"""
    try:
        dir_path = file_path.rsplit("/", 1)[0]
        if not dir_path:
            return
        parts = dir_path.strip("/").split("/")
        cur = ""
        for p in parts:
            cur += "/" + p
            try:
                uos.mkdir(cur)
            except OSError:
                pass
    except Exception:
        pass


def _ota_stream_read_exact(stream, size):
    """
    从流中读取固定字节数；若提前 EOF，返回当前已读内容（可能为空）。
    """
    need = int(size)
    if need <= 0:
        return b""
    out = b""
    while len(out) < need:
        try:
            part = stream.read(need - len(out))
        except Exception:
            return out
        if not part:
            break
        out = out + part
    return out


def _ota_stream_skip_exact(stream, size):
    """
    从流中跳过指定字节数；返回是否完整跳过。
    """
    left = int(size)
    while left > 0:
        chunk = 1024 if left > 1024 else left
        b = _ota_stream_read_exact(stream, chunk)
        if not b:
            return False
        left -= len(b)
    return True


def _ota_extract_tar_from_stream(tar_stream, dest_dir):
    """
    流式解析 tar 并落盘，避免将整个 tar 一次性加载到内存。
    :return: (file_count, err_or_none)
    """
    dest_dir = dest_dir.rstrip("/")
    count = 0
    block = 512
    zero_block = b"\x00" * block
    while True:
        hdr = _ota_stream_read_exact(tar_stream, block)
        if not hdr:
            break
        if len(hdr) < block:
            return (count, "tar_truncated_header")
        if hdr == zero_block:
            
            tail = _ota_stream_read_exact(tar_stream, block)
            if tail and len(tail) < block:
                return (count, "tar_truncated_tail")
            break

        name = hdr[0:100].split(b"\x00")[0].decode("utf-8", "ignore").strip()
        if name.startswith("./"):
            name = name[2:]
        if name.lower().startswith("usr/"):
            name = name[4:]
        size_str = hdr[124:136].decode("ascii", "ignore").strip()
        size = int(_ota_tar_parse_size(size_str) or 0)
        typeflag = hdr[156:157]

        if not name:
            
            if size > 0 and not _ota_stream_skip_exact(tar_stream, size):
                return (count, "tar_truncated_data")
            pad = (block - (size % block)) % block
            if pad > 0 and not _ota_stream_skip_exact(tar_stream, pad):
                return (count, "tar_truncated_padding")
            continue

        if typeflag in (b"0", b"\x00") and size > 0 and not name.endswith("/"):
            out_path = dest_dir + "/" + name
            _ota_tar_mkdir_for_file(out_path)
            try:
                with open(out_path, "wb") as f_out:
                    left = size
                    while left > 0:
                        chunk = 1024 if left > 1024 else left
                        b = _ota_stream_read_exact(tar_stream, chunk)
                        if not b:
                            return (count, "tar_truncated_data")
                        f_out.write(b)
                        left -= len(b)
            except Exception as e:
                if _OTA_DEBUG:
                    print("[OTAApp] write file failed:", out_path, e)
                return (count, "write_file_failed")
            count += 1
        elif size > 0:
            if not _ota_stream_skip_exact(tar_stream, size):
                return (count, "tar_truncated_data")

        pad = (block - (size % block)) % block
        if pad > 0 and not _ota_stream_skip_exact(tar_stream, pad):
            return (count, "tar_truncated_padding")

    if count == 0:
        return (0, "tar_empty_or_invalid")
    return (count, None)


def _ota_extract_tar_gz_inline(archive_path, dest_dir):
    """
    在 ota_app 内完成 tar.gz 解压，仅保留流式 DecompIO + 流式 tar 解析。
    :return: (file_count, err_or_none)
    """
    dest_dir = dest_dir.rstrip("/")
    try:
        with open(archive_path, "rb") as f:
            dec = uzlib.DecompIO(f, 31)
            return _ota_extract_tar_from_stream(dec, dest_dir)
    except Exception as e:
        print("[OTAApp] Stream extract failed: {}".format(e))
        if "memory allocation failed" in str(e):
            return (0, "extract_oom")
        return (0, "stream_extract_failed")


class OTAApp:
    """
    OTA 升级应用
    订阅 OTA/Start 事件，在独立线程中执行下载，避免阻塞主循环
    """

    def __init__(self, mqtt_client):
        self.mqtt = mqtt_client
        self._busy = False
        subscribe("OTA/Start", self._on_ota_start)
        if _OTA_DEBUG:
            print("[OTAApp] Initialized")

    def _on_ota_start(self, topic, msg):
        """
        处理 OTA 启动事件
        :param msg: dict
            Archive: {"type": "archive", "url": "http://.../xxx.tar.gz"}  压缩包 URL
            版本比较（可选）：version/target_version，或从 url 路径解析；force: true 时忽略版本检查。
        """
        if self._busy:
            print("[OTAApp] Already in progress, ignore")
            self._report_status("busy", "Upgrade in progress")
            return

        
        ota_fp = None
        try:
            ota_fp = _build_ota_fingerprint(msg)
        except Exception:
            ota_fp = None
        if ota_fp is not None:
            last_fp, last_status, last_ts = _read_last_ota_request_state()
            if last_fp == ota_fp:
                try:
                    age = int(utime.time()) - int(last_ts)
                except Exception:
                    age = OTA_DUP_WINDOW_SEC + 1
                if age >= 0:
                    
                    if last_status == "ok" and age <= OTA_DUP_WINDOW_SEC:
                        self._report_status(
                            "skip",
                            "duplicate OTA ignored (fp={}, last_status={}, age={}s)".format(
                                ota_fp, last_status, age
                            ),
                        )
                        return
                    if last_status in ("inprogress", "downloading") and age <= 1800:
                        self._report_status(
                            "skip",
                            "duplicate OTA ignored (fp={}, last_status={}, age={}s)".format(
                                ota_fp, last_status, age
                            ),
                        )
                        return
                    if last_status == "error" and age <= 300:
                        self._report_status(
                            "skip",
                            "duplicate OTA ignored (fp={}, last_status={}, age={}s)".format(
                                ota_fp, last_status, age
                            ),
                        )
                        return

        
        if isinstance(msg, dict) and msg.get("type") == "archive":
            url = msg.get("url") or msg.get("url1")
            expected_sha256 = (
                (msg.get("sha256") or "").strip().lower()
                if isinstance(msg.get("sha256"), str)
                else None
            )
            ok, skip_reason = _check_ota_version(msg, "Archive", url=url)
            if not ok:
                print("[OTAApp] Archive OTA skip: {}".format(skip_reason))
                self._report_status("skip", skip_reason)
                return
            if url:
                self._busy = True
                if ota_fp is not None:
                    _write_last_ota_request_state(ota_fp, "inprogress")
                _thread.start_new_thread(
                    self._do_upgrade_archive, (str(url), ota_fp, expected_sha256)
                )
                return
            print("[OTAApp] Archive OTA payload missing url")
            self._report_status("error", "Archive url required")
            return

        
        print("[OTAApp] Unsupported OTA type, need type=archive")
        self._report_status("error", "Unsupported OTA type")

    def _do_upgrade_archive(self, url, ota_fp=None, expected_sha256=None):
        """
        压缩包 OTA：先清空 /usr 下大部分业务代码（保留 previous.tar.gz 与断电恢复最小文件），
        再下载 tar.gz 到临时路径并解压到 /usr，成功后进程内重载。
        服务器压缩包内应为相对路径，如 app/main.py、service/device_info.py
        :param url: 压缩包 HTTP URL，如 http://server/ota/1.0.1.tar.gz
        """
        cleared = False  
        ok_flag = [False]
        
        try:
            record_power_event(
                "ota_start",
                {"url": str(url), "source": "ota_app_thread"},
                module="ota_app",
            )
        except Exception:
            pass
        try:
            PowerManager.enable_auto_sleep(False)
        except Exception:
            pass
        try:
            PowerManager.acquire_wakelock("OTA_UPGRADE_LOCK")
        except Exception:
            pass
        try:
            
            try:
                rollback_service.clean_failed_ota_artifacts()
                rollback_service.clear_rollback_for_new_ota()
            except Exception:
                pass
            
            has_backup = False
            try:
                uos.stat(OTA_BACKUP_ARCHIVE)
                has_backup = True
            except OSError:
                pass
            if has_backup:
                if _OTA_DEBUG:
                    print(
                        "[OTAApp] Rollback will use previous archive (previous.tar.gz)"
                    )
            else:
                if _OTA_DEBUG:
                    print(
                        "[OTAApp] No previous archive; clearing code anyway (no auto-rollback on failure)"
                    )

            
            try:
                rollback_service.clear_all_code_except_backup()
                cleared = True
            except Exception as e:
                print("[OTAApp] Clear app files failed:", e)
                self._archive_fail(False, "error", "Clear failed", ota_fp=ota_fp)
                return
            
            if has_backup:
                if rollback_service.prepare_backup_archive(OTA_BACKUP_ARCHIVE):
                    if _OTA_DEBUG:
                        print(
                            "[OTAApp] Rollback meta re-written for power-loss recovery"
                        )

            
            try:
                bat_info = publish_sync("getSysBatt")
                if bat_info and len(bat_info) >= 2 and bat_info[1] < BATTERY_THRESHOLD:
                    print(
                        "[OTAApp] Archive OTA: Battery too low ({}%), abort".format(
                            bat_info[1]
                        )
                    )
                    self._archive_fail(cleared, "error", "Battery low", ota_fp=ota_fp)
                    return
            except Exception:
                pass

            
            try:
                uos.mkdir("/usr/ota_temp")
            except OSError:
                pass

            if _OTA_DEBUG:
                print("[OTAApp] Downloading archive: {}".format(url))
            total = 0
            socket_ok = False
            content_length = None
            dl_err = None
            if url.startswith("http://"):
                socket_ok, total, content_length, dl_err = _download_archive_via_socket(
                    url, OTA_ARCHIVE_PATH
                )
                if socket_ok and total > 0 and _OTA_DEBUG:
                    print(
                        "[OTAApp] Archive downloaded via socket, size: {} bytes".format(
                            total
                        )
                    )
                if (not socket_ok) and dl_err and _OTA_DEBUG:
                    print("[OTAApp] Socket download failed:", dl_err)
            if not socket_ok or total == 0:
                try:
                    import request

                    
                    headers = {
                        "User-Agent": "Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/120.0.0.0 Safari/537.36",
                        "Accept": "application/octet-stream,*/*",
                    }
                    resp = None
                    final_url = url
                    redirect_count = 0
                    max_redirects = 5
                    while redirect_count <= max_redirects:
                        resp = request.get(
                            final_url, decode=False, headers=headers, sizeof=4096
                        )
                        status = getattr(
                            resp, "status_code", getattr(resp, "status", 0)
                        )
                        status = int(status) if status is not None else 0
                        if status in (301, 302, 307, 308):
                            resp_headers = getattr(resp, "headers", None)
                            if isinstance(resp_headers, dict):
                                location = (
                                    resp_headers.get("Location")
                                    or resp_headers.get("location")
                                    or ""
                                ).strip()
                                if location:
                                    redirect_count += 1
                                    try:
                                        if getattr(resp, "close", None):
                                            resp.close()
                                    except Exception:
                                        pass
                                    if location.startswith(
                                        "http://"
                                    ) or location.startswith("https://"):
                                        final_url = location
                                        if _OTA_DEBUG:
                                            print(
                                                "[OTAApp] Redirect {} -> {}".format(
                                                    status, final_url
                                                )
                                            )
                                        continue
                        break
                    if resp is None:
                        raise Exception("No response")
                except Exception as e:
                    print("[OTAApp] Error during HTTP get:", e)
                    self._archive_fail(
                        cleared, "error", "HTTP: {}".format(str(e)), ota_fp=ota_fp
                    )
                    return
                if status != 200:
                    self._archive_fail(
                        cleared,
                        "error",
                        "Download {} failed".format(status),
                        ota_fp=ota_fp,
                    )
                    return
                try:
                    resp_headers = getattr(resp, "headers", None)
                    if isinstance(resp_headers, dict):
                        cl = resp_headers.get("Content-Length") or resp_headers.get(
                            "content-length"
                        )
                        if cl is not None:
                            content_length = int(str(cl).strip())
                except Exception:
                    content_length = None
                data, err = _get_http_body(resp)
                try:
                    del resp
                except Exception:
                    pass
                gc.collect()
                if err:
                    if "Read:" in err or "Response:" in err:
                        print("[OTAApp] Error getting body:", err)
                    self._archive_fail(cleared, "error", err, ota_fp=ota_fp)
                    return
                try:
                    uos.mkdir("/usr/ota_temp")
                except OSError:
                    pass
                total, err = _write_data_to_file(data, OTA_ARCHIVE_PATH)
                if err:
                    print("[OTAApp] Error writing archive:", err)
                    self._archive_fail(cleared, "error", err, ota_fp=ota_fp)
                    return
            if content_length is not None and int(total) != int(content_length):
                self._archive_fail(
                    cleared,
                    "error",
                    "Download incomplete (got {}, want {})".format(
                        total, content_length
                    ),
                    ota_fp=ota_fp,
                )
                return
            if total == 0:
                self._archive_fail(cleared, "error", "Download empty", ota_fp=ota_fp)
                return
            try:
                record_power_event(
                    "ota_download",
                    {"bytes": int(total), "ok": 1},
                    module="ota_app",
                )
            except Exception:
                pass
            if _OTA_DEBUG:
                print("[OTAApp] Archive downloaded, size: {} bytes".format(total))
            if total < MIN_ARCHIVE_SIZE:
                if _OTA_DEBUG:
                    print(
                        "[OTAApp] Download too small ({} bytes), likely error page; check URL".format(
                            total
                        )
                    )
                try:
                    if _OTA_DEBUG:
                        with open(OTA_ARCHIVE_PATH, "rb") as _d:
                            head = _d.read(80)
                        print("[OTAApp] First 80 bytes: {!r}".format(head))
                except Exception:
                    pass
                self._archive_fail(
                    cleared,
                    "error",
                    "Download too small ({} bytes)".format(total),
                    ota_fp=ota_fp,
                )
                return
            try:
                with open(OTA_ARCHIVE_PATH, "rb") as _f:
                    magic = _f.read(2)
                if len(magic) >= 2 and (magic[0] != 0x1F or magic[1] != 0x8B):
                    print(
                        "[OTAApp] Not gzip format (magic {!r}), check URL".format(magic)
                    )
                    self._archive_fail(
                        cleared, "error", "Not gzip format", ota_fp=ota_fp
                    )
                    return
            except Exception as e:
                if _OTA_DEBUG:
                    print("[OTAApp] Check gzip magic failed:", e)

            if expected_sha256:
                calc_sha256 = _calc_sha256_hex(OTA_ARCHIVE_PATH)
                if not calc_sha256:
                    self._archive_fail(
                        cleared, "error", "SHA256 not supported", ota_fp=ota_fp
                    )
                    return
                if calc_sha256 != expected_sha256:
                    self._archive_fail(
                        cleared,
                        "error",
                        "SHA256 mismatch (got {}, want {})".format(
                            calc_sha256[:16], expected_sha256[:16]
                        ),
                        ota_fp=ota_fp,
                    )
                    return

            
            try:
                n, extract_err = _ota_extract_tar_gz_inline(OTA_ARCHIVE_PATH, "/usr")
            except Exception as e:
                print("[OTAApp] Error during extract:", e)
                self._archive_fail(
                    cleared, "error", "Extract: {}".format(str(e)), ota_fp=ota_fp
                )
                return
            if _OTA_DEBUG:
                print("[OTAApp] Extracted {} files".format(n))
            if n == 0:
                if extract_err:
                    self._archive_fail(
                        cleared,
                        "error",
                        "Extract failed: {}".format(extract_err),
                        ota_fp=ota_fp,
                    )
                else:
                    self._archive_fail(
                        cleared, "error", "No files in archive", ota_fp=ota_fp
                    )
                return

            
            try:
                record_power_event(
                    "ota_extract",
                    {"ok": 1, "files": int(n)},
                    module="ota_app",
                )
            except Exception:
                pass
            self._report_status("ok", "Archive OK, reloading...")
            utime.sleep(2)
            global REQUEST_RELOAD_AFTER_OTA
            REQUEST_RELOAD_AFTER_OTA = True
            try:
                with open(OTA_RELOAD_PENDING_FILE, "w") as _pf:
                    _pf.write("1")
            except Exception:
                pass
            ok_flag[0] = True
            if ota_fp is not None:
                _write_last_ota_request_state(ota_fp, "ok")

        except Exception as e:
            print("[OTAApp] Archive OTA error:", e)
            try:
                record_power_event(
                    "ota_error",
                    {"stage": "upgrade", "err": str(type(e).__name__)},
                    module="ota_app",
                )
            except Exception:
                pass
            
            if cleared and rollback_service.has_rollback():
                try:
                    rollback_service.clean_failed_ota_artifacts()
                    rollback_service.do_rollback()
                    if _OTA_DEBUG:
                        print("[OTAApp] Rollback done after error")
                except Exception as e2:
                    print("[OTAApp] Rollback after archive error failed:", e2)
            if ota_fp is not None:
                _write_last_ota_request_state(ota_fp, "error")
            self._report_status("error", "Archive: {}".format(str(e)))
        finally:
            self._busy = False

    def _archive_fail(self, cleared, status, msg, ota_fp=None):
        """压缩包 OTA 失败：若需回滚则执行，并上报状态。调用后 caller 应 return。"""
        try:
            record_power_event(
                "ota_error",
                {"stage": "archive_fail", "status": status, "msg": str(msg)},
                module="ota_app",
            )
        except Exception:
            pass
        if cleared and rollback_service.has_rollback():
            try:
                rollback_service.clean_failed_ota_artifacts()
                rollback_service.do_rollback()
            except Exception as e:
                print("[OTAApp] Rollback in _archive_fail failed:", e)
        if ota_fp is not None:
            
            _write_last_ota_request_state(ota_fp, "error")
        self._report_status(status, msg)

    def _report_status(self, status, desc=""):
        """
        上报 OTA 状态到云端（与 ver/hb 一致：d 为对象，ts 在最外层最后）
        格式: {"t":"ota", "d":{"device_id","version","status","desc"}, "ts":...}
        """
        ts = rtc_unix_ts()
        payload = {
            "t": "ota",
            "d": {
                "device_id": get_device_id(),
                "version": APP_VERSION,
                "status": status,
                "desc": desc,
            },
        }
        payload["ts"] = ts
        if self.mqtt:
            self.mqtt.publish_telemetry(cbor_dumps(payload))
