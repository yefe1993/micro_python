import uos
import ujson
import utime
import uzlib


ROLLBACK_DIR = "/usr/rollback"
META_FILE = ROLLBACK_DIR + "/rollback_meta.json"

OTA_BACKUP_ARCHIVE = "/usr/ota_backup/previous.tar.gz"

OTA_TEMP_DIR = "/usr/ota_temp"

ROLLBACK_ARCHIVE = ROLLBACK_DIR + "/backup.tar"

_ROLLBACK_DEBUG = False


def _mkdirs(dir_path):
    """
    简单递归创建目录，忽略已存在的目录。
    """
    parts = dir_path.strip("/").split("/")
    cur = ""
    for p in parts:
        cur += "/" + p
        try:
            uos.mkdir(cur)
        except OSError:
            
            pass


def _make_tar_header(name_ascii, size):
    """生成 512 字节的 tar 块头，name 为相对路径如 app/main.py，size 为文件字节数。用拼接 bytes 避免 bytearray 切片赋值在部分固件上不支持。"""
    name = name_ascii.encode("utf-8")[:100]
    name_part = name + b"\x00" * (100 - len(name))  
    size_oct = ("%011o" % int(size))[:11].encode("ascii")
    if len(size_oct) < 12:
        size_part = size_oct + b"\x00" * (12 - len(size_oct))
    else:
        size_part = size_oct[:12]
    
    header = name_part + b"\x00" * 24 + size_part + b"\x00" * 20 + b"0" + b"\x00" * 355
    return header


def _create_tar_from_files(files, output_path):
    """
    将指定文件列表打成未压缩的 .tar 包，写入 output_path。
    设备端 uzlib 仅支持解压不支持压缩，故用 tar 不压缩，仍为单文件节省空间。
    :param files: [{"file_name": "/usr/app/main.py"}, ...]
    :return: True 成功，否则 False
    """
    if not files:
        return False
    _mkdirs(ROLLBACK_DIR)
    try:
        with open(output_path, "wb") as f_out:
            for item in files:
                if not isinstance(item, dict):
                    continue
                path = item.get("file_name")
                if (
                    not path
                    or not isinstance(path, str)
                    or not path.startswith("/usr/")
                ):
                    continue
                rel = path[len("/usr/") :].lstrip("/")
                if not rel:
                    continue
                try:
                    with open(path, "rb") as f_in:
                        content = f_in.read()
                except OSError:
                    continue
                size = len(content)
                header = _make_tar_header(rel, size)
                f_out.write(header)
                f_out.write(content)
                pad = (512 - (size % 512)) % 512
                if pad:
                    f_out.write(b"\x00" * pad)
        return True
    except OSError as e:
        errno = e.args[0] if e.args else None
        if errno == 28:
            print(
                "[Rollback] Create tar failed: errno 28 (ENOSPC), no space on device; free /usr and retry"
            )
        else:
            print("[Rollback] Create tar failed:", e)
        return False
    except Exception as e:
        print("[Rollback] Create tar failed:", e)
        return False


def _copy_file(src, dst):
    """
    以二进制方式复制文件，若源文件不存在则忽略。
    """
    try:
        fsrc = open(src, "rb")
    except OSError:
        return False

    dir_path = dst.rsplit("/", 1)[0]
    _mkdirs(dir_path)

    try:
        fdst = open(dst, "wb")
    except OSError:
        fsrc.close()
        return False

    try:
        while True:
            chunk = fsrc.read(512)
            if not chunk:
                break
            fdst.write(chunk)
    finally:
        fsrc.close()
        fdst.close()

    return True


def prepare_backup(files):
    """
    在 APP OTA 前备份即将被替换的关键文件：打成单文件 .tar 包，节省空间；回滚时再解压。
    :param files: 形如 [{"file_name": "/usr/app/main.py"}, ...]
    """
    if not files:
        return
    if not _create_tar_from_files(files, ROLLBACK_ARCHIVE):
        return
    meta = {"ts": utime.time(), "type": "archive", "path": ROLLBACK_ARCHIVE}
    try:
        f = open(META_FILE, "w")
        try:
            f.write(ujson.dumps(meta))
        finally:
            f.close()
        if _ROLLBACK_DEBUG:
            print("[Rollback] Backup prepared as archive ({} files)".format(len(files)))
    except Exception as e:
        print("[Rollback] Failed to write meta:", e)


def prepare_backup_archive(archive_path):
    """
    压缩包 OTA 前：若存在上一版本的 .tar.gz 压缩包，直接登记为回滚源，无需再打 backup.tar，省空间。
    :param archive_path: 上一版本压缩包路径，如 /usr/ota_backup/previous.tar.gz
    """
    try:
        uos.stat(archive_path)
    except OSError:
        return False
    _mkdirs(ROLLBACK_DIR)
    meta = {"ts": utime.time(), "type": "archive", "path": archive_path}
    try:
        f = open(META_FILE, "w")
        try:
            f.write(ujson.dumps(meta))
        finally:
            f.close()
        if _ROLLBACK_DEBUG:
            print("[Rollback] Backup set to archive: {}".format(archive_path))
        return True
    except Exception as e:
        print("[Rollback] Failed to write archive meta:", e)
        return False


def clear_app_files(files):
    """
    删除指定路径的文件（用于 OTA 前清空待覆盖的代码）。
    :param files: 形如 [{"file_name": "/usr/app/main.py"}, ...]，与 prepare_backup 格式一致
    :return: 成功删除的文件数量
    """
    if not files:
        return 0
    removed = 0
    for item in files:
        if not isinstance(item, dict):
            continue
        path = item.get("file_name")
        if not path or not isinstance(path, str) or not path.startswith("/usr/"):
            continue
        try:
            uos.remove(path)
            removed += 1
        except OSError:
            pass
    if removed and _ROLLBACK_DEBUG:
        print("[Rollback] Cleared {} file(s) for OTA".format(removed))
    return removed


def _rollback_parse_tar_size(size_str):
    """解析 tar 头中的 size 八进制串，回滚时解包用，不依赖 decompress_util。"""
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


def _rollback_mkdir_for_file(file_path):
    """确保目标文件所在目录存在。"""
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


def _rollback_extract_tar_from_bytes(tar_data, dest_dir):
    """从 tar 裸数据解包到 dest_dir，不依赖 decompress_util（回滚时该模块可能已被删）。路径与 ota_app 一致：兼容 ./、usr/ 前缀。"""
    dest_dir = dest_dir.rstrip("/")
    count = 0
    pos = 0
    data_len = len(tar_data)
    block = 512
    while pos + block <= data_len:
        buf = tar_data[pos : pos + block]
        pos += block
        name = buf[0:100].split(b"\x00")[0].decode("utf-8", "ignore").strip()
        if not name:
            continue
        
        if name.startswith("./"):
            name = name[2:]
        if name.lower().startswith("usr/"):
            name = name[4:]
        if not name:
            continue
        size_str = buf[124:136].decode("ascii", "ignore").strip()
        size = _rollback_parse_tar_size(size_str)
        typeflag = buf[156:157]
        if typeflag in (b"0", b"\x00") and size > 0 and not name.endswith("/"):
            out_path = dest_dir + "/" + name
            _rollback_mkdir_for_file(out_path)
            if pos + size <= data_len:
                with open(out_path, "wb") as f_out:
                    f_out.write(tar_data[pos : pos + size])
            count += 1
            pos += size
            pad = (block - (size % block)) % block
            pos += pad
        elif size > 0:
            pos += size
            pad = (block - (size % block)) % block
            pos += pad
    return count


def _rollback_extract_archive(archive_path, dest_dir):
    """解压 .tar 或 .tar.gz 到 dest_dir。tar.gz 先尝试流式 DecompIO，避免一次性 decompress 报 -3。"""
    tar_data = None
    if archive_path.endswith(".tar.gz"):
        
        try:
            with open(archive_path, "rb") as f:
                dec = uzlib.DecompIO(f, 31)
                chunks = []
                n = 4096
                while True:
                    b = dec.read(n)
                    if not b:
                        break
                    chunks.append(b)
                tar_data = b"".join(chunks)
        except Exception:
            pass
        
        if not tar_data:
            try:
                with open(archive_path, "rb") as f:
                    raw = f.read()
            except Exception as e:
                print("[Rollback] Cannot read archive {}: {}".format(archive_path, e))
                return 0
            if not raw:
                print("[Rollback] Archive empty or missing: {}".format(archive_path))
                return 0
            try:
                tar_data = uzlib.decompress(raw, 31)
            except Exception as e:
                print("[Rollback] Decompress failed (not gzip?): {}".format(e))
                return 0
    else:
        try:
            with open(archive_path, "rb") as f:
                tar_data = f.read()
        except Exception as e:
            print("[Rollback] Cannot read archive {}: {}".format(archive_path, e))
            return 0
        if not tar_data:
            return 0
    return _rollback_extract_tar_from_bytes(tar_data, dest_dir)


def has_rollback():
    """
    是否存在待回滚的备份元数据。
    """
    try:
        uos.stat(META_FILE)
        return True
    except OSError:
        return False


def do_rollback():
    """
    执行回滚：若 meta 为 type=archive 则解压上一版本压缩包到 /usr；否则按 files 列表逐文件恢复。
    """
    try:
        f = open(META_FILE, "r")
        try:
            meta = ujson.loads(f.read() or "{}")
        finally:
            f.close()
    except Exception as e:
        print("[Rollback] Failed to read meta:", e)
        return False

    if meta.get("type") == "archive":
        path = meta.get("path")
        if not path:
            print("[Rollback] Archive path missing")
            return False
        try:
            n = _rollback_extract_archive(path, "/usr")
            if _ROLLBACK_DEBUG:
                print("[Rollback] Restored from archive ({} files)".format(n))
            if n > 0:
                _clear_rollback_after_restore()
                return True
            print(
                "[Rollback] No files extracted from archive (check {} exists and is valid tar.gz)".format(
                    path
                )
            )
            return False
        except Exception as e:
            print("[Rollback] Archive rollback error:", e)
            return False

    files = meta.get("files") or []
    if not files:
        print("[Rollback] No files in meta")
        return False

    ok = True
    for item in files:
        src = item.get("src")
        bak = item.get("bak")
        if not src or not bak:
            continue
        if not _copy_file(bak, src):
            ok = False
            print("[Rollback] Copy back failed: {} <- {}".format(src, bak))

    if ok:
        if _ROLLBACK_DEBUG:
            print("[Rollback] Files restored from backup")
        _clear_rollback_after_restore()
    return ok


def _clear_rollback_after_restore():
    """回滚成功后立即删除备份文件与元数据（backup.tar 或本次使用的 previous.tar.gz 引用）；备份仅用于本次 OTA 失败恢复，用后即删。"""
    try:
        uos.remove(META_FILE)
    except OSError:
        pass
    _clear_dir_contents(ROLLBACK_DIR)
    if _ROLLBACK_DEBUG:
        print("[Rollback] Backup cleared after restore")


def _clear_dir_contents(dir_path):
    """递归删除目录下所有文件和子目录，不删除 dir_path 本身。"""
    try:
        for name in uos.listdir(dir_path):
            p = dir_path.rstrip("/") + "/" + name
            try:
                uos.remove(p)
            except OSError:
                _clear_dir_contents(p)
                try:
                    uos.rmdir(p)
                except OSError:
                    pass
    except OSError:
        pass


def clear_rollback_for_new_ota():
    """
    OTA 开始前调用：清空 /usr/rollback 与元数据，腾出空间，避免 errno 28（ENOSPC）。
    """
    try:
        uos.remove(META_FILE)
    except OSError:
        pass
    _clear_dir_contents(ROLLBACK_DIR)
    if _ROLLBACK_DEBUG:
        print("[Rollback] Cleared for new OTA")



_ROLLBACK_SAFE_FILES = (
    "/usr/main.py",
    "/usr/boot.py",
    "/usr/service/__init__.py",
    "/usr/service/rollback_service.py",
)


def clear_all_code_except_backup():
    """
    OTA 前调用：除备份文件（previous.tar.gz）及断电恢复所需最小文件外，删除 /usr 下所有代码与临时文件。
    会清空：/usr/app、/usr/driver、/usr/rollback、/usr/ota_temp，以及 self_test.py、docs、tools；
    保留：/usr/ota_backup/previous.tar.gz、/usr/boot.py、/usr/service/__init__.py、/usr/service/rollback_service.py（断电后上电可执行回滚）。
    """
    try:
        uos.remove(META_FILE)
    except OSError:
        pass
    for dir_path in (
        ROLLBACK_DIR,
        OTA_TEMP_DIR,
        "/usr/app",
        "/usr/driver",
        "/usr/docs",
        "/usr/tools",
    ):
        try:
            _clear_dir_contents(dir_path)
        except OSError:
            pass
    
    try:
        for name in uos.listdir("/usr/service"):
            p = "/usr/service/" + name
            if p in _ROLLBACK_SAFE_FILES:
                continue
            try:
                uos.remove(p)
            except OSError:
                _clear_dir_contents(p)
                try:
                    uos.rmdir(p)
                except OSError:
                    pass
    except OSError:
        pass
    for f in ("/usr/self_test.py",):
        try:
            uos.remove(f)
        except OSError:
            pass
    
    
    try:
        for name in uos.listdir("/usr/ota_backup"):
            if name != "previous.tar.gz":
                try:
                    uos.remove("/usr/ota_backup/" + name)
                except OSError:
                    pass
    except OSError:
        pass
    if _ROLLBACK_DEBUG:
        print(
            "[Rollback] All code cleared except ota_backup/previous.tar.gz and rollback-safe files"
        )


def delete_backup_after_success():
    """
    每次启动时调用（main.py）：删除 /usr/rollback 下的回滚备份文件，释放空间。
    备份仅在「执行 OTA 时」临时创建（用于本次升级失败则恢复），不长期保留；启动后即删。
    与 clear_rollback() 配合：clear_rollback 删元数据，本函数删实际备份文件。
    """
    _clear_dir_contents(ROLLBACK_DIR)
    if _ROLLBACK_DEBUG:
        print("[Rollback] Backup files deleted after OTA success")


def clean_failed_ota_artifacts():
    """
    OTA 失败/启动时调用：清空 /usr/ota_temp 下所有文件并尝试删除空目录，释放 Flash。
    """
    try:
        _clear_dir_contents(OTA_TEMP_DIR)
        try:
            uos.rmdir(OTA_TEMP_DIR)
        except OSError:
            pass
        if _ROLLBACK_DEBUG:
            print("[Rollback] Failed OTA artifacts cleaned")
    except Exception as e:
        print("[Rollback] Clean failed OTA artifacts error:", e)


def clear_rollback():
    """
    清除回滚标记（在新版本确认稳定后调用）。
    """
    try:
        uos.remove(META_FILE)
        if _ROLLBACK_DEBUG:
            print("[Rollback] Meta cleared")
    except OSError:
        
        pass
