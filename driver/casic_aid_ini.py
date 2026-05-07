"""
CASIC CSIP 二进制辅助注入：AID-INI（Class 0x0B, ID 0x01）。

依据《CASIC 多模卫星导航接收机协议规范》V4.x 2.14.1 AID-INI：
- 同一 UART 需在 CFG-PRT 中使能二进制输入（出厂默认多同时支持 NMEA 与 CSIP）。
- 载荷 56 字节：LLA 或 ECEF + GPS 周内时/周数 + 精度估计等；本模块仅封装 LLA 注入。

ATGM336H-7N 与手册中 NMEA $PCASxx 同属中科协议栈，一般支持本帧。
"""
import struct
import utime

# Unix(UTC) 1980-01-06 00:00:00 — GPS 历元（与 POSIX 秒对齐，闰秒在转换中近似）
_GPS_EPOCH_UNIX = 315964800

# GPS 时相对 UTC 的累计闰秒（约每几年变一次；星历辅助对秒级误差不敏感，需长期维护时可更新）
# 参考 IERS；2024–2026 区间多为 18
_GPS_UTC_LEAP_SECONDS = 18

AID_CLASS = 0x0B
AID_INI_ID = 0x01

FLAG_POS = 0x01
FLAG_TIME = 0x02
FLAG_LLA = 0x20
FLAG_HGT_INVALID = 0x40


def _csip_checksum(cls, mid, payload):
    ln = len(payload)
    ck = ((mid & 0xFF) << 24) | ((cls & 0xFF) << 16) | (ln & 0xFFFF)
    n = ln // 4
    for i in range(n):
        w = struct.unpack_from("<I", payload, i * 4)[0]
        ck = (ck + w) & 0xFFFFFFFF
    return struct.pack("<I", ck)


def csip_frame(cls, mid, payload):
    if len(payload) % 4 != 0:
        raise ValueError("CSIP payload length must be multiple of 4")
    return (
        b"\xBA\xCE"
        + struct.pack("<H", len(payload))
        + bytes([cls & 0xFF, mid & 0xFF])
        + payload
        + _csip_checksum(cls, mid, payload)
    )


def unix_utc_to_gps_week_tow(unix_s, leap_s=None):
    """
    将 POSIX UTC 秒近似转为 GPS 周号与周内秒（连续 GPST，含 leap_s 修正）。
    :return: (week:int, tow:float)
    """
    if leap_s is None:
        leap_s = _GPS_UTC_LEAP_SECONDS
    try:
        u = int(unix_s)
    except (TypeError, ValueError):
        return (0, 0.0)
    gpst = float(u - _GPS_EPOCH_UNIX + int(leap_s))
    if gpst < 0:
        gpst = 0.0
    w = int(gpst // 604800)
    tow = gpst - (w * 604800)
    return (w, tow)


def build_aid_ini_payload_lla(
    lat_deg,
    lon_deg,
    alt_m,
    tow_s,
    week,
    *,
    time_source=0,
    freq_bias=0.0,
    p_acc_m2=10000.0,
    t_acc_s2=100.0,
    f_acc=0.0,
    flags=0x23,
):
    """
    构造 56 字节 AID-INI 载荷（经纬度为度，高度米；tow 周内秒，week GPS 周）。
    flags：见协议备注[1]；常用 LLA+位置+时间：FLAG_POS|FLAG_TIME|FLAG_LLA (=0x23)。
    """
    res = 0
    return struct.pack(
        "<4d4fIHBB",
        float(lat_deg),
        float(lon_deg),
        float(alt_m),
        float(tow_s),
        float(freq_bias),
        float(p_acc_m2),
        float(t_acc_s2),
        float(f_acc),
        res & 0xFFFFFFFF,
        int(week) & 0xFFFF,
        int(time_source) & 0xFF,
        int(flags) & 0xFF,
    )


def send_aid_ini_frame(dev, payload_bytes):
    """经 UART 发送完整 CSIP 帧；dev 需有 write(bytes/str)。"""
    pkt = csip_frame(AID_CLASS, AID_INI_ID, payload_bytes)
    dev.write(pkt)


def inject_aid_from_context(
    dev,
    *,
    unix_utc_s=None,
    lat_deg=None,
    lon_deg=None,
    alt_m=0.0,
    has_alt=False,
    max_fix_age_s=24 * 3600,
    fix_age_s=None,
    hdop=None,
    log=None,
):
    """
    根据当前上下文组帧并发送 AID-INI（可仅时间、仅位置或两者）。
    - unix_utc_s：已校准的 UTC Unix 秒；None 表示不注入时间。
    - lat_deg/lon_deg：上次有效位置；None 表示不注入位置。
    - fix_age_s：上次定位相对现在的秒数；超过 max_fix_age_s 则丢弃位置分量。
    """
    def _w(msg):
        if log is not None:
            try:
                log.warn(msg)
            except Exception:
                pass

    use_pos = (
        lat_deg is not None
        and lon_deg is not None
        and fix_age_s is not None
        and int(fix_age_s) >= 0
        and int(fix_age_s) <= int(max_fix_age_s)
    )
    use_time = unix_utc_s is not None

    if not use_pos and not use_time:
        return False

    flags = 0
    if use_pos:
        flags |= FLAG_POS | FLAG_LLA
        if not has_alt:
            flags |= FLAG_HGT_INVALID
    if use_time:
        flags |= FLAG_TIME

    wn, tow = (0, 0.0)
    if use_time:
        wn, tow = unix_utc_to_gps_week_tow(unix_utc_s)

    if use_pos:
        lat_v = float(lat_deg)
        lon_v = float(lon_deg)
        alt_v = float(alt_m) if has_alt else 0.0
    else:
        lat_v = 0.0
        lon_v = 0.0
        alt_v = 0.0

    # 位置方差 m^2（协议为 3D 估计方差）：有 HDOP 时粗略折算，否则保守 1e4
    p_acc = 10000.0 if use_pos else 1.0e6
    if use_pos and hdop is not None:
        try:
            h = float(hdop)
            if h > 0:
                sigma = 2.5 * h
                p_acc = max(100.0, (sigma * sigma) * 3.0)
        except Exception:
            pass

    try:
        payload = build_aid_ini_payload_lla(
            lat_v,
            lon_v,
            alt_v,
            tow,
            wn,
            time_source=0,
            freq_bias=0.0,
            p_acc_m2=p_acc,
            t_acc_s2=100.0 if use_time else 1.0e6,
            f_acc=0.0,
            flags=flags,
        )
        send_aid_ini_frame(dev, payload)
        utime.sleep_ms(50)
        return True
    except Exception as e:
        _w("casic_aid_ini inject: {}".format(e))
        return False
