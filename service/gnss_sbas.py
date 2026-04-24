"""
SBAS / QZSS 与 GGA 定位质量（与星基增强相关的独立逻辑）。

说明：
- 接收机侧通过中科 CASIC 私有语句 PCAS15 打开 SBAS 与 QZSS；具体 bitmask 以模块《编程指南》为准。
- 应用层不解析 SBAS 电文内容；是否处于「差分/SBAS 类」定位以 NMEA GGA 质量字段为判据（接收机输出为准）。
"""
import utime

# NMEA 0183 GGA 定位质量（第 6 字段）
GGA_Q_INVALID = 0
GGA_Q_GPS = 1
GGA_Q_DGPS = 2  # 常见含 SBAS/WAAS/MSK 等差分校正（依接收机定义）
GGA_Q_PPS = 3
GGA_Q_RTK_FIXED = 4
GGA_Q_RTK_FLOAT = 5
GGA_Q_ESTIMATED = 6
GGA_Q_MANUAL = 7
GGA_Q_SIMULATION = 8
# 本批 NMEA 中未出现有效 GGA 或未解析到质量
GGA_Q_UNKNOWN = -1

GGA_PREFIXES = ("$GNGGA", "$GPGGA", "$BDGGA", "$GLGGA", "$GAGGA")

# 默认 PCAS15 示例（中科协议 V4.2 类示例，与 gnss 历史配置一致）
DEFAULT_PCAS15_SBAS_BODY = "PCAS15,4,FFFF"
DEFAULT_PCAS15_QZSS_BODY = "PCAS15,5,1F"


def _strip_nmea_checksum_segment(line):
    if not line:
        return line
    star = line.find("*")
    if star >= 0:
        return line[:star]
    return line


def _split_nmea_lines(raw):
    if not raw:
        return []
    out = []
    for line in raw.split("\n"):
        line = line.strip()
        if line.endswith("\r"):
            line = line[:-1]
        if line:
            out.append(line)
    return out


def parse_gga_fix_quality(line):
    """
    从单行 GGA 解析定位质量（第 6 字段，从 0 起为 parts[6]）。
    :return: 0~8 或 None（非 GGA / 字段缺失）
    """
    if not line or not line.startswith("$"):
        return None
    line = _strip_nmea_checksum_segment(line.strip())
    for pfx in GGA_PREFIXES:
        if line.startswith(pfx):
            parts = line.split(",")
            if len(parts) < 8:
                return None
            try:
                q = int(parts[6]) if parts[6] else 0
            except (ValueError, TypeError):
                return None
            if q < 0:
                return None
            return q
    return None


def aggregate_gga_fix_quality_from_nmea(raw):
    """
    从一段原始 NMEA 文本中扫描所有 GGA，取「有效定位」下的最高质量（>=1 的最大值）。
    用于同一缓冲内同时含 RMC 与 GGA 时，为定位点附带质量/SBAS 判据。
    """
    best = GGA_Q_UNKNOWN
    for line in _split_nmea_lines(raw):
        q = parse_gga_fix_quality(line)
        if q is not None and q >= GGA_Q_GPS:
            if best == GGA_Q_UNKNOWN or q > best:
                best = q
    return best


def is_nmea_dgps_like(quality):
    """是否为 NMEA 意义上的差分增强（含常见 SBAS 修正表示）。"""
    return quality == GGA_Q_DGPS


def is_nmea_differential_or_better(quality):
    """差分、RTK 等相对单点自主定位更强的模式。"""
    if quality is None or quality == GGA_Q_UNKNOWN:
        return False
    return quality >= GGA_Q_DGPS


def apply_pcas15_sbas_qzss(
    dev,
    log,
    *,
    enable_sbas=True,
    enable_qzss=True,
    sbas_body=DEFAULT_PCAS15_SBAS_BODY,
    qzss_body=DEFAULT_PCAS15_QZSS_BODY,
    pause_ms=120,
):
    """
    向 GNSS 设备写入 PCAS15，打开 SBAS 与/或 QZSS。
    :param dev: 需具备 write(bytes) 与 nmea(str) 方法（如 ATGM336H）
    :param log: 具备 info(str)、warn(str) 的对象；可为 None
    """
    seq = []
    if enable_sbas:
        seq.append((sbas_body, "SBAS"))
    if enable_qzss:
        seq.append((qzss_body, "QZSS"))
    for body, tag in seq:
        try:
            dev.write(dev.nmea(body))
            if log:
                log.info("PCAS15 {}: {}".format(tag, body))
            utime.sleep_ms(int(pause_ms))
        except Exception as e:
            if log:
                log.warn("PCAS15 {} failed: {}".format(tag, e))


class SbasModule(object):
    """
    SBAS/QZSS 策略：是否下发 PCAS15、语句体、以及从 NMEA 提取 GGA 质量供业务使用。
    """

    def __init__(
        self,
        enabled=True,
        sbas_enabled=True,
        qzss_enabled=True,
        sbas_body=DEFAULT_PCAS15_SBAS_BODY,
        qzss_body=DEFAULT_PCAS15_QZSS_BODY,
        pause_ms=120,
    ):
        self.enabled = bool(enabled)
        self.sbas_enabled = bool(sbas_enabled)
        self.qzss_enabled = bool(qzss_enabled)
        self.sbas_body = sbas_body
        self.qzss_body = qzss_body
        self.pause_ms = int(pause_ms)

    def apply_to_device(self, dev, log):
        if not self.enabled:
            return
        apply_pcas15_sbas_qzss(
            dev,
            log,
            enable_sbas=self.sbas_enabled,
            enable_qzss=self.qzss_enabled,
            sbas_body=self.sbas_body,
            qzss_body=self.qzss_body,
            pause_ms=self.pause_ms,
        )

    @staticmethod
    def fix_quality_from_nmea(raw):
        return aggregate_gga_fix_quality_from_nmea(raw)
