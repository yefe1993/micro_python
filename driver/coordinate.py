"""
coordinate.py
-------------
坐标系转换算法模块

本模块提供了国内常用的三种坐标系之间的相互转换功能：
1. WGS84 (World Geodetic System 1984):
   - 国际通用标准，GPS/GNSS 模块直接输出的坐标通常为此标准。
2. GCJ02 (国测局 02 号标准，又称“火星坐标系”):
   - 中国国家测绘局制定的地理信息系统坐标系统。
   - 在中国大陆，所有的电子地图服务（如高德、腾讯、Google 中国）都必须使用此坐标系对 WGS84 进行加密偏移。
3. BD09 (百度坐标系):
   - 百度地图在 GCJ02 基础上再次加密生成的坐标系。

设计原则：
- 纯数学计算，无外部依赖。
- 精度满足一般民用定位需求（误差通常在米级）。
- 仅在中国境内（_out_of_china 判断）进行偏移，境外保持 WGS84。
"""

import math

# ---------------- 常量定义 ----------------

# PI 值
PI = 3.1415926535897932384626

# 克拉索夫斯基椭球参数 (Krasovsky 1940)
# GCJ02 坐标系基于此椭球模型进行计算
A = 6378245.0               # 长半轴 (Equatorial Radius), 单位：米
EE = 0.00669342162296594323 # 第一偏心率平方 (First Eccentricity Squared)


def _out_of_china(lat, lng):
    """
    判断坐标是否在中国境外
    
    规则：
    - 经度范围: 72.004°E ~ 137.8347°E
    - 纬度范围: 0.8293°N ~ 55.8271°N
    
    :param lat: 纬度
    :param lng: 经度
    :return: True=境外(不偏移), False=境内(需要偏移)
    """
    if lng < 72.004 or lng > 137.8347:
        return True
    if lat < 0.8293 or lat > 55.8271:
        return True
    return False


def _transform_lat(x, y):
    """
    计算纬度偏移量 (内部算法)
    基于经纬度差值，使用多项式和三角函数计算非线性偏移
    """
    ret = -100.0 + 2.0 * x + 3.0 * y + 0.2 * y * y + 0.1 * x * y + 0.2 * math.sqrt(abs(x))
    ret += (20.0 * math.sin(6.0 * x * PI) + 20.0 * math.sin(2.0 * x * PI)) * 2.0 / 3.0
    ret += (20.0 * math.sin(y * PI) + 40.0 * math.sin(y / 3.0 * PI)) * 2.0 / 3.0
    ret += (160.0 * math.sin(y / 12.0 * PI) + 320 * math.sin(y * PI / 30.0)) * 2.0 / 3.0
    return ret


def _transform_lng(x, y):
    """
    计算经度偏移量 (内部算法)
    基于经纬度差值，使用多项式和三角函数计算非线性偏移
    """
    ret = 300.0 + x + 2.0 * y + 0.1 * x * x + 0.1 * x * y + 0.1 * math.sqrt(abs(x))
    ret += (20.0 * math.sin(6.0 * x * PI) + 20.0 * math.sin(2.0 * x * PI)) * 2.0 / 3.0
    ret += (20.0 * math.sin(x * PI) + 40.0 * math.sin(x / 3.0 * PI)) * 2.0 / 3.0
    ret += (150.0 * math.sin(x / 12.0 * PI) + 300.0 * math.sin(x / 30.0 * PI)) * 2.0 / 3.0
    return ret


def wgs84_to_gcj02(lat, lng):
    """
    WGS84 坐标 转 GCJ02 坐标
    
    应用场景：
    - 将 GPS 模块读取的原始坐标显示在高德/腾讯地图上
    
    :param lat: WGS84 纬度
    :param lng: WGS84 经度
    :return: (GCJ02 纬度, GCJ02 经度)
    """
    if _out_of_china(lat, lng):
        return lat, lng

    dlat = _transform_lat(lng - 105.0, lat - 35.0)
    dlng = _transform_lng(lng - 105.0, lat - 35.0)
    
    radlat = lat / 180.0 * PI
    magic = math.sin(radlat)
    magic = 1 - EE * magic * magic
    sqrtmagic = math.sqrt(magic)

    dlat = (dlat * 180.0) / ((A * (1 - EE)) / (magic * sqrtmagic) * PI)
    dlng = (dlng * 180.0) / (A / sqrtmagic * math.cos(radlat) * PI)

    mg_lat = lat + dlat
    mg_lng = lng + dlng

    return mg_lat, mg_lng


def gcj02_to_wgs84(lat, lng):
    """
    GCJ02 坐标 转 WGS84 坐标
    
    注意：
    - GCJ02 是非线性加密，理论上无法精确还原。
    - 这里使用二分逼近法或简单的反向偏移（lat * 2 - g_lat）进行近似还原。
    - 当前实现采用的是简单粗略的还原算法，误差相对较大（可能在几米到十几米）。
    
    :param lat: GCJ02 纬度
    :param lng: GCJ02 经度
    :return: (WGS84 纬度, WGS84 经度)
    """
    if _out_of_china(lat, lng):
        return lat, lng

    g_lat, g_lng = wgs84_to_gcj02(lat, lng)
    return lat * 2 - g_lat, lng * 2 - g_lng


def gcj02_to_bd09(lat, lng):
    """
    GCJ02 坐标 转 BD09 坐标
    
    应用场景：
    - 将高德/腾讯地图的坐标显示在百度地图上
    
    算法：
    - 在 GCJ02 基础上增加一个极坐标形式的非线性偏移
    
    :param lat: GCJ02 纬度
    :param lng: GCJ02 经度
    :return: (BD09 纬度, BD09 经度)
    """
    z = math.sqrt(lng * lng + lat * lat) + 0.00002 * math.sin(lat * PI)
    theta = math.atan2(lat, lng) + 0.000003 * math.cos(lng * PI)
    bd_lng = z * math.cos(theta) + 0.0065
    bd_lat = z * math.sin(theta) + 0.006
    return bd_lat, bd_lng


def bd09_to_gcj02(lat, lng):
    """
    BD09 坐标 转 GCJ02 坐标
    
    应用场景：
    - 将百度地图的坐标转换为通用的 GCJ02，以便再次转换为 WGS84 或在高德地图使用
    
    :param lat: BD09 纬度
    :param lng: BD09 经度
    :return: (GCJ02 纬度, GCJ02 经度)
    """
    x = lng - 0.0065
    y = lat - 0.006
    z = math.sqrt(x * x + y * y) - 0.00002 * math.sin(y * PI)
    theta = math.atan2(y, x) - 0.000003 * math.cos(x * PI)
    gg_lng = z * math.cos(theta)
    gg_lat = z * math.sin(theta)
    return gg_lat, gg_lng
