"""
设备身份标识
提供全局唯一的设备 ID，用于 MQTT 主题、上报与云端识别
"""

import uos


_device_id = None


def get_device_id():
    """
    获取本设备唯一识别码（一机一码）
    优先使用 IMEI，不可用时回退到 SN 或默认值
    :return: str，用于 MQTT client_id、主题及上报
    """
    global _device_id
    if _device_id is not None:
        return _device_id

    try:
        import modem

        imei = modem.getDevImei()
        if imei is not None and imei != -1:
            s = str(imei).strip()
            if len(s) > 5:
                _device_id = s
                return _device_id
    except Exception:
        pass

    try:
        import modem

        sn = modem.getDevSN()
        if sn is not None and sn != -1:
            s = str(sn).strip()
            if len(s) > 0:
                _device_id = "SN_" + s
                return _device_id
    except Exception:
        pass

    try:
        uname = uos.uname()
        machine = uname[4] if len(uname) > 4 else "unknown"
        _device_id = "ID_" + machine.replace("=", "_").replace(" ", "_")
        return _device_id
    except Exception:
        pass

    _device_id = "DEV_unknown"
    return _device_id
