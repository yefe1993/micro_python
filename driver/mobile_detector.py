"""兼容旧导入路径；实现见 driver.qma6100p 与 service.mobile_detector。"""
from driver.qma6100p import I2cUser, QMA6100P
from service.mobile_detector import (
    DEFAULT_ANYMOTION_DUR_TIMES,
    DEFAULT_ANYMOTION_THRESHOLD_MG,
    MobileDetector,
)
