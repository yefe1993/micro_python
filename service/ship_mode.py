"""
出厂物流沉睡（与「云端已注册」/usr/.registered_flag 是两回事）。

做什么用
产线封装前在模组 /usr 里放一个标志文件（见 SHIP_FLAG_PATH）。
应用启动时若发现该文件存在：不再跑后面的 MQTT、定位等大流程，尽量省电、也几乎不联网。
用户第一次将磁吸座 CN3 接到充电器（WAKEUP0 为低，见 driver/battery.py）后，由 main.py
读到 getChargingStatus=True → 删掉标志文件 → machine.reset() 冷重启，之后整机和正常出货机器一样跑。

和硬件的关系
充电/激活判定走 BasicEventService → BatteryManager.is_charging()（WAKEUP0 + 内部上拉，低电平为充电中），
与 CN3 检测脚一致；深睡场景下 WAKEUP0 还可作唤醒源（以模组 BSP/手册为准）。

低功耗等待（main 内）
等待激活时开启 pm.autosleep(1)、暂停电池 30s 采样定时器，并为 WAKEUP0 注册边沿回调（仅置位），
主线程轮询 getChargingStatus 后清标志并 machine.reset()。此为 QuecPython 推荐的「空闲自动休眠」路径，
底电流仍受蜂窝射频、USB、唤醒锁等影响，未必达到手册极限 µA；若要再降需 CFUN、关外设等（另做专题）。

产线怎么设沉睡
在设备 /usr 目录创建空文件即可，例如文件名与 SHIP_FLAG_PATH 一致（内容可为空或写 1）。

产线怎么取消沉睡（调试用）
删掉 SHIP_FLAG_PATH 对应文件即可；不必改代码。
"""
import uos

# 只要「这个路径的文件存在」就视为出厂沉睡；删掉文件 = 已激活
SHIP_FLAG_PATH = "/usr/.ship_mode"


def is_ship_sleep():
    """
    判断当前是否为出厂物流沉睡态。
    返回 True：/usr/.ship_mode 存在，main 里会卡住不跑正常业务。
    返回 False：文件不存在，一切按老逻辑走。
    """
    try:
        uos.stat(SHIP_FLAG_PATH)
        return True
    except Exception:
        return False


def clear_ship_sleep():
    """
    删除出厂沉睡标志文件，表示「用户已通过磁吸充电等方式完成激活」。
    返回 True：删除成功，或文件本来就不存在（也算成功）。
    返回 False：文件还在且删不掉（例如只读文件系统），此时 main 会打日志并继续启动，避免变砖。
    """
    try:
        uos.remove(SHIP_FLAG_PATH)
        return True
    except Exception:
        try:
            uos.stat(SHIP_FLAG_PATH)
            return False
        except Exception:
            return True
