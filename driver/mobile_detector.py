import utime
from machine import I2C, ExtInt, Pin

from usr.utils.logger import log_debug, log_info, log_warn, log_error


class _LogShim:
    """把驱动层的 log 输出统一转发到 utils/logger.py，受 LOG_LEVEL 控制。"""

    def __init__(self, name):
        self._name = name

    def debug(self, *args):
        log_debug("{}:".format(self._name), *args)

    def info(self, *args):
        log_info("{}:".format(self._name), *args)

    def warn(self, *args):
        log_warn("{}:".format(self._name), *args)

    def error(self, *args):
        log_error("{}:".format(self._name), *args)


class I2cUser(object):
    def __init__(self, i2c_addre: int, i2cN=I2C.I2C0, group=None):
        self.i2c_addre = i2c_addre
        if group is not None:
            self.dev = I2C(i2cN, I2C.FAST_MODE, group=group)
        else:
            self.dev = I2C(i2cN, I2C.FAST_MODE)

    def write(self, reg_addr, data):
        re = self.dev.write(
            self.i2c_addre, bytearray([reg_addr]), 1, bytearray([data]), 1
        )
        return re

    def read(self, reg_addr, length):
        r_data = [0x00 for i in range(length)]
        r_data = bytearray(r_data)
        ret = self.dev.read(self.i2c_addre, bytearray([reg_addr]), 1, r_data, length, 0)
        if ret == -1:
            return []
        else:
            return list(r_data)


class QMA6100P(I2cUser):
    """QMA6100P 三轴加速度计：初始化、测量开关、读取 XYZ（m/s²）。"""

    _log = _LogShim("QMA6100P")

    class REG:
        CHIP_ID = 0x00
        XOUTL = 0x01
        XOUTH = 0x02
        YOUTL = 0x03
        YOUTH = 0x04
        ZOUTL = 0x05
        ZOUTH = 0x06
        INT_STATUS_0 = 0x09
        INT_STATUS_1 = 0x0A
        INT_STATUS_2 = 0x0B
        INT_STATUS_3 = 0x0C
        REG_RANGE = 0x0F
        REG_BW_ODR = 0x10
        REG_POWER_MANAGE = 0x11
        STEP_SAMPLE_CNT = 0x12
        INTPIN_CFG = 0x20
        INT_CFG = 0x21
        REG_NVM = 0x33
        REG_RESET = 0x36

    class RANGE:
        RANGE_2G = 0x01
        RANGE_4G = 0x02
        RANGE_8G = 0x04
        RANGE_16G = 0x08
        RANGE_32G = 0x0F

    class BW:
        BW_100 = 0
        BW_200 = 1
        BW_400 = 2
        BW_800 = 3
        BW_1600 = 4
        BW_50 = 5
        BW_25 = 6
        BW_12_5 = 7
        BW_OTHER = 8

    class NLPF:
        LPF_OFF = 0x00 << 5

    class INTMAP:
        MAP_INT1 = 0
        MAP_INT2 = 1

    I2C_Address = 0x12
    DEVICE_ID = 0x09
    LOW = 0
    HIGH = 1

    def __init__(self, i2cN=I2C.I2C0, group=1):
        super().__init__(self.I2C_Address, i2cN, group)
        self.chip_id = 0
        self.lsb_1g = 4096
        self.extint = None
        self.user_cb = None
        self.int_map = self.INTMAP.MAP_INT1

    def soft_reset(self):
        reg_0x11 = 0
        reg_0x33 = 0
        retry = 0
        reg = self.REG
        self._log.info("soft_reset")
        self.write(reg.REG_RESET, 0xB6)
        utime.sleep_ms(2)
        self.write(reg.REG_RESET, 0x00)
        utime.sleep_ms(100)
        while reg_0x11 != 0x84:
            self.write(reg.REG_POWER_MANAGE, 0x84)
            utime.sleep_ms(2)
            reg_0x11 = self.read(reg.REG_POWER_MANAGE, 1)[0]
            retry += 1
            if retry > 10:
                break
        self.write(reg.REG_NVM, 0x08)
        utime.sleep_ms(5)
        reg_0x33 = self.read(reg.REG_NVM, 1)[0]
        self._log.info("read 0x33 = 0x{:.2x}".format(reg_0x33))
        retry = 0
        while (reg_0x33 & 0x05) != 0x05:
            reg_0x33 = self.read(reg.REG_NVM, 1)[0]
            utime.sleep_ms(5)
            if (reg_0x33 & 0x05) == 0x05:
                self._log.info("cnt={},reg_0x33=0x{:.2x}".format(retry, reg_0x33))
            retry += 1
            if retry >= 100:
                self._log.info("Read 0x33 status timeout")
                break

    def set_range(self, range):
        if range == self.RANGE.RANGE_2G:
            self.lsb_1g = 4096
        elif range == self.RANGE.RANGE_4G:
            self.lsb_1g = 2048
        elif range == self.RANGE.RANGE_8G:
            self.lsb_1g = 1024
        elif range == self.RANGE.RANGE_16G:
            self.lsb_1g = 512
        elif range == self.RANGE.RANGE_32G:
            self.lsb_1g = 256
        return self.write(self.REG.REG_RANGE, range)

    def set_bw(self, bw):
        return self.write(self.REG.REG_BW_ODR, bw | self.NLPF.LPF_OFF)

    def set_mode(self):
        return self.write(self.REG.REG_POWER_MANAGE, 0x04 | 0x80)

    def enter_suspend(self):
        """关闭加速度测量（低功耗），与 exit_suspend / set_mode 配对使用。"""
        try:
            v = self.read(self.REG.STEP_SAMPLE_CNT, 1)
            if v != []:
                self.write(self.REG.STEP_SAMPLE_CNT, v[0] & 0x7F)
            utime.sleep_ms(2)
            pm = self.read(self.REG.REG_POWER_MANAGE, 1)
            pm_v = pm[0] if pm != [] else 0x84
            self.write(self.REG.REG_POWER_MANAGE, pm_v & 0x7F)
            utime.sleep_ms(2)
        except Exception as e:
            self._log.warn("enter_suspend: {}".format(e))

    def exit_suspend(self):
        """恢复测量（与 set_mode 一致）。"""
        try:
            self.set_mode()
            utime.sleep_ms(2)
        except Exception as e:
            self._log.warn("exit_suspend: {}".format(e))

    def init(self):
        chip_id = []
        for i in range(5):
            chip_id = self.read(self.REG.CHIP_ID, 1)
            if chip_id != []:
                break
            utime.sleep_ms(20)
        if chip_id == []:
            self._log.info("chip_id == [] (retry 5 times failed)")
            return False
        self.chip_id = chip_id[0]
        if self.DEVICE_ID != (self.chip_id >> 4):
            self._log.info("chip_id != {}".format(self.DEVICE_ID))
            return False

        try:
            self.soft_reset()
            self.write(0x11, 0x80)
            self.write(0x11, 0x84)
            self.write(0x4A, 0x20)
            self.write(0x56, 0x01)
            self.write(0x5F, 0x80)
            utime.sleep_ms(2)
            self.write(0x5F, 0x00)
            utime.sleep_ms(10)
            self.set_range(self.RANGE.RANGE_4G)
            self.set_bw(self.BW.BW_100)
            self.set_mode()
        except Exception as e:
            self._log.info(e)
            return False

        return True

    def read_acc_xyz(self):
        """
        读取三轴加速度，单位 m/s²。
        失败时返回 []（与底层 read 失败一致）。
        """
        reg_data = self.read(self.REG.XOUTL, 6)
        if reg_data == []:
            return reg_data

        raw_data = [0, 0, 0]
        raw_x = (reg_data[1] << 8 | reg_data[0]) >> 2
        if reg_data[1] & 0x80:
            raw_data[0] = (0x4000 - raw_x) * -1
        else:
            raw_data[0] = raw_x
        raw_y = (reg_data[3] << 8 | reg_data[2]) >> 2
        if reg_data[3] & 0x80:
            raw_data[1] = (0x4000 - raw_y) * -1
        else:
            raw_data[1] = raw_y
        raw_z = (reg_data[5] << 8 | reg_data[4]) >> 2
        if reg_data[5] & 0x80:
            raw_data[2] = (0x4000 - raw_z) * -1
        else:
            raw_data[2] = raw_z

        acc_data = []
        for raw_acc in raw_data:
            acc = raw_acc * 9.80665 / self.lsb_1g
            acc_data.append(acc)

        return acc_data

    def pin_int_init(self, intmap=INTMAP.MAP_INT1, active_level=LOW, pin_id=5, wakeup=False):
        """
        初始化中断引脚并注册内部回调。
        用户可通过 set_interrupt_callback() 获取中断状态寄存器。
        """
        if intmap not in (self.INTMAP.MAP_INT1, self.INTMAP.MAP_INT2):
            return False
        if active_level not in (self.LOW, self.HIGH):
            return False

        try:
            intpin_cfg = self.read(self.REG.INTPIN_CFG, 1)[0]
            int_cfg = self.read(self.REG.INT_CFG, 1)[0]
        except Exception as e:
            self._log.warn("pin_int_init read error: {}".format(e))
            return False

        if active_level == self.HIGH:
            irq_mode = ExtInt.IRQ_RISING
            pull = ExtInt.PULL_PD
            if intmap == self.INTMAP.MAP_INT1:
                intpin_cfg |= 0b1
            else:
                intpin_cfg |= 0b100
        else:
            irq_mode = ExtInt.IRQ_FALLING
            pull = ExtInt.PULL_PU
            if intmap == self.INTMAP.MAP_INT1:
                intpin_cfg &= ~0b1
            else:
                intpin_cfg &= ~0b100

        try:
            self.write(self.REG.INTPIN_CFG, intpin_cfg)
            self.write(self.REG.INT_CFG, int_cfg | 0x03)
            if wakeup:
                try:
                    from pm import WakeUp

                    irq_mode = WakeUp.IRQ_RISING if active_level == self.HIGH else WakeUp.IRQ_FALLING
                    pull = WakeUp.PULL_PD if active_level == self.HIGH else WakeUp.PULL_PU
                    self.extint = WakeUp(pin_id, pull, irq_mode)
                    self.extint.set_callback(self.ext_cb)
                    self.extint.enable()
                except Exception:
                    self.extint = ExtInt(pin_id, irq_mode, pull, self.ext_cb)
                    self.extint.enable()
            else:
                try:
                    pin_idle = Pin(pin_id, Pin.IN, Pin.PULL_DISABLE).value()
                except Exception:
                    pin_idle = None
                if pin_idle == 1:
                    irq_mode = ExtInt.IRQ_FALLING
                    pull = ExtInt.PULL_PU
                elif pin_idle == 0:
                    irq_mode = ExtInt.IRQ_RISING
                    pull = ExtInt.PULL_PD
                self.extint = ExtInt(pin_id, irq_mode, pull, self.ext_cb)
                self.extint.enable()
        except Exception as e:
            self._log.warn("pin_int_init apply error: {}".format(e))
            return False

        self.int_map = intmap
        return True

    def set_interrupt_callback(self, cb):
        """设置中断回调：cb(status_list_or_none)。"""
        self.user_cb = cb

    def deinit_interrupt(self, clear_callback=True):
        """
        主动关闭中断并释放 extint 资源引用。
        clear_callback=True 时会同时清空用户回调。
        """
        try:
            if self.extint is not None:
                try:
                    self.extint.disable()
                except Exception as e:
                    self._log.warn("deinit_interrupt disable failed: {}".format(e))
        finally:
            self.extint = None
            if clear_callback:
                self.user_cb = None

    def ext_cb(self, args):
        try:
            reg_data = self.read(self.REG.INT_STATUS_0, 4)
        except Exception:
            reg_data = []
        if self.user_cb is not None:
            self.user_cb(reg_data if reg_data != [] else None)
