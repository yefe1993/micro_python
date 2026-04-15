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
        INT_EN0 = 0x16
        INT_EN1 = 0x17
        INT_EN2 = 0x18
        INT1_MAP0 = 0x19
        INT1_MAP1 = 0x1A
        INT2_MAP0 = 0x1B
        INT2_MAP1 = 0x1C
        MOTION_CFG0 = 0x2C
        MOTION_CFG1 = 0x2D
        MOTION_CFG2 = 0x2E
        MOTION_CFG3 = 0x2F
        RST_MOTION_CFG = 0x30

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
        MAP_BOTH = 2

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
        self._zero_frame_discarded = False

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

    @staticmethod
    def _is_near_zero_xyz(xyz, eps=0.05):
        if not isinstance(xyz, list) or len(xyz) != 3:
            return False
        return abs(xyz[0]) <= eps and abs(xyz[1]) <= eps and abs(xyz[2]) <= eps

    def read_acc_xyz_filtered(
        self, window=3, sample_interval_ms=5, drop_first_zero=True, warmup_discard=1
    ):
        """
        读取平滑后的三轴加速度（m/s²）：
        1) 先丢弃 warmup_discard 帧预热数据（默认 1 帧）
        2) 可选丢弃一次首帧近零值（常见于初始化后的第一帧）
        3) 对连续多帧做简单均值滤波
        失败时返回 []。
        """
        try:
            window = int(window)
        except Exception:
            window = 3
        try:
            warmup_discard = int(warmup_discard)
        except Exception:
            warmup_discard = 1
        if window < 1:
            window = 1
        if window > 10:
            window = 10
        if warmup_discard < 0:
            warmup_discard = 0
        if warmup_discard > 5:
            warmup_discard = 5

        for _ in range(warmup_discard):
            _ = self.read_acc_xyz()
            if sample_interval_ms > 0:
                utime.sleep_ms(sample_interval_ms)

        samples = []
        max_read = window + 3
        while len(samples) < window and max_read > 0:
            xyz = self.read_acc_xyz()
            max_read -= 1
            if xyz == []:
                if sample_interval_ms > 0:
                    utime.sleep_ms(sample_interval_ms)
                continue

            if (
                drop_first_zero
                and not self._zero_frame_discarded
                and self._is_near_zero_xyz(xyz)
            ):
                self._zero_frame_discarded = True
                self._log.debug("drop first near-zero frame: {}".format(xyz))
                if sample_interval_ms > 0:
                    utime.sleep_ms(sample_interval_ms)
                continue

            samples.append(xyz)
            if sample_interval_ms > 0 and len(samples) < window:
                utime.sleep_ms(sample_interval_ms)

        if not samples:
            return []

        acc_x = 0.0
        acc_y = 0.0
        acc_z = 0.0
        for xyz in samples:
            acc_x += xyz[0]
            acc_y += xyz[1]
            acc_z += xyz[2]

        n = len(samples)
        return [acc_x / n, acc_y / n, acc_z / n]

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

    def read_interrupt_status(self):
        """
        读取 0x09~0x0C 中断状态，并返回原始值与解析结果。
        注意：根据芯片手册，读取状态寄存器会触发清除逻辑。
        """
        reg_data = self.read(self.REG.INT_STATUS_0, 4)
        if reg_data == [] or len(reg_data) < 4:
            return None
        s0, s1, s2, s3 = reg_data[0], reg_data[1], reg_data[2], reg_data[3]
        return {
            "raw": reg_data,
            "any_motion": bool(s0 & 0x07),
            "any_motion_axis": {
                "x": bool(s0 & 0x01),
                "y": bool(s0 & 0x02),
                "z": bool(s0 & 0x04),
                "negative": bool(s0 & 0x08),
            },
            "no_motion": bool(s0 & 0x80),
            "sig_motion": bool(s1 & 0x01),
            "step": bool(s1 & 0x08),
            "raise": bool(s1 & 0x02),
            "hand_down": bool(s1 & 0x04),
            "data_ready": bool(s2 & 0x10),
            "fifo_full": bool(s2 & 0x20),
            "fifo_wm": bool(s2 & 0x40),
            "fifo_or": bool(s2 & 0x80),
        }

    def clear_interrupt_status(self):
        """
        清除中断状态：
        通过读取 INT_STATUS(0x09~0x0C) 来清除状态位。
        """
        return self.read(self.REG.INT_STATUS_0, 4)

    def configure_interrupt_mode(self, latch=False, latch_step=False, int_rd_clr=True):
        """
        配置中断工作模式（寄存器 0x21）：
        - latch: LATCH_INT (bit0)
        - latch_step: LATCH_INT_STEP (bit1)
        - int_rd_clr: INT_RD_CLR (bit7)
        """
        v = self.read(self.REG.INT_CFG, 1)
        if v == []:
            return False
        cfg = v[0]
        if latch:
            cfg |= 0x01
        else:
            cfg &= ~0x01
        if latch_step:
            cfg |= 0x02
        else:
            cfg &= ~0x02
        if int_rd_clr:
            cfg |= 0x80
        else:
            cfg &= ~0x80
        return self.write(self.REG.INT_CFG, cfg) == 0

    def _set_bits(self, reg_addr, mask, enable):
        v = self.read(reg_addr, 1)
        if v == []:
            return False
        reg_v = v[0]
        reg_v = (reg_v | mask) if enable else (reg_v & (~mask & 0xFF))
        return self.write(reg_addr, reg_v) == 0

    def _map_int_source(self, map1_mask=0, map0_mask=0, map_to=INTMAP.MAP_INT1, enable=True):
        if map_to not in (self.INTMAP.MAP_INT1, self.INTMAP.MAP_INT2, self.INTMAP.MAP_BOTH):
            return False
        ok = True
        if map_to in (self.INTMAP.MAP_INT1, self.INTMAP.MAP_BOTH):
            if map1_mask:
                ok = ok and self._set_bits(self.REG.INT1_MAP1, map1_mask, enable)
            if map0_mask:
                ok = ok and self._set_bits(self.REG.INT1_MAP0, map0_mask, enable)
        if map_to in (self.INTMAP.MAP_INT2, self.INTMAP.MAP_BOTH):
            if map1_mask:
                ok = ok and self._set_bits(self.REG.INT2_MAP1, map1_mask, enable)
            if map0_mask:
                ok = ok and self._set_bits(self.REG.INT2_MAP0, map0_mask, enable)
        return ok

    def enable_data_ready_interrupt(self, map_to=INTMAP.MAP_INT1, enable=True):
        """
        根据 Rev F 手册启用/关闭 DATA_READY 中断：
        - INT_EN1[4] (0x17)
        - INT1/INT2_MAP1[4] (0x1A/0x1C)
        """
        ok = self._set_bits(self.REG.INT_EN1, 0x10, enable)
        ok = ok and self._map_int_source(map1_mask=0x10, map_to=map_to, enable=enable)
        return ok

    def enable_any_motion_interrupt(
        self,
        threshold=0x14,
        duration=0,
        enable_x=True,
        enable_y=True,
        enable_z=True,
        map_to=INTMAP.MAP_INT1,
        input_sel_acc=False,
    ):
        """
        根据 Rev F 手册配置 ANY_MOT_INT：
        - 使能位：INT_EN2[2:0] (0x18)
        - 映射位：INTx_MAP1[0] (0x1A/0x1C)
        - 阈值：MOTION_CFG2(0x2E)
        - 持续时间：MOTION_CFG0[1:0](0x2C)
        - 输入源选择：MOTION_CFG3[6](0x2F), 0=slope, 1=acc
        - 与 SIG_MOT 互斥：MOTION_CFG3[0]=0
        """
        try:
            th = int(threshold) & 0xFF
            dur = int(duration) & 0x03
        except Exception:
            return False
        axis_mask = (
            (0x01 if enable_x else 0x00)
            | (0x02 if enable_y else 0x00)
            | (0x04 if enable_z else 0x00)
        )
        if axis_mask == 0:
            return False

        ok = self.write(self.REG.MOTION_CFG2, th) == 0
        m0 = self.read(self.REG.MOTION_CFG0, 1)
        if m0 == []:
            return False
        ok = ok and (self.write(self.REG.MOTION_CFG0, (m0[0] & 0xFC) | dur) == 0)
        m3 = self.read(self.REG.MOTION_CFG3, 1)
        if m3 == []:
            return False
        m3v = m3[0] & (~0x01 & 0xFF)
        if input_sel_acc:
            m3v |= 0x40
        else:
            m3v &= ~0x40
        ok = ok and (self.write(self.REG.MOTION_CFG3, m3v) == 0)

        ok = ok and self._set_bits(self.REG.INT_EN2, 0x07, False)
        ok = ok and self._set_bits(self.REG.INT_EN2, axis_mask, True)
        ok = ok and self._map_int_source(map1_mask=0x01, map_to=map_to, enable=True)
        return ok

    def enable_no_motion_interrupt(
        self,
        threshold=0x10,
        duration=0x05,
        enable_x=True,
        enable_y=True,
        enable_z=True,
        map_to=INTMAP.MAP_INT1,
    ):
        """
        根据 Rev F 手册配置 NO_MOT_INT：
        - 使能位：INT_EN2[7:5] (0x18)
        - 映射位：INTx_MAP1[7] (0x1A/0x1C)
        - 阈值：MOTION_CFG1(0x2D)
        - 持续时间：MOTION_CFG0[7:2](0x2C)
        """
        try:
            th = int(threshold) & 0xFF
            dur = int(duration) & 0x3F
        except Exception:
            return False
        axis_mask = (
            (0x20 if enable_x else 0x00)
            | (0x40 if enable_y else 0x00)
            | (0x80 if enable_z else 0x00)
        )
        if axis_mask == 0:
            return False

        ok = self.write(self.REG.MOTION_CFG1, th) == 0
        m0 = self.read(self.REG.MOTION_CFG0, 1)
        if m0 == []:
            return False
        ok = ok and (self.write(self.REG.MOTION_CFG0, (m0[0] & 0x03) | (dur << 2)) == 0)
        ok = ok and self._set_bits(self.REG.INT_EN2, 0xE0, False)
        ok = ok and self._set_bits(self.REG.INT_EN2, axis_mask, True)
        ok = ok and self._map_int_source(map1_mask=0x80, map_to=map_to, enable=True)
        return ok

    def disable_motion_interrupts(self):
        """
        关闭 ANY_MOT / NO_MOT 中断与 pin 映射。
        """
        ok = True
        ok = ok and self._set_bits(self.REG.INT_EN2, 0x07, False)
        ok = ok and self._set_bits(self.REG.INT_EN2, 0xE0, False)
        ok = ok and self._map_int_source(map1_mask=0x01, map_to=self.INTMAP.MAP_BOTH, enable=False)
        ok = ok and self._map_int_source(map1_mask=0x80, map_to=self.INTMAP.MAP_BOTH, enable=False)
        return ok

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
