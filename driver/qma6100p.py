"""QMA6100P：I2C 寄存器访问与芯片配置（仅硬件抽象，不含业务策略与日志）。"""
import utime
from machine import I2C, ExtInt, Pin

class I2cUser(object):

    def __init__(self,i2c_addre:int,i2cN=I2C.I2C0,group=None):
        self.i2c_addre = i2c_addre
        if group is not None:
            self.dev = I2C(i2cN, I2C.FAST_MODE,group=group)
        else:
            self.dev = I2C(i2cN, I2C.FAST_MODE)
        

    def write(self, reg_addr, data):
        re = self.dev.write(self.i2c_addre,
                           bytearray([reg_addr]), 1,
                           bytearray([data]), 1)
        return re
        
    def read(self, reg_addr, length):
        r_data = [0x00 for i in range(length)]
        r_data = bytearray(r_data)
        ret = self.dev.read(self.i2c_addre,
                          bytearray([reg_addr]), 1,
                          r_data, length,0)
        if ret == -1:
            return []
        else:
            return list(r_data)

class QMA6100P(I2cUser):

    MASK_ANYMOTION = 0x07
    MASK_NOMOTION = 0x38
    MASK_MOTION_ALL = MASK_ANYMOTION | MASK_NOMOTION

    class REG:
        CHIP_ID		        =  0x00
        XOUTL				=  0x01
        XOUTH				=  0x02
        YOUTL				=  0x03
        YOUTH				=  0x04
        ZOUTL				=  0x05
        ZOUTH				=  0x06
        STEP_CNT_L			=  0x07
        STEP_CNT_M			=  0x08
        INT_STATUS_0		=  0x09
        INT_STATUS_1		=  0x0a
        INT_STATUS_2		=  0x0b
        INT_STATUS_3		=  0x0c
        STEP_CNT_H			=  0x0d
        FIFO_STATE			=  0x0e
        REG_RANGE			=  0x0f
        REG_BW_ODR			=  0x10
        REG_POWER_MANAGE	=  0x11
        STEP_SAMPLE_CNT	    =  0x12
        STEP_PRECISION		=  0x13
        STEP_TIME_LOW		=  0x14
        STEP_TIME_UP		=  0x15
        INT_EN_0			=  0x16
        INT_EN_1			=  0x17
        INT_EN_2			=  0x18
        INT1_MAP_0			=  0x19
        INT1_MAP_1			=  0x1a
        INT2_MAP_0			=  0x1b
        INT2_MAP_1			=  0x1c

        INTPIN_CFG			=  0x20
        INT_CFG			    =  0x21
        OS_CUST_X		    =  0x27
        OS_CUST_Y			=  0x28
        OS_CUST_Z			=  0x29

        REG_NVM			    =  0x33
        REG_RESET			=  0x36

    class RANGE:
        RANGE_2G  = 0x01
        RANGE_4G  = 0x02
        RANGE_8G  = 0x04
        RANGE_16G = 0x08
        RANGE_32G = 0x0f
    
    class BW:
        BW_100   = 0
        BW_200   = 1
        BW_400   = 2
        BW_800   = 3
        BW_1600  = 4
        BW_50    = 5
        BW_25    = 6
        BW_12_5  = 7
        BW_OTHER = 8

    class NLPF:
        LPF_OFF = (0x00<<5)
        LPF_1 = (0x04<<5)
        LPF_2 = (0x01<<5)
        LPF_4 = (0x02<<5)
        LPF_8 = (0x03<<5)
        LPF_RESERVED = 0xff
    
    class INTMAP:
        MAP_INT1     = 0
        MAP_INT2     = 1
        MAP_INT_NONE = 2

    class SIGMOT:
        T_PROOF_0_25S = 0
        T_PROOF_0_5S  = 1
        T_PROOF_1S    = 2
        T_PROOF_2S    = 3
        T_SKIP_1_5S   = 0
        T_SKIP_3S     = 1
        T_SKIP_6S     = 2
        T_SKIP_12S    = 3

    I2C_Address = 0x12
    DEVICE_ID = 0x09
    INT1 = 1
    INT2 = 2
    LOW = 0
    HIGH = 1

    def __init__(self, i2cN=I2C.I2C0, group=1):
        # SCL/SDA 不在此写死 GPIO 号：由 I2C0 + group + FAST_MODE（见 I2cUser）经模组 pinmux 决定，查模组手册 I2C0/group 表。
        super().__init__(self.I2C_Address, i2cN, group)
        self.chip_id = 0
        self.lsb_1g = 4096
        self.extint = None
        self.user_cb = None
        self.int_map = self.INTMAP.MAP_INT_NONE

    def soft_reset(self):
        reg_0x11 = 0
        reg_0x33 = 0
        retry = 0
        reg = self.REG
        self.write(reg.REG_RESET,0xB6)
        utime.sleep_ms(2)
        self.write(reg.REG_RESET,0x00)
        utime.sleep_ms(100)
        while reg_0x11 != 0x84:
            self.write(reg.REG_POWER_MANAGE,0x84)
            utime.sleep_ms(2)
            reg_0x11 = self.read(reg.REG_POWER_MANAGE,1)[0]
            retry += 1   
            if retry > 10:
                break 
        self.write(reg.REG_NVM,0x08)
        utime.sleep_ms(5)
        reg_0x33 = self.read(reg.REG_NVM,1)[0]
        retry = 0
        while (reg_0x33&0x05)!=0x05:
            reg_0x33 = self.read(reg.REG_NVM,1)[0]
            utime.sleep_ms(5)
            retry += 1
            if retry >= 100:
                break
    
    def set_range(self,range):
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
        return self.write(self.REG.REG_RANGE,range)
    
    def set_bw(self,bw):
        return self.write(self.REG.REG_BW_ODR,bw|self.NLPF.LPF_OFF)
    
    def set_mode(self):
        return self.write(self.REG.REG_POWER_MANAGE,0x04|0x80)

    def enter_suspend(self):
        """
        关计步/休眠路径：关闭 STEP_EN 并清 0x11 bit7（ACC 停止测量），典型待机 µA 级。
        仅关 ExtInt 时芯片仍在测，整机电流会偏高。
        """
        try:
            v = self.read(self.REG.STEP_SAMPLE_CNT, 1)
            if v != []:
                self.write(self.REG.STEP_SAMPLE_CNT, v[0] & 0x7F)
            utime.sleep_ms(2)
            pm = self.read(self.REG.REG_POWER_MANAGE, 1)
            pm_v = pm[0] if pm != [] else 0x84
            self.write(self.REG.REG_POWER_MANAGE, pm_v & 0x7F)
            utime.sleep_ms(2)
        except Exception:
            pass

    def exit_suspend(self):
        """与 set_mode() 等效恢复测量；便于 wake 时与 set_bw、step 配置衔接。"""
        try:
            self.set_mode()
            utime.sleep_ms(2)
        except Exception:
            pass

    def read_step_count(self):
        l = self.read(self.REG.STEP_CNT_L,1)
        m = self.read(self.REG.STEP_CNT_M,1)
        h = self.read(self.REG.STEP_CNT_H,1)
        if l == [] or m == [] or h == []:
            return None
        return (h[0] << 16) | (m[0] << 8) | l[0]

    def step_config(self, enable, sample_cnt, precision, time_low, time_up):
        """
        兼容旧接口的占位实现（不再直接使用），
        真实的计步配置请使用 step_init_rev_f。
        """
        try:
            self.write(self.REG.STEP_SAMPLE_CNT, sample_cnt & 0xFF)
            self.write(self.REG.STEP_PRECISION, precision & 0xFF)
            self.write(self.REG.STEP_TIME_LOW, time_low & 0xFF)
            self.write(self.REG.STEP_TIME_UP, time_up & 0xFF)
        except Exception:
            pass

    def step_init_rev_f(self, sample_cnt, precision, time_low, time_up, enable_sig_step_int=False):
        """
        按 QMA6100P Datasheet Rev F 配置计步与中断。
        参考 qma6100p_step_counter.py 中 _step_init_rev_f 的实现。
        """
        try:
            # INT 引脚配置：保持现有电平/推挽设置，只确保寄存器有效
            pin_cfg = self.read(self.REG.INTPIN_CFG, 1)
            pin_cfg_v = pin_cfg[0] if pin_cfg != [] else 0x05
            self.write(self.REG.INTPIN_CFG, pin_cfg_v)

            # INT_CFG / LATCH：关闭 step interrupt latch（保持非锁存）
            int_cfg = self.read(self.REG.INT_CFG, 1)
            int_cfg_v = int_cfg[0] if int_cfg != [] else 0x00
            # 这里按 Rev F LATCH_INT_STEP<1> 处理，清掉 bit1
            self.write(self.REG.INT_CFG, int_cfg_v & (~0x02))

            # 清零步数：STEP_CLR (0x13 bit7) 置 1 再清回 0
            self.write(self.REG.STEP_PRECISION, 0x80 | (precision & 0x7F))
            utime.sleep_ms(5)
            self.write(self.REG.STEP_PRECISION, (precision & 0x7F))

            # 配置计步参数 + 使能 STEP_EN
            self.write(self.REG.STEP_TIME_LOW, time_low & 0xFF)
            self.write(self.REG.STEP_TIME_UP, time_up & 0xFF)
            conf0 = 0x80 | (sample_cnt & 0x7F)  # STEP_EN=1
            self.write(self.REG.STEP_SAMPLE_CNT, conf0 & 0xFF)

            # 使能 step / sig_step 中断到 INT1/INT2（取决于当前 int_map）
            en0 = self.read(self.REG.INT_EN_0, 1)
            en0_v = en0[0] if en0 != [] else 0
            en0_new = en0_v | 0x08  # MASK_STEP_IEN bit3
            if enable_sig_step_int:
                en0_new |= 0x40  # MASK_SIG_STEP_IEN bit6
            self.write(self.REG.INT_EN_0, en0_new)

            if self.int_map == self.INTMAP.MAP_INT1:
                map_reg = self.REG.INT1_MAP_0
            elif self.int_map == self.INTMAP.MAP_INT2:
                map_reg = self.REG.INT2_MAP_0
            else:
                map_reg = None

            if map_reg is not None:
                map0 = self.read(map_reg, 1)
                map0_v = map0[0] if map0 != [] else 0
                map0_new = map0_v | 0x08  # MASK_INT_STEP bit3
                if enable_sig_step_int:
                    map0_new |= 0x40  # MASK_INT_SIG_STEP bit6
                self.write(map_reg, map0_new)

        except Exception:
            pass

    def anymotion_config(self,enable,threshold=250,dur_times=1):
        '''
        Threshold:阈值,单位mg
        dur_times:连续超出阈值的次数,范围1-4
        '''
        reg = self.REG
        reg_int_map = reg.INT1_MAP_1
        data_enable = 0
        data_int_map = 0
        reg_0x2c = 0
        reg_0x2f = 0
        reg_0x30 = 0

        if   self.int_map == self.INTMAP.MAP_INT1:
            reg_int_map = reg.INT1_MAP_1
        elif self.int_map == self.INTMAP.MAP_INT2:
            reg_int_map = reg.INT2_MAP_1
        else:
            reg_int_map = 0x00

        try:
            data_enable = self.read(reg.INT_EN_2,1)[0]
            data_int_map = self.read(reg_int_map,1)[0]
            reg_0x2c = self.read(0x2c,1)[0]
            reg_0x2f = self.read(0x2f,1)[0]
            reg_0x30 = self.read(0x30,1)[0]
        except Exception:
            return

        dur_times = max(1,min(dur_times,4))
        any_mot_dur = dur_times - 1

        reg_0x2c |= any_mot_dur#(ANY_MOT_DUR<1:0> + 1)samples
        reg_0x2f &= (~0x40)#bit6 ANY_MOT_IN_SEL, 0 : Any-motion Input is Slope. 1 : Any-motion Input is Acceleration
        reg_0x30 |= 0x80#add by yang, tep counter, raise wake, and tap detector,any motion by pass LPF

        any_mot_th = int(threshold // ((1000 / self.lsb_1g) * 16))

        self.write(0x2c,reg_0x2c)
        self.write(0x2e,any_mot_th) 
        self.write(0x2f,reg_0x2f)
        self.write(0x30,reg_0x30)

        if enable:
            data_enable |= 0x07#xyz都打开
            data_int_map |= 0x01
        else:
            data_enable &= (~0x07)
            data_int_map &= (~0x01)
        
        self.write(reg.INT_EN_2,data_enable)
        self.write(reg_int_map,data_int_map)
    
    def sigmotion_config(self,enable,threshold=250,dur_times=1,tskip=0,tproof=0):

        '''
        1.寻找运动,和anymotion一致
        2.如果检测到运动,休眠T_Skip
        3.寻找运动
            3.1 :  如果在T_Proof内未检测到移动,则返回步骤1
            3.2 :  如果检测到运动，报告显著的运动，并生成中断
        '''
        
        self.anymotion_config(enable,threshold,dur_times)

        reg = self.REG
        data_int_map = 0
        reg_0x2f = 0
        reg_int_map = reg.INT1_MAP_0

        if   self.int_map == self.INTMAP.MAP_INT1:
            reg_int_map = reg.INT1_MAP_0
        elif self.int_map == self.INTMAP.MAP_INT2:
            reg_int_map = reg.INT2_MAP_0
        else:
            reg_int_map = 0x00
        
        try:
            data_int_map = self.read(reg_int_map,1)[0]
        except Exception:
            return
        
        tskip = max(0,min(tskip,3))
        tproof = max(0,min(tproof,3))

        reg_0x2f |= tskip << 2
        reg_0x2f |= tproof << 4

        if enable:
            reg_0x2f |= 0x01		# bit0: selecat significant motion
            data_int_map |= 0x01
        else:
            reg_0x2f &= (~0x01)
            data_int_map &= (~0x01)
        
        self.write(0x2f,reg_0x2f)
        self.write(reg_int_map,data_int_map)

    def nomotion_config(self, enable, threshold_mg=100, duration_sec=5, axis_xyz=True):
        """
        静止检测（No-Motion）配置。Datasheet Rev F §7.5、§9.37、§9.38、§9.19、§9.21/§9.23。
        逻辑：所有选中轴的斜率（相邻采样加速度差绝对值）均小于阈值，并持续设定时间后产生中断。
        使能：INT_EN2 (0x18) NO_MOT_EN_X/Y/Z (bit3/4/5)
        阈值：MOTION_CFG1 (0x2D) NO_MOT_TH，单位与量程相关：2g 约 3.91mg/LSB，4g 约 7.81mg/LSB
        时间：MOTION_CFG0 (0x2C) NO_MOT_DUR[5:0]：
          NO_MOT_DUR<5:4>=00: (NO_MOT_DUR<3:0>+1)*1s，即 1~16s
          NO_MOT_DUR<5:4>=01: (NO_MOT_DUR<3:0>+4)*5s，即 20~95s
          NO_MOT_DUR<5:4>=1x: (NO_MOT_DUR<3:0>+10)*10s，即 200~250s
        映射：INT1_MAP1 (0x1A) INT1_NO_MOT bit7，或 INT2_MAP1 (0x1C) INT2_NO_MOT bit7
        """
        reg = self.REG
        if self.int_map == self.INTMAP.MAP_INT1:
            reg_map1 = reg.INT1_MAP_1
        elif self.int_map == self.INTMAP.MAP_INT2:
            reg_map1 = reg.INT2_MAP_1
        else:
            reg_map1 = None

        try:
            data_en = self.read(reg.INT_EN_2, 1)[0]
            reg_0x2c = self.read(0x2c, 1)[0]
            reg_0x30 = self.read(0x30, 1)[0]
            if reg_map1 is not None:
                data_map = self.read(reg_map1, 1)[0]
            else:
                data_map = 0
        except Exception:
            return

        # 静止时间 → NO_MOT_DUR[5:0]。保留 0x2C 低 2 位 ANY_MOT_DUR
        d = int(duration_sec)
        if d <= 16:
            no_mot_dur = min(15, max(0, d - 1))  # (N+1)*1s → 1~16s
        elif d <= 95:
            no_mot_dur = 0x10 | (min(15, max(0, d // 5 - 4)) & 0x0F)  # (N+4)*5s → 20~95s
        else:
            no_mot_dur = 0x20 | (min(15, max(0, d // 10 - 10)) & 0x0F)  # (N+10)*10s → 100~250s

        # 阈值：TH = NO_MOT_TH * 16 * LSB，与 any_mot 相同换算
        mg_per_lsb = (1000 / self.lsb_1g) * 16
        no_mot_th = min(255, max(0, int(threshold_mg / mg_per_lsb)))

        # 0x2C: 高 6 位 NO_MOT_DUR，低 2 位保留 ANY_MOT_DUR
        reg_0x2c = (reg_0x2c & 0x03) | (no_mot_dur << 2)
        self.write(0x2c, reg_0x2c)
        self.write(0x2d, no_mot_th)

        # 0x30: 静止检测旁路 LPF（与 any/sig 一致）
        reg_0x30 |= 0x80
        self.write(0x30, reg_0x30)

        if enable:
            if axis_xyz:
                data_en |= 0x38  # NO_MOT_EN_X/Y/Z bit3,4,5
            else:
                data_en |= 0x08  # 仅 X
            data_map |= 0x80   # INT1_NO_MOT / INT2_NO_MOT bit7
        else:
            data_en &= ~0x38
            data_map &= ~0x80

        self.write(reg.INT_EN_2, data_en)
        if reg_map1 is not None:
            self.write(reg_map1, data_map)

    def pin_int_init(self,intmap,AcLvl,ID,wakeup=False):
        if ((intmap != self.INTMAP.MAP_INT1 and intmap != self.INTMAP.MAP_INT2) or
            (AcLvl != self.LOW and  AcLvl != self.HIGH)):
            return
        if wakeup:
            try:
                from pm import WakeUp
            except Exception:
                return
        reg = self.REG
        try:
            intpin_cfg = self.read(reg.INTPIN_CFG,1)[0]
            int_cfg = self.read(reg.INT_CFG,1)[0]
        except Exception:
            return
        
        if  AcLvl == self.HIGH:
            if wakeup:
                irq_mode = WakeUp.IRQ_RISING
                pull = WakeUp.PULL_PD
            else:
                irq_mode = ExtInt.IRQ_RISING
                pull = ExtInt.PULL_PD
            if   intmap == self.INTMAP.MAP_INT1:
                intpin_cfg |= 0b1
            elif intmap == self.INTMAP.MAP_INT2:
                intpin_cfg |= 0b100
        elif AcLvl == self.LOW:
            if wakeup:
                irq_mode = WakeUp.IRQ_FALLING
                pull = WakeUp.PULL_PU
            else:
                irq_mode = ExtInt.IRQ_FALLING
                pull = ExtInt.PULL_PU
            if   intmap == self.INTMAP.MAP_INT1:
                intpin_cfg &= ~0b1
            elif intmap == self.INTMAP.MAP_INT2:
                intpin_cfg &= ~0b100
        
        self.write(reg.INTPIN_CFG,intpin_cfg)
        if wakeup:
            # WakeUp 通道号 ≠ GPIO 号，不能用 Pin(ID) 探测电平，直接用 AcLvl 决定边沿
            irq_mode_sel = irq_mode
            pull_sel = pull
        else:
            try:
                pin_idle = Pin(ID, Pin.IN, Pin.PULL_DISABLE).value()
            except Exception:
                pin_idle = None
            if pin_idle == 1:
                irq_mode_sel = ExtInt.IRQ_FALLING
                pull_sel = ExtInt.PULL_PU
            elif pin_idle == 0:
                irq_mode_sel = ExtInt.IRQ_RISING
                pull_sel = ExtInt.PULL_PD
            else:
                irq_mode_sel = irq_mode
                pull_sel = pull
        if wakeup:
            try:
                self.extint = WakeUp(ID,pull_sel,irq_mode_sel)
                self.extint.set_callback(self.ext_cb)
                self.extint.enable()
            except Exception:
                self.extint = ExtInt(ID, irq_mode_sel, pull_sel, self.ext_cb)
                self.extint.enable()
        else:
            self.extint = ExtInt(ID, irq_mode_sel, pull_sel, self.ext_cb)
            self.extint.enable()
        # 使能中断输出到引脚（否则可能内部有中断源，但 INT1/INT2 不翻转）
        try:
            self.write(reg.INT_CFG, int_cfg | 0x03)
        except Exception:
            pass

        self.int_map = intmap
        
        
    def ext_cb(self,args):
        try:
            reg_data = self.read(self.REG.INT_STATUS_0,4)
        except:
            reg_data = []
        if self.user_cb is not None:
            self.user_cb(reg_data if reg_data != [] else None)
        

    def init(self):
        # 读 CHIP_ID 增加重试，避免上电瞬间 I2C 尚未就绪导致偶发 chip_id == []
        chip_id = []
        for i in range(5):
            chip_id = self.read(self.REG.CHIP_ID,1)
            if chip_id != []:
                break
            utime.sleep_ms(20)
        if chip_id == []:
            return False
        self.chip_id = chip_id[0]
        if self.DEVICE_ID!=(self.chip_id>>4):
            return False
        
        try:
            self.soft_reset()
            self.write(0x11,0x80)
            self.write(0x11,0x84)
            self.write(0x4a,0x20)
            self.write(0x56,0x01)
            self.write(0x5f,0x80)
            utime.sleep_ms(2)
            self.write(0x5f,0x00)
            utime.sleep_ms(10)
            self.set_range(self.RANGE.RANGE_4G)
            self.set_bw(self.BW.BW_100)
            self.set_mode()
        except Exception:
            return False
        
        return True
    
    def read_acc_xyz(self):
        reg_data = self.read(self.REG.XOUTL,6)
        if reg_data == []:
            return reg_data
        
        raw_data = [0,0,0]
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
