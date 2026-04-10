import utime, _thread
from misc import PWM_V2

class Buzzer:
    """
    蜂鸣器驱动
    控制蜂鸣器鸣叫
    """
    def __init__(self, pwm=PWM_V2.PWM8):
        # 初始化 PWM，频率 2750Hz，占空比 50%
        self.pwm = PWM_V2(pwm, 2750.0, 50)
        self.lock = _thread.allocate_lock()

    def once(self, duration=1):
        """
        鸣叫一次（阻塞式）
        :param duration: 持续时间（秒）
        """
        # 如果正在鸣叫，则跳过
        if self.lock.locked(): return
        
        self.lock.acquire()
        try:
            self.pwm.open()
            utime.sleep(duration)
            self.pwm.close()
        finally:
            self.lock.release()
