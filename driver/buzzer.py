import utime, _thread
from misc import PWM_V2


class Buzzer:
    def __init__(self, pwm=PWM_V2.PWM7):
        # 默认音色：与原实现一致（2750Hz / 50% duty）
        self.pwm = PWM_V2(pwm, 3000.0, 50)
        self.lock = _thread.allocate_lock()

        self._q_lock = _thread.allocate_lock()
        self._queue = []
        self._max_queue = 64
        self._worker_started = False

    def once(self, duration=1):
        self.lock.acquire()
        try:
            self.pwm.open()
            utime.sleep(duration)
            self.pwm.close()
        finally:
            self.lock.release()

    def start_worker(self):
        if self._worker_started:
            return True
        self._worker_started = True
        try:
            _thread.start_new_thread(self._worker_loop, ())
        except Exception:
            self._worker_started = False
            return False
        return True

    def enqueue_beep(self, duration=1):
        try:
            d = float(duration) if duration is not None else 1.0
        except Exception:
            d = 1.0
        if d <= 0:
            return True
        if d > 5:
            d = 5.0

        self.start_worker()
        self._q_lock.acquire()
        try:
            if len(self._queue) >= self._max_queue:
                return False
            self._queue.append(("beep", d))
        finally:
            self._q_lock.release()
        return True

    def enqueue_sleep(self, seconds):
        try:
            s = float(seconds) if seconds is not None else 0.0
        except Exception:
            s = 0.0
        if s <= 0:
            return True
        if s > 30:
            s = 30.0
        self.start_worker()
        self._q_lock.acquire()
        try:
            if len(self._queue) >= self._max_queue:
                return False
            self._queue.append(("sleep", s))
        finally:
            self._q_lock.release()
        return True

    def clear_queue(self):
        self._q_lock.acquire()
        try:
            self._queue = []
        finally:
            self._q_lock.release()

    def _pop_next(self):
        self._q_lock.acquire()
        try:
            if not self._queue:
                return None
            return self._queue.pop(0)
        finally:
            self._q_lock.release()

    def _worker_loop(self):
        idle_ms = 30
        while True:
            item = self._pop_next()
            if not item:
                utime.sleep_ms(idle_ms)
                continue
            try:
                typ = item[0]
                val = item[1]
            except Exception:
                continue

            if typ == "sleep":
                try:
                    utime.sleep(val)
                except Exception:
                    pass
                continue

            if typ == "beep":
                try:
                    self.once(val)
                except Exception:
                    pass
                continue
