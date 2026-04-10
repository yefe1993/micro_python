import pm
import utime
from usr.utils.logger import log_info, log_warn, log_error

class PowerManager:
    """
    系统电源管理
    
    职责：
    1. 管理系统自动休眠 (Auto-Sleep)
    2. 提供唤醒锁 (WakeLock) 机制，防止关键任务被中断
    """
    
    _lock_map = {}
    
    @staticmethod
    def enable_auto_sleep(enable=True):
        """
        开启/关闭系统自动休眠
        :param enable: True=开启, False=关闭
        """
        try:
            # pm.autosleep(1) 开启自动休眠
            # 模式: 1 = 宽松模式 (根据系统负载自动进入浅/深休眠)
            mode = 1 if enable else 0
            pm.autosleep(mode)
            log_info("[PowerManager] Auto-sleep set to: {}".format("ON" if enable else "OFF"))
        except Exception as e:
            log_error("[PowerManager] Failed to set auto-sleep: {}".format(e))

    @staticmethod
    def acquire_wakelock(lock_id):
        """
        申请唤醒锁
        :param lock_id: 锁的唯一标识 (str)
        """
        if lock_id in PowerManager._lock_map:
            # 已经持有，无需再次申请
            return
            
        try:
            # 兼容 QuecPython 不同的固件版本
            if hasattr(pm, 'create_wakelock'):
                # 尝试一：假设 create_wakelock 返回对象
                try:
                    l = pm.create_wakelock(lock_id, len(lock_id))
                    # 某些固件返回的是 int 句柄，没有 .lock() 方法
                    if isinstance(l, int):
                         pm.wakelock_lock(l)
                         PowerManager._lock_map[lock_id] = l
                    else:
                         l.lock()
                         PowerManager._lock_map[lock_id] = l
                except AttributeError:
                     # 确实遇到了 'int' object has no attribute 'lock'
                     # 说明 create_wakelock 返回了 int，我们需要手动调用 wakelock_lock
                     # 但在 except 中 l 可能未定义，这里只是一个防御性编程，
                     # 实际已经在 if isinstance(l, int) 处理了。
                     # 如果走到这里说明 l 不是 int 但也没有 lock 方法，这是异常情况
                     pass
                except Exception as sub_e:
                     # 如果 create_wakelock 本身失败，回退到旧方法
                     raise sub_e
            else:
                # 旧版 API 或特定平台: pm.wakelock_lock(int)
                # 简单映射 lock_id string 到一个整数 (0-100)
                lock_int = hash(lock_id) % 100
                pm.wakelock_lock(lock_int)
                PowerManager._lock_map[lock_id] = lock_int
                
            # print("[PowerManager] Acquired WakeLock: {}".format(lock_id))
            
        except Exception as e:
            # 针对用户遇到的 'int' object has no attribute 'lock' 错误进行修复
            # 这意味着 create_wakelock 可能返回了一个整数句柄而不是对象
            # 或者 hasattr 判断失误
            log_error("[PowerManager] Failed to acquire lock '{}': {}".format(lock_id, e))
            # 紧急备用方案：如果不成功，至少不要崩溃，尝试用旧方法兜底
            try:
                if lock_id not in PowerManager._lock_map:
                     pm.wakelock_lock(0) # 尝试锁住 0 号锁
                     PowerManager._lock_map[lock_id] = 0
            except:
                pass

    @staticmethod
    def release_wakelock(lock_id):
        """
        释放唤醒锁
        :param lock_id: 锁的唯一标识
        """
        if lock_id not in PowerManager._lock_map:
            return

        obj = PowerManager._lock_map[lock_id]
        try:
            if isinstance(obj, int):
                # 对应 wakelock_lock(int)
                pm.wakelock_unlock(obj)
            elif hasattr(obj, 'unlock'):
                # 对应 create_wakelock 返回的对象
                obj.unlock()
                # obj.delete() # 如果有 delete 接口
            else:
                 # 可能是 create_wakelock 返回了 int 句柄 (某些旧固件行为)
                 # 尝试当做 int 处理
                 pm.wakelock_unlock(obj)
                
            del PowerManager._lock_map[lock_id]
            # print("[PowerManager] Released WakeLock: {}".format(lock_id))
        except Exception as e:
            log_error("[PowerManager] Failed to release lock '{}': {}".format(lock_id, e))
