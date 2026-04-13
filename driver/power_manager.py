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
            
            
            mode = 1 if enable else 0
            pm.autosleep(mode)
            log_info(
                "[PowerManager] Auto-sleep set to: {}".format("ON" if enable else "OFF")
            )
        except Exception as e:
            log_error("[PowerManager] Failed to set auto-sleep: {}".format(e))

    @staticmethod
    def acquire_wakelock(lock_id):
        """
        申请唤醒锁
        :param lock_id: 锁的唯一标识 (str)
        """
        if lock_id in PowerManager._lock_map:
            
            return

        try:
            
            if hasattr(pm, "create_wakelock"):
                
                try:
                    l = pm.create_wakelock(lock_id, len(lock_id))
                    
                    if isinstance(l, int):
                        pm.wakelock_lock(l)
                        PowerManager._lock_map[lock_id] = l
                    else:
                        l.lock()
                        PowerManager._lock_map[lock_id] = l
                except AttributeError:
                    
                    
                    
                    
                    
                    pass
                except Exception as sub_e:
                    
                    raise sub_e
            else:
                
                
                lock_int = hash(lock_id) % 100
                pm.wakelock_lock(lock_int)
                PowerManager._lock_map[lock_id] = lock_int

            

        except Exception as e:
            
            
            
            log_error(
                "[PowerManager] Failed to acquire lock '{}': {}".format(lock_id, e)
            )
            
            try:
                if lock_id not in PowerManager._lock_map:
                    pm.wakelock_lock(0)  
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
                
                pm.wakelock_unlock(obj)
            elif hasattr(obj, "unlock"):
                
                obj.unlock()
                
            else:
                
                
                pm.wakelock_unlock(obj)

            del PowerManager._lock_map[lock_id]
            
        except Exception as e:
            log_error(
                "[PowerManager] Failed to release lock '{}': {}".format(lock_id, e)
            )
