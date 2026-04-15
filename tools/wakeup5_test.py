"""
WAKEUP5 / ExtInt(5) 最小验证脚本（不依赖 IMU）。

目标：
1) 优先验证 pm.WakeUp(5) 回调是否可触发
2) 若 WakeUp 不可用，回退验证 ExtInt(5) 回调
3) 统计回调次数并输出结果
"""

import utime
from machine import ExtInt, Pin

from usr.utils.logger import log_info, log_warn, log_error


def run_wakeup5_test(test_seconds=15, pin_id=5, active_high=False, force_extint=False):
    """
    纯中断回调验证：
    - active_high=False: 低电平有效
    - active_high=True : 高电平有效
    """
    result = {
        "ok": False,
        "mode": None,
        "pin_id": pin_id,
        "active_high": bool(active_high),
        "callback_count": 0,
        "errors": [],
    }

    holder = {"obj": None}

    def _cb(_args):
        result["callback_count"] += 1
        log_info("[WAKEUP5_TEST] callback_count={}".format(result["callback_count"]))

    try:
        try:
            if force_extint:
                raise Exception("force_extint")
            from pm import WakeUp

            irq_mode = WakeUp.IRQ_RISING if active_high else WakeUp.IRQ_FALLING
            pull = WakeUp.PULL_PD if active_high else WakeUp.PULL_PU
            w = WakeUp(pin_id, pull, irq_mode)
            w.set_callback(_cb)
            w.enable()
            holder["obj"] = w
            result["mode"] = "WakeUp"
            log_info("[WAKEUP5_TEST] using WakeUp(pin_id={})".format(pin_id))
        except Exception as e:
            if not force_extint:
                result["errors"].append("WakeUp init failed: {}".format(e))
            irq_mode = ExtInt.IRQ_RISING if active_high else ExtInt.IRQ_FALLING
            pull = ExtInt.PULL_PD if active_high else ExtInt.PULL_PU
            ext = ExtInt(pin_id, irq_mode, pull, _cb)
            ext.enable()
            holder["obj"] = ext
            result["mode"] = "ExtInt"
            log_warn("[WAKEUP5_TEST] fallback ExtInt(pin_id={})".format(pin_id))

        try:
            idle = Pin(pin_id, Pin.IN, Pin.PULL_DISABLE).value()
        except Exception:
            idle = None
        log_info(
            "[WAKEUP5_TEST] armed mode={}, idle_level={}, test_seconds={}".format(
                result["mode"], idle, test_seconds
            )
        )
        log_info("[WAKEUP5_TEST] please toggle WAKEUP5 line now")

        start = utime.ticks_ms()
        while utime.ticks_diff(utime.ticks_ms(), start) < int(test_seconds * 1000):
            utime.sleep_ms(100)

        result["ok"] = result["callback_count"] > 0
        if not result["ok"]:
            result["errors"].append("no_callback_triggered")
        return result
    except Exception as e:
        result["errors"].append("exception: {}".format(e))
        log_error("[WAKEUP5_TEST] exception: {}".format(e))
        return result
    finally:
        try:
            if holder["obj"] is not None:
                holder["obj"].disable()
        except Exception:
            pass


def run_wakeup5_matrix(test_seconds=10, pin_id=5):
    """
    一次性跑 4 组：
    1) WakeUp + LOW
    2) WakeUp + HIGH
    3) ExtInt + LOW
    4) ExtInt + HIGH
    """
    out = {}
    out["wakeup_low"] = run_wakeup5_test(
        test_seconds=test_seconds, pin_id=pin_id, active_high=False, force_extint=False
    )
    utime.sleep_ms(300)
    out["wakeup_high"] = run_wakeup5_test(
        test_seconds=test_seconds, pin_id=pin_id, active_high=True, force_extint=False
    )
    utime.sleep_ms(300)
    out["extint_low"] = run_wakeup5_test(
        test_seconds=test_seconds, pin_id=pin_id, active_high=False, force_extint=True
    )
    utime.sleep_ms(300)
    out["extint_high"] = run_wakeup5_test(
        test_seconds=test_seconds, pin_id=pin_id, active_high=True, force_extint=True
    )
    return out


def main():
    log_info("[WAKEUP5_TEST] start")
    ret = run_wakeup5_matrix(test_seconds=8, pin_id=5)
    log_info("[WAKEUP5_TEST] done, result={}".format(ret))
    return ret


if __name__ == "__main__" or __name__ == "main":
    main()

