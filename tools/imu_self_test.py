"""
QMA6100P 最小自测工具（不接入主业务流程）。

能力：
1) 设备初始化与芯片识别
2) 连续读取 XYZ 加速度（m/s²）
3) 可选中断注册与状态回调打印
4) 结束时自动释放中断资源并进入低功耗
"""

import utime
import machine
from machine import Pin, I2C

from usr.driver.mobile_detector import QMA6100P
from usr.utils.logger import log_info, log_warn, log_error

# 直接运行脚本时的默认模式：
# - "production": 量产加速度自检
# - "any_motion": Any-motion 中断专项测试
DEFAULT_RUN_MODE = "any_motion"


def _default_irq_cb(status):
    log_info("[IMU_TEST][IRQ] status={}".format(status))


def _prepare_sensor_power():
    """
    尝试按主程序方式给传感器侧上电。
    """
    try:
        machine.io_set_volt(1)
        utime.sleep_ms(100)
    except Exception as e:
        log_warn("[IMU_TEST] io_set_volt failed: {}".format(e))
    try:
        Pin(Pin.GPIO39, Pin.OUT, Pin.PULL_DISABLE, 1)
        utime.sleep_ms(100)
        log_info("[IMU_TEST] sensor power prepared (GPIO39=High)")
        return True
    except Exception as e:
        log_warn("[IMU_TEST] set GPIO39 high failed: {}".format(e))
        return False


def run_imu_self_test(
    sample_count=20,
    interval_ms=200,
    enable_interrupt=False,
    irq_pin=5,
    wakeup=False,
    i2cN=I2C.I2C0,
    group=1,
    enable_power_prepare=True,
):
    """
    执行 IMU 最小自测并返回结果字典。

    :param sample_count: 采样次数
    :param interval_ms: 采样间隔（毫秒）
    :param enable_interrupt: 是否启用中断测试
    :param irq_pin: 中断引脚号
    :param wakeup: 是否走唤醒中断路径
    :param i2cN: I2C 总线号（默认 I2C0）
    :param group: I2C 复用组（默认 1）
    :param enable_power_prepare: 是否先尝试传感器上电
    :return: dict
    """
    res = {
        "ok": False,
        "init_ok": False,
        "interrupt_ok": None,
        "samples_total": 0,
        "samples_ok": 0,
        "last_xyz_ms2": None,
        "errors": [],
        "i2cN": i2cN,
        "group": group,
    }

    if enable_power_prepare:
        _prepare_sensor_power()

    imu = QMA6100P(i2cN=i2cN, group=group)
    try:
        init_ok = imu.init()
        res["init_ok"] = bool(init_ok)
        if not init_ok:
            res["errors"].append("imu_init_failed")
            log_error("[IMU_TEST] init failed")
            return res

        log_info("[IMU_TEST] init ok, chip_id=0x{:02x}".format(imu.chip_id))

        if enable_interrupt:
            imu.set_interrupt_callback(_default_irq_cb)
            imu.configure_interrupt_mode(latch=False, latch_step=False, int_rd_clr=True)
            src_ok = imu.enable_data_ready_interrupt(map_to=QMA6100P.INTMAP.MAP_INT1, enable=True)
            int_ok = imu.pin_int_init(
                intmap=QMA6100P.INTMAP.MAP_INT1,
                active_level=QMA6100P.LOW,
                pin_id=irq_pin,
                wakeup=wakeup,
            )
            res["interrupt_ok"] = bool(int_ok and src_ok)
            if int_ok and src_ok:
                log_info("[IMU_TEST] interrupt init ok (pin={})".format(irq_pin))
            else:
                log_warn(
                    "[IMU_TEST] interrupt init failed (pin={}, source_ok={}, pin_ok={})".format(
                        irq_pin, src_ok, int_ok
                    )
                )
                res["errors"].append("interrupt_init_failed")

        for _ in range(max(1, int(sample_count))):
            xyz = imu.read_acc_xyz_filtered(
                window=3,
                sample_interval_ms=5,
                drop_first_zero=True,
                warmup_discard=1,
            )
            res["samples_total"] += 1
            if isinstance(xyz, list) and len(xyz) == 3:
                res["samples_ok"] += 1
                res["last_xyz_ms2"] = xyz
                log_info(
                    "[IMU_TEST] xyz(m/s^2)=({:.3f}, {:.3f}, {:.3f})".format(
                        xyz[0], xyz[1], xyz[2]
                    )
                )
            else:
                res["errors"].append("read_acc_failed")
                log_warn("[IMU_TEST] read_acc_xyz failed: {}".format(xyz))

            utime.sleep_ms(max(10, int(interval_ms)))

        res["ok"] = res["samples_ok"] > 0
        return res
    except Exception as e:
        res["errors"].append("exception:{}".format(e))
        log_error("[IMU_TEST] exception: {}".format(e))
        return res
    finally:
        try:
            imu.deinit_interrupt(clear_callback=True)
        except Exception:
            pass
        try:
            imu.enable_data_ready_interrupt(enable=False)
            imu.disable_motion_interrupts()
        except Exception:
            pass
        try:
            imu.enter_suspend()
        except Exception:
            pass


def probe_imu(sample_count=5, interval_ms=200):
    """
    自动探测常见 I2C 总线/组组合，返回第一组可用配置。
    """
    combos = []
    for bus_name in ("I2C0", "I2C1"):
        if hasattr(I2C, bus_name):
            bus = getattr(I2C, bus_name)
            for group in (0, 1, 2, 3):
                combos.append((bus_name, bus, group))

    if not combos:
        combos = [("I2C0", I2C.I2C0, 1)]

    for bus_name, bus, group in combos:
        log_info("[IMU_TEST] probe try {} group={}".format(bus_name, group))
        ret = run_imu_self_test(
            sample_count=sample_count,
            interval_ms=interval_ms,
            enable_interrupt=False,
            i2cN=bus,
            group=group,
            enable_power_prepare=True,
        )
        ret["bus_name"] = bus_name
        if ret.get("ok"):
            log_info(
                "[IMU_TEST] probe success: {} group={}".format(bus_name, group)
            )
            return ret

    return {
        "ok": False,
        "errors": ["probe_failed_all_combos"],
        "tried": [{"bus": c[0], "group": c[2]} for c in combos],
    }


def quick_check():
    """快速检查：固定 I2C0/group1，10 次采样，不开中断。"""
    return run_imu_self_test(
        sample_count=10,
        interval_ms=200,
        enable_interrupt=False,
        i2cN=I2C.I2C0,
        group=1,
        enable_power_prepare=True,
    )


def production_check(sample_count=10, interval_ms=200):
    """
    量产检查：
    1) 先固定配置 I2C0/group1 快速检查
    2) 若失败，再自动 probe 兜底定位硬件配置问题
    """
    log_info("[IMU_TEST] production check: fixed config first (I2C0/group=1)")
    ret = run_imu_self_test(
        sample_count=sample_count,
        interval_ms=interval_ms,
        enable_interrupt=False,
        i2cN=I2C.I2C0,
        group=1,
        enable_power_prepare=True,
    )
    ret["mode"] = "fixed"
    if ret.get("ok"):
        return ret

    log_warn("[IMU_TEST] fixed config failed, fallback to probe")
    probed = probe_imu(sample_count=max(3, sample_count // 2), interval_ms=interval_ms)
    probed["mode"] = "probe_fallback"
    return probed


def run_any_motion_test(
    test_seconds=15,
    irq_pin=5,
    i2cN=I2C.I2C0,
    group=1,
    threshold=0x12,
    duration=1,
    debounce_ms=300,
    active_level=QMA6100P.LOW,
    use_wakeup=True,
):
    """
    Any-motion 中断专项测试（建议设备静止 2 秒后再轻微晃动）。
    - threshold 默认 0x08（较灵敏）
    - duration 默认 0（连续 1 个样本超阈值即可触发）
    """
    res = {
        "ok": False,
        "init_ok": False,
        "interrupt_ok": False,
        "trigger_count": 0,
        "last_status": None,
        "errors": [],
        "i2cN": i2cN,
        "group": group,
        "threshold": threshold,
        "duration": duration,
        "debounce_ms": debounce_ms,
        "source": "irq_or_poll",
        "irq_trigger_count": 0,
        "poll_trigger_count": 0,
        "active_level": "LOW" if active_level == QMA6100P.LOW else "HIGH",
        "use_wakeup": bool(use_wakeup),
    }
    _last_trigger_ms = {"v": None}
    _first_trigger_logged = {"v": False}

    _prepare_sensor_power()
    imu = QMA6100P(i2cN=i2cN, group=group)

    def _status_from_raw(raw):
        if not isinstance(raw, list) or len(raw) < 4:
            return None
        s0, s1, s2, s3 = raw[0], raw[1], raw[2], raw[3]
        return {
            "raw": raw,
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

    def _irq_cb(_status):
        # 关键：使用 ext_cb 传入的状态寄存器值，避免二次读寄存器把状态清掉。
        st = _status_from_raw(_status)
        if st is None:
            return
        if st.get("any_motion"):
            now = utime.ticks_ms()
            if (
                _last_trigger_ms["v"] is not None
                and utime.ticks_diff(now, _last_trigger_ms["v"]) < int(debounce_ms)
            ):
                return
            _last_trigger_ms["v"] = now
            res["trigger_count"] += 1
            res["irq_trigger_count"] += 1
            res["last_status"] = st
            if not _first_trigger_logged["v"]:
                axis = st.get("any_motion_axis", {})
                log_info(
                    "[IMU_TEST][ANY_MOT] first trigger axis(x,y,z)=({},{},{}) neg={}".format(
                        1 if axis.get("x") else 0,
                        1 if axis.get("y") else 0,
                        1 if axis.get("z") else 0,
                        1 if axis.get("negative") else 0,
                    )
                )
                _first_trigger_logged["v"] = True

    try:
        init_ok = imu.init()
        res["init_ok"] = bool(init_ok)
        if not init_ok:
            res["errors"].append("imu_init_failed")
            return res

        imu.set_interrupt_callback(_irq_cb)
        imu.configure_interrupt_mode(latch=False, latch_step=False, int_rd_clr=True)
        src_ok = imu.enable_any_motion_interrupt(
            threshold=threshold,
            duration=duration,
            enable_x=True,
            enable_y=True,
            enable_z=True,
            map_to=QMA6100P.INTMAP.MAP_BOTH,
            input_sel_acc=False,
        )
        pin_ok = imu.pin_int_init(
            intmap=QMA6100P.INTMAP.MAP_INT1,
            active_level=active_level,
            pin_id=irq_pin,
            wakeup=use_wakeup,
        )
        res["interrupt_ok"] = bool(src_ok and pin_ok)
        if not res["interrupt_ok"]:
            res["errors"].append("interrupt_init_failed")
            return res

        log_info(
            "[IMU_TEST][ANY_MOT] ready: keep still then shake device ({}s)".format(
                test_seconds
            )
        )
        start_ms = utime.ticks_ms()
        while utime.ticks_diff(utime.ticks_ms(), start_ms) < int(test_seconds * 1000):
            _ = imu.read_acc_xyz_filtered(window=2, sample_interval_ms=5, warmup_discard=0)
            # 轮询兜底：即使 GPIO 中断线未接通，也可验证芯片内部 any-motion 是否触发
            st = imu.read_interrupt_status()
            if st is not None and st.get("any_motion"):
                now = utime.ticks_ms()
                if (
                    _last_trigger_ms["v"] is not None
                    and utime.ticks_diff(now, _last_trigger_ms["v"]) < int(debounce_ms)
                ):
                    utime.sleep_ms(100)
                    continue
                _last_trigger_ms["v"] = now
                res["trigger_count"] += 1
                res["poll_trigger_count"] += 1
                res["last_status"] = st
                if not _first_trigger_logged["v"]:
                    axis = st.get("any_motion_axis", {})
                    log_info(
                        "[IMU_TEST][ANY_MOT] first trigger axis(x,y,z)=({},{},{}) neg={}".format(
                            1 if axis.get("x") else 0,
                            1 if axis.get("y") else 0,
                            1 if axis.get("z") else 0,
                            1 if axis.get("negative") else 0,
                        )
                    )
                    _first_trigger_logged["v"] = True
            utime.sleep_ms(100)

        res["ok"] = res["trigger_count"] > 0
        if not res["ok"]:
            res["errors"].append("any_motion_not_triggered")
        else:
            log_info("[IMU_TEST][ANY_MOT] trigger_count={}".format(res["trigger_count"]))
        return res
    except Exception as e:
        res["errors"].append("exception:{}".format(e))
        return res
    finally:
        try:
            imu.deinit_interrupt(clear_callback=True)
        except Exception:
            pass
        try:
            imu.disable_motion_interrupts()
        except Exception:
            pass
        try:
            imu.enter_suspend()
        except Exception:
            pass


def run_irq_polarity_compare(
    test_seconds_each=12, irq_pin=5, i2cN=I2C.I2C0, group=1, threshold=0x12, duration=1
):
    """
    自动测试 LOW/HIGH 两种中断有效电平，输出推荐值。
    推荐依据：irq_trigger_count（纯硬中断回调次数）更高者优先。
    """
    low_ret = run_any_motion_test(
        test_seconds=test_seconds_each,
        irq_pin=irq_pin,
        i2cN=i2cN,
        group=group,
        threshold=threshold,
        duration=duration,
        debounce_ms=300,
        active_level=QMA6100P.LOW,
        use_wakeup=True,
    )
    utime.sleep_ms(500)
    high_ret = run_any_motion_test(
        test_seconds=test_seconds_each,
        irq_pin=irq_pin,
        i2cN=i2cN,
        group=group,
        threshold=threshold,
        duration=duration,
        debounce_ms=300,
        active_level=QMA6100P.HIGH,
        use_wakeup=True,
    )

    low_irq = int(low_ret.get("irq_trigger_count", 0))
    high_irq = int(high_ret.get("irq_trigger_count", 0))
    if low_irq > high_irq:
        recommended = "LOW"
    elif high_irq > low_irq:
        recommended = "HIGH"
    else:
        recommended = "TIE"

    out = {
        "ok": bool(low_ret.get("ok") or high_ret.get("ok")),
        "recommended_active_level": recommended,
        "low": low_ret,
        "high": high_ret,
    }
    log_info(
        "[IMU_TEST][POLARITY] low_irq={}, high_irq={}, recommend={}".format(
            low_irq, high_irq, recommended
        )
    )
    return out


def main():
    """
    直接运行脚本时执行的入口。
    默认执行 DEFAULT_RUN_MODE 指定的测试。
    """
    if DEFAULT_RUN_MODE == "irq_polarity_compare":
        log_info("[IMU_TEST] start irq_polarity_compare")
        ret = run_irq_polarity_compare(
            test_seconds_each=12,
            irq_pin=5,
            i2cN=I2C.I2C0,
            group=1,
            threshold=0x12,
            duration=1,
        )
    elif DEFAULT_RUN_MODE == "any_motion":
        log_info("[IMU_TEST] start any_motion_test")
        ret = run_any_motion_test(
            test_seconds=15,
            irq_pin=5,
            i2cN=I2C.I2C0,
            group=1,
            threshold=0x12,
            duration=1,
            debounce_ms=300,
            active_level=QMA6100P.LOW,
            use_wakeup=True,
        )
    else:
        log_info("[IMU_TEST] start production_check")
        ret = production_check(sample_count=10, interval_ms=200)
    log_info("[IMU_TEST] done, result={}".format(ret))
    return ret


if __name__ == "__main__" or __name__ == "main":
    main()

