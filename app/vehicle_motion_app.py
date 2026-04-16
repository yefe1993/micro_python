from service.event_mesh import publish_sync
from service.imu_motion_service import ImuMotionService
from service.vehicle_state_machine_service import VehicleStateMachineService
from usr.utils.logger import log_info


class VehicleMotionApp:
    """
    车辆活动业务应用层：
    - 对齐 PositioningApp 的应用层组织方式
    - 注册模式(Registration Model)下关闭运动检测
    - 非注册模式下开启并运行运动检测与车辆状态机
    """

    def __init__(self):
        self.motion_service = ImuMotionService()
        self.vehicle_state_service = VehicleStateMachineService()
        self._motion_enabled_by_mode = None

    def _should_enable_motion(self):
        try:
            cur_mode = publish_sync("System/GetMode", None)
        except Exception:
            cur_mode = None
        return cur_mode != "Registration Model", cur_mode

    def run_cycle(self):
        should_enable_motion, cur_mode = self._should_enable_motion()
        if (
            self._motion_enabled_by_mode is None
            or self._motion_enabled_by_mode != should_enable_motion
        ):
            try:
                publish_sync("Motion/SetConfig", {"enabled": should_enable_motion})
            except Exception:
                pass
            self._motion_enabled_by_mode = should_enable_motion
            log_info(
                "[VehicleMotionApp] Motion detect {} by mode={}".format(
                    "enabled" if should_enable_motion else "disabled", cur_mode
                )
            )

        if not should_enable_motion:
            return
        self.motion_service.run_cycle()
        self.vehicle_state_service.run_cycle()
