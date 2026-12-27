#!/usr/bin/env python3
"""检查固件角色隔离，以及清单、编译数据库和实际链接输入的一致性。"""
import argparse
import json
from pathlib import Path
import re
import shlex
import subprocess

COMMISSIONING_CHASSIS_COMMANDS = {
    "CommissioningChassisCmdInit",  # 登记受限人工话题。
    "CommissioningChassisCmdTask",  # 发布受限人工目标。
    "RobotStopCommissioningCommand",  # 任务故障时撤销人工话题和许可。
}
COMMISSIONING_FRICTION_ACTUATORS = {"CommissioningFrictionInit", "CommissioningFrictionTask", "RobotStopCommissioningFriction", "DJIMotorInit", "DJIMotorControl"}
COMMISSIONING_LOADER_ACTUATORS = {"CommissioningLoaderInit", "CommissioningLoaderTask", "RobotStopCommissioningLoader", "DJIMotorInit", "DJIMotorControl"}
COMMISSIONING_VEHICLE_COMMANDS = {"CommissioningVehicleCmdInit", "CommissioningVehicleCmdTask", "RobotStopCommissioningVehicleCommand"}
ACTUATORS = {
    "ChassisInit", "GimbalInit", "ShootInit", "RobotCMDInit",
    "ChassisTask", "GimbalTask", "ShootTask", "RobotCMDTask",
    "DJIMotorInit", "DJIMotorControl", "LKMotorInit", "LKMotorControl",
    "HTMotorInit", "HTMotorControlInit", "DMMotorInit", "DMMotorControlInit",
    "XMMotorInit", "XMMotorControlInit", "ServoInit", "ServoSetAngle",
} | COMMISSIONING_CHASSIS_COMMANDS | COMMISSIONING_VEHICLE_COMMANDS | COMMISSIONING_LOADER_ACTUATORS | COMMISSIONING_FRICTION_ACTUATORS
COMMISSIONING_CHASSIS_ACTUATORS = {
    "ChassisInit", "ChassisTask", "DJIMotorInit", "DJIMotorControl",
} | COMMISSIONING_CHASSIS_COMMANDS
COMMISSIONING_GIMBAL_ACTUATORS = {
    "GimbalInit", "GimbalTask", "DJIMotorInit", "DJIMotorControl",
    "DMMotorInit", "DMMotorControlInit", "DMMotorEnable", "DMMotorStop", "DMMotorSetRef",
    "CommissioningGimbalCmdTask",
}
COMMISSIONING_VISION_GIMBAL_ACTUATORS = (COMMISSIONING_GIMBAL_ACTUATORS - {"CommissioningGimbalCmdTask"}) | {
    "CommissioningVisionGimbalCmdInit", "CommissioningVisionGimbalCmdTask",
    "RobotStopCommissioningVisionGimbalCommand",
}
COMMISSIONING_VEHICLE_ACTUATORS = (COMMISSIONING_GIMBAL_ACTUATORS - {"CommissioningGimbalCmdTask"}) | {
    "ChassisInit", "ChassisTask", "CommissioningVehicleCmdInit", "CommissioningVehicleCmdTask",
    "RobotStopCommissioningVehicleCommand"}
# 两种整车版共用遥控底盘、云台和命令入口。另一个人工整车版才需要原有机构驱动。
COMMISSIONING_INTEGRATED_VISION_ACTUATORS = (COMMISSIONING_VEHICLE_ACTUATORS - COMMISSIONING_VEHICLE_COMMANDS) | {
    "CommissioningIntegratedCmdInit", "CommissioningIntegratedCmdTask", "RobotStopCommissioningIntegratedCommand",
}
COMMISSIONING_INTEGRATED_ACTUATORS = (COMMISSIONING_INTEGRATED_VISION_ACTUATORS |
    (COMMISSIONING_FRICTION_ACTUATORS - {"CommissioningFrictionTask"}) |
    {"CommissioningFrictionExternalStep", "CommissioningFrictionExternalNeedsPermit", "CommissioningFrictionExternalSuspend"})
# 旧视觉发射入口在新构建中没有合法用途，也要能检出混用的旧目标文件。
ACTUATORS |= COMMISSIONING_INTEGRATED_ACTUATORS | COMMISSIONING_VISION_GIMBAL_ACTUATORS | {"CommissioningFrictionExternalVisionStep"}
CONSUMERS = {"CANProcessRx", "USARTProcessRx", "USBTransportProcessRx", "USBTransportProcess", "MotorControlTask"}
ROLE_INITIALIZERS = {
    "single": {"ChassisInit", "GimbalInit", "ShootInit", "RobotCMDInit"},
    "chassis": {"ChassisInit"},
    "gimbal": {"GimbalInit", "ShootInit", "RobotCMDInit"},
}
ROLE_FORBIDDEN = {
    "single": set(),
    "chassis": {"GimbalInit", "ShootInit", "RobotCMDInit", "GimbalTask", "ShootTask", "RobotCMDTask"},
    "gimbal": {"ChassisInit", "ChassisTask"},
}
OPTIONAL_SOURCES = {
    "framework/modules/algorithm/RLS.c",
    # 旧版板间格式没有来源时间和序号，只保留源码供历史查阅。
    "framework/modules/communication/legacy/can_comm.c",
    "framework/modules/communication/hc05/HC05.c", "framework/modules/sensors/ist8310/ist8310.c", "framework/modules/display/oled/oled.c",
    # 以下三份旧版占位源只留设计说明；即使误复制回原路径也不允许编进固件。
    "modules/unicomm/unicomm.c",
    "framework/modules/sensors/tfmini_plus/tfminiplus.c",
    "modules/motor/DRmotor/drmotor.c", "modules/motor/step_motor/step_motor.c",
    "framework/modules/experimental/motor/xm/xmmotor.c",
    "framework/modules/motor/servo/servo_motor.c",
    "framework/platform/mc02/cubemx/Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT_printf.c",
    "docs/history/seasky/seasky_protocol.c",
}
# DSP 与启动汇编由 CMake 按固定平台依赖单独加入，不属于业务源码清单。
DSP_SOURCES = {
    "framework/platform/mc02/cubemx/Middlewares/Third_Party/CMSIS-DSP-1.7.0/Source/CommonTables/arm_common_tables.c",
    "framework/platform/mc02/cubemx/Middlewares/Third_Party/CMSIS-DSP-1.7.0/Source/FastMathFunctions/arm_sin_f32.c",
    "framework/platform/mc02/cubemx/Middlewares/Third_Party/CMSIS-DSP-1.7.0/Source/FastMathFunctions/arm_cos_f32.c",
    "framework/platform/mc02/cubemx/Middlewares/Third_Party/CMSIS-DSP-1.7.0/Source/MatrixFunctions/arm_mat_init_f32.c",
    "framework/platform/mc02/cubemx/Middlewares/Third_Party/CMSIS-DSP-1.7.0/Source/MatrixFunctions/arm_mat_add_f32.c",
    "framework/platform/mc02/cubemx/Middlewares/Third_Party/CMSIS-DSP-1.7.0/Source/MatrixFunctions/arm_mat_sub_f32.c",
    "framework/platform/mc02/cubemx/Middlewares/Third_Party/CMSIS-DSP-1.7.0/Source/MatrixFunctions/arm_mat_mult_f32.c",
    "framework/platform/mc02/cubemx/Middlewares/Third_Party/CMSIS-DSP-1.7.0/Source/MatrixFunctions/arm_mat_trans_f32.c",
    "framework/platform/mc02/cubemx/Middlewares/Third_Party/CMSIS-DSP-1.7.0/Source/MatrixFunctions/arm_mat_inverse_f32.c",
}
# 数值适配器编入DSP静态库，单独列出以免误认作厂商源码或漏登记的业务源码。
NUMERIC_ADAPTER_SOURCES = {
    "framework/modules/algorithm/backends/cmsis/fast_trig_cmsis.c",  # 快速三角函数的CMSIS-DSP后端。
    "framework/modules/algorithm/backends/cmsis/dsp_matrix.c",  # 矩阵接口的CMSIS-DSP后端。
}
# 姿态适配及可选上游实现各自使用独立的窄头路径。
ATTITUDE_ADAPTER_SOURCE = "framework/modules/algorithm/attitude_filter.c"
FUSION_SOURCE = "framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion/FusionAhrs.c"
# 这些源文件编入无芯片／RTOS 头路径的框架对象目标，仍属于车型源码清单。
PORTABLE_FRAMEWORK_SOURCES = {
    "framework/runtime/safety/robot_control_policy.c",  # 整车安全管理共用的三模式策略。
    "framework/runtime/startup/platform_startup_wait.c",  # 启动前的固定期限和检查次数。
    "framework/runtime/startup/platform_clock_guard.c",  # 主时钟配置的固定期限和停表兜底。
    "framework/runtime/tasks/platform_periodic.c",  # 周期和完成时限只用标准 C，不依赖 RTOS 头。
    "framework/runtime/startup/init_diagnostic.c",  # 初始化结果及事件记录。
    "framework/runtime/health/vehicle_health.c",  # 整车健康信息采集和发布。
    "application/diagnostics/vehicle_health_diag.c",  # 只读诊断应答。
    "framework/runtime/startup/pre_scheduler.c",  # 调度前复位与周期监控预检。
    "application/robot.c",  # 整车启动和周期协调。
    "framework/runtime/config/vehicle_validation.c",  # 车型配置读取与参数校验。
    "framework/runtime/composition/module_plan.c",  # 模块依赖和启动结果。
    "framework/runtime/composition/vehicle_selection.c",  # 车型身份和启动计划。
    "vehicle/sentinel_robot/sentinel_config.c",  # 哨兵静态配置。
    "framework/runtime/monitoring/daemon.c",  # 来源状态和事件队列。
    "framework/runtime/monitoring/daemon_event_task.c",  # 来源事件任务入口。
    "framework/runtime/messaging/message_center.c",  # 消息目录和有界队列。
    "framework/runtime/safety/robot_safety.c",  # 整车许可与故障管理。
    "framework/runtime/safety/can_recovery.c",  # 核心反馈与新命令恢复条件。
}
# 可选文件只有被车型清单选中时才进入独立框架目标。
OPTIONAL_PORTABLE_FRAMEWORK_SOURCES = {
    "application/diagnostics/vision/vision_protocol_observer.c",  # 仅协议观察配置选择，不要求运动固件编入。
    "application/diagnostics/vision/vision_smc_observer.c",  # 只允许独立的无执行器滑模试算版。
    "vehicle/sentinel_robot/sentinel_chassis_config.c",  # 实测底盘几何、限值与人工映射。
    "framework/modules/input/std_cmd.c",  # 人工 SI 意图及来源期限。
    "framework/modules/input/std_cmd_remote.c",  # 遥控与键盘输入映射。
    "application/cmd/commissioning/commissioning_loader.c",
    "application/cmd/commissioning/commissioning_friction.c",
    "application/cmd/vehicle/commissioning_integrated_cmd.c",
    "application/cmd/vehicle/integrated_rc_mode.c",
    "application/cmd/vehicle/commissioning_vehicle_cmd.c",
    "application/cmd/vehicle/commissioning_vehicle_plan.c",
    "application/cmd/robot_manual_motion.c",  # 人工目标到旧应用单位的转换。
    "framework/modules/algorithm/QuaternionEKF.c",  # 四元数姿态估计。
    "framework/modules/algorithm/controller.c",  # 通用 PID 计算。
    "framework/common/checksum/crc.c",  # 软件 CRC。
    "framework/modules/algorithm/kalman_filter.c",  # 卡尔曼滤波。
    "framework/modules/algorithm/math_utils.c",  # 标量数值工具。
    "framework/modules/algorithm/sample_filter.c",  # 采样滤波。
    "framework/modules/algorithm/vector3.c",  # 三维向量工具。
    "application/vision/vision_control.c",  # 视觉控制命令换算。
    "framework/modules/communication/vision/vision_protocol.c",  # SP 帧解析。
    "framework/modules/experimental/power/power_manager.c",  # 功率管理占位。
    "framework/modules/communication/can/can_topic_wire.c",  # 帧编码与校验。
    "framework/modules/communication/can/can_topic_transport.c",  # 分片传输。
    "framework/modules/communication/can/can_topic_bridge.c",  # 话题桥接。
    "framework/modules/communication/can/can_topic_link.c",  # 逻辑 CAN 端点绑定。
    "framework/modules/communication/can/can_time_sync.c",  # 板间对时。
    "framework/modules/communication/time_sync/time_mapping.c",  # 跨设备时钟映射。
    "framework/modules/communication/referee/referee_UI.c",  # 裁判图形编码及发送状态。
    "framework/modules/communication/referee/referee_task.c",  # 裁判界面状态和字段更新。
    "framework/modules/communication/referee/referee_tx_budget.c",  # 裁判发送额度计算。
    "application/diagnostics/bench/referee_bench.c",  # 禁热裁判诊断的有限发送流程。
    "framework/modules/communication/referee/rm_referee.c",  # 裁判协议解析及逻辑串口接入。
    "framework/modules/remote/remote_control.c",  # 遥控输入解析及逻辑串口接入。
    "framework/modules/remote/remote_safety.c",  # 遥控安全手势处理。
    "application/vision/master_process.c",  # 上位机业务协议及传输状态。
    "vehicle/sentinel_robot/imu_mount.c", "application/vision/ins_telemetry.c",
    "framework/modules/imu/ins_task.c",  # IMU 采样与姿态业务。
    "framework/modules/imu/imu_heater.c",  # 温控策略及逻辑模拟资源。
    "framework/modules/sensors/bmi088/bmi088.c",  # BMI088 采样与标定通过框架接口访问平台。
    "application/diagnostics/bench/remote_bench.c",  # 裸板遥控诊断。
    "framework/modules/communication/vision/vision_protocol_v2.c",  # V2 协议编解码。
    "application/chassis/chassis_motion.c",  # 模式、坐标和轮速目标计算。
    "application/diagnostics/chassis_motion_diag.c",  # 受限底盘只读串口反馈。
    "application/cmd/commissioning/commissioning_chassis_cmd.c",  # 受限底盘专用人工命令。
    "application/chassis/chassis_input_validation.c",  # 受限底盘人工配置预检。
    "framework/modules/kinematics/chassis_kinematics.c",  # 轮组几何和运动映射。
    "framework/modules/kinematics/mecanum.c",  # 麦轮几何适配。
    "framework/modules/kinematics/omni.c",  # 全向轮几何适配。
    "application/topics/chassis_topic_codec.c",  # 底盘话题编解码。
    "application/topics/robot_topics.c",  # 车型话题目录。
    "application/diagnostics/robot_topics_diag.c",  # 话题统计查询。
    "application/topics/robot_can_bridge.c",  # 双板话题与 CAN 适配。
    "framework/modules/motor/dji/dji_motor.c",  # DJI 逻辑端点、控制和反馈。
    "framework/modules/motor/dji/dji_motor_control_config.c",  # DJI 控制来源的配置检查。
    "framework/modules/motor/lk/LK9025.c",  # LK 逻辑端点和分组发送。
    "framework/modules/motor/ht/HT04.c",  # HT 逻辑端点和控制。
    "framework/runtime/tasks/motor_task.c",  # 通信派发顺序及电机周期调用。
    "framework/modules/motor/motor_feedback.c",  # 电机能力及反馈换算。
    "framework/modules/motor/motor_pid.c",  # 电机 PID 周期控制。
    "framework/runtime/monitoring/task_monitor.c",  # 任务期限和故障处理策略。
    "framework/modules/alarm/robot_alarm.c",  # 告警协调与状态发布。
    "framework/modules/alarm/robot_alarm_policy.c",  # 告警仲裁和灯声节奏。
    "framework/modules/alarm/buzzer.c",  # 音符到频率的转换。
    "framework/modules/alarm/led.c",  # RGB 输出状态和发送推进。
    "framework/runtime/startup/alarm_startup.c",  # 依据模块计划处理告警降级。
    "framework/runtime/startup/log_startup.c",  # 日志出口的核心／辅助分类。
    "framework/runtime/can/robot_can_capacity.c",  # 注册前检查 CAN 过滤器容量。
    "framework/runtime/can/robot_can_guard.c",  # 诊断后传播总线隔离影响。
    "framework/runtime/can/robot_can_runtime.c",  # 按车型核心依赖通知运行期总线故障。
    "framework/runtime/can/robot_can_motor_recovery.c",  # 核对车型核心电机的恢复反馈。
    "framework/runtime/can/robot_can_recovery_coordinator.c",  # 组合单板人工输入和核心反馈的恢复检查。
    "framework/runtime/supervision/robot_control_feedback.c",  # 逐台核对来源，按用途交付反馈期限。
    "framework/runtime/supervision/robot_control_feedback_runtime.c",  # 启动时绑定并在周期中提交反馈。
    "framework/runtime/can/robot_can_requirements.c",  # 统计车型声明的设备需求。
    "framework/runtime/supervision/robot_param_guard.c",  # 参数维护与温控、监控的配合。
    "framework/runtime/supervision/robot_power.c",  # 受控电源阶段及模块失败传播。
    "framework/runtime/tasks/robot_task.c",  # 常驻任务的周期调用和监控。
    "framework/runtime/startup/ins_startup.c",  # 姿态初始化结果及核心／辅助故障处理。
    "framework/runtime/startup/robot_startup.c",  # 调度器运行后的启动协调和任务放行。
    "framework/runtime/tasks/robot_monitor_plan.c",  # 车型依赖到任务监控的映射。
    "application/gimbal/gimbal.c",  # 云台命令和反馈。
    "application/gimbal/gimbal_pitch.c",
    "application/diagnostics/sentry_pitch_record.c",  # 综合视觉版的 DTCM 记录器不依赖板级驱动。
        "framework/modules/control/gimbal_smc.c",  # 达妙 pitch 外部 IMU 闭环。
    "application/gimbal/gimbal_follow.c",  # 双 yaw 精瞄与追中计算。
    "vehicle/sentinel_robot/gimbal_input.c", "application/gimbal/gimbal_input_validation.c",  # 云台调试人工输入参数。
    "application/cmd/commissioning/commissioning_gimbal_cmd.c",  # 云台调试命令入口。
    "application/cmd/commissioning/commissioning_vision_gimbal_cmd.c",  # 禁火视觉云台命令入口。
    "application/shoot/shoot.c",  # 发射命令和拨弹控制。
    "application/chassis/chassis.c",  # 底盘命令和电机控制。
    "application/cmd/robot_cmd.c",  # 遥控、视觉与控制命令。
    "framework/runtime/monitoring/runtime_stats.c",  # 独立运行统计。
    "framework/runtime/tasks/robot_task_create.c",  # 按车型配置创建任务。
}
ASSEMBLY_SOURCES = {
    "framework/platform/mc02/startup/startup_stm32h723xx.s",
    "framework/platform/mc02/cubemx/Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT_ASM_ARMv7M.s",
}
STARTUP_DIAGNOSTICS = {
    "RobotInit", "InitDiagnosticReportFailure", "InitDiagnosticHeartbeat",
    "init_diagnostic_snapshot",
}

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf", type=Path)
    parser.add_argument("--profile", choices=("bench_safe", "commissioning", "robot"), required=True)
    parser.add_argument("--commissioning-target", choices=("observe", "chassis", "gimbal", "vision_gimbal", "both", "loader", "friction", "shooter", "integrated", "integrated_vision"), default="observe")
    parser.add_argument("--role", choices=("single", "chassis", "gimbal"), default="single")
    parser.add_argument("--vision-transport", choices=("usb", "uart"), default="usb")
    parser.add_argument("--ui-disabled", action="store_true", help="确认裁判UI源码未进入本配置")
    parser.add_argument("--build-dir", type=Path, help="检查源码清单、编译数据库和 Ninja 链接输入")
    parser.add_argument("--nm", default="arm-none-eabi-nm")
    parser.add_argument("--rc-diagnostics", action="store_true")
    parser.add_argument("--referee-diagnostics", action="store_true")
    parser.add_argument("--usb-diagnostics", action="store_true")
    parser.add_argument("--motor-ident", action="store_true", help="确认只读电机识别固件不含控制入口")
    args = parser.parse_args()
    integrated_vision_commissioning = args.profile == "commissioning" and args.commissioning_target == "integrated_vision"
    integrated_commissioning = args.profile == "commissioning" and args.commissioning_target in ("integrated", "integrated_vision")
    shooter_commissioning = args.profile == "commissioning" and args.commissioning_target == "shooter"
    friction_commissioning = args.profile == "commissioning" and args.commissioning_target in ("friction", "shooter")
    loader_commissioning = args.profile == "commissioning" and args.commissioning_target == "loader"
    vehicle_commissioning = args.profile == "commissioning" and args.commissioning_target in ("both", "integrated", "integrated_vision")
    chassis_commissioning = args.profile == "commissioning" and args.commissioning_target == "chassis"
    gimbal_commissioning = args.profile == "commissioning" and args.commissioning_target == "gimbal"
    vision_gimbal_commissioning = args.profile == "commissioning" and args.commissioning_target == "vision_gimbal"
    if args.commissioning_target != "observe" and args.profile != "commissioning":
        parser.error("commissioning target requires the commissioning profile")
    if chassis_commissioning and args.rc_diagnostics:
        parser.error("remote observation cannot be included in the commissioning chassis profile")
    if args.usb_diagnostics and (args.profile != "bench_safe" or args.role != "single" or
                                args.vision_transport != "usb" or "_usbtest_" not in args.elf.name or
                                args.rc_diagnostics or args.referee_diagnostics):
        parser.error("USB diagnostics require the separate named bench_safe/single/usb artifact")
    if args.referee_diagnostics and (args.profile != "bench_safe" or "_refdiag_" not in args.elf.name or args.rc_diagnostics):
        parser.error("referee diagnostics require the separate named bench_safe artifact")
    if args.rc_diagnostics and (args.profile not in ("bench_safe", "commissioning") or "rcdiag" not in args.elf.name):
        parser.error("remote diagnostics require the named non-actuating diagnostic artifact")
    if args.motor_ident and (args.profile != "bench_safe" or args.role != "single" or "_ident_" not in args.elf.name or
                             args.rc_diagnostics or args.referee_diagnostics or args.usb_diagnostics):
        parser.error("motor identification requires the separate named bench_safe/single artifact")
    expected_suffix = ("_commissioning_integrated_vision.elf" if integrated_vision_commissioning else "_commissioning_vision_gimbal.elf" if vision_gimbal_commissioning else "_commissioning_integrated.elf" if integrated_commissioning else "_commissioning_shooter.elf" if shooter_commissioning else "_commissioning_friction.elf" if friction_commissioning else "_commissioning_loader.elf" if loader_commissioning else
                       "_commissioning_vehicle.elf" if vehicle_commissioning else
                       "_commissioning_chassis.elf" if chassis_commissioning else
                       "_commissioning_gimbal.elf" if gimbal_commissioning else
                       "_commissioning_observe_rcdiag.elf" if args.rc_diagnostics
                       else "_commissioning_observe.elf") if args.profile == "commissioning" else "_" + args.profile + ".elf"
    if not args.elf.name.endswith(expected_suffix):
        parser.error("ELF output name does not match the requested profile")
    if args.profile in ("bench_safe", "commissioning") and args.role != "single":
        parser.error("non-actuating profiles only support the single board role")
    result = subprocess.run([args.nm, "-C", str(args.elf)], capture_output=True, text=True, check=True, timeout=15)
    symbols = {line.split()[-1] for line in result.stdout.splitlines() if len(line.split()) >= 3}
    functions = {line.split()[-1] for line in result.stdout.splitlines() if len(line.split()) >= 3 and line.split()[-2] in ("T", "t")}
    missing = CONSUMERS - functions
    smc_observer = args.elf.name.endswith("_smc_observer_bench_safe.elf")
    if smc_observer:
        if (args.profile, args.role, args.vision_transport) != ("bench_safe", "single", "usb"):
            parser.error("SMC observer requires bench_safe/single/usb")
        missing |= {"VisionProtocolObserverReceive", "VisionSmcObserverStep", "GimbalSmcUpdateTrajectory"} - functions
        missing |= {"vision_protocol_observer", "vision_smc_observer"} - symbols
    elif {"VisionSmcObserverStep", "vision_smc_observer"} & symbols:
        raise SystemExit("non-diagnostic firmware contains the SMC observer")
    if (args.profile == "robot" or chassis_commissioning) and "MotorTaskRunScheduled" in functions:
        missing.discard("MotorControlTask")  # 分开拍点的正式电机任务仍独占通信派发。
    if friction_commissioning:
        missing -= {"USBTransportProcess", "USBTransportProcessRx"}
        missing |= (COMMISSIONING_FRICTION_ACTUATORS | {"RobotCommissioningFrictionCycle"}) - functions
    elif loader_commissioning:
        missing -= {"USBTransportProcess", "USBTransportProcessRx"}
        missing |= (COMMISSIONING_LOADER_ACTUATORS | {"RobotCommissioningLoaderCycle"}) - functions
    elif vehicle_commissioning:
        if not integrated_vision_commissioning:
            missing -= {"USBTransportProcess", "USBTransportProcessRx"}
        allowed_vehicle = COMMISSIONING_INTEGRATED_VISION_ACTUATORS if integrated_vision_commissioning else COMMISSIONING_INTEGRATED_ACTUATORS if integrated_commissioning else COMMISSIONING_VEHICLE_ACTUATORS
        missing |= (allowed_vehicle | {"RobotCommissioningVehicleCycle",
                    "RobotCanRuntimeInstall", "ChassisMotionDiagnosticInit"}) - functions
        if integrated_vision_commissioning:
            # 不能拿只收包的诊断镜像或不含轨迹控制的旧镜像冒充跟踪版。
            missing |= {"VisionInit", "VisionSend", "MX_USB_DEVICE_Init", "CommissioningIntegratedVisionSend",
                        "VisionControlBuildGimbalCommand", "GimbalPitchUpdateTrajectory",
                        "GimbalSmcUpdateTrajectory"} - functions
        if "StartCHASSISTASK" in functions:
            raise SystemExit("vehicle commissioning must keep both controls in the same 1ms pipeline")
    elif chassis_commissioning:
        missing -= {"USBTransportProcess", "USBTransportProcessRx"}  # 不启动或派发上位机链路。
        missing |= (COMMISSIONING_CHASSIS_ACTUATORS |
                    {"MotorTaskRunScheduled", "StartCHASSISTASK", "RobotCanRuntimeInstall",
                     "ChassisMotionDiagnosticInit"}) - functions
    elif vision_gimbal_commissioning:
        missing |= (COMMISSIONING_VISION_GIMBAL_ACTUATORS |
                    {"VisionInit", "VisionSend", "MX_USB_DEVICE_Init", "RobotCommissioningGimbalCycle"}) - functions
    elif "ChassisMotionDiagnosticInit" in functions:
        raise SystemExit("chassis motion diagnostic must only be linked into commissioning/chassis")
    # 当前工程用 ELF 文件名和 CMake 选择报告标识配置；旧的全局标记从未由源码定义。
    missing |= STARTUP_DIAGNOSTICS - symbols
    if integrated_commissioning:
        missing |= {"integrated_ready_diag"} - symbols
        if integrated_vision_commissioning:
            missing |= {"sentry_pitch_ring", "integrated_vision_selected_diag"} - symbols
        else:
            missing |= {"shooter_loader_motor", "shooter_loader_ref_diag"} - symbols
    if args.profile == "robot":
        missing |= ROLE_INITIALIZERS[args.role] - functions
    if args.usb_diagnostics:
        missing |= {"USBTransportDiagnosticPoll", "USBTransportDiagnosticSuppressCompletion"} - functions
        missing |= {"usb_diagnostic_record"} - symbols
    elif "usb_diagnostic_record" in symbols:
        raise SystemExit("normal profile contains USB fault-injection diagnostics")
    legacy_usb = {"USBTransmit", "USBInit", "CDC_Transmit_HS", "CDCInitRxbufferNcallback"} & functions
    if legacy_usb:
        raise SystemExit(f"legacy borrowed USB interface remains linked: {sorted(legacy_usb)}")
    if args.rc_diagnostics:
        missing |= {"RemoteControlInit", "RemoteBenchInit", "RemoteBenchTask", "RemoteSafetyGesturesUpdate"} - functions
        missing |= {"remote_control_diag", "usart_rx_oversize_total"} - symbols
    if args.referee_diagnostics:
        missing |= {"RefereeBenchInit", "RefereeBenchTask", "RefereeInit", "RefereeSubmit", "referee_bench_diag"} - symbols
    elif "referee_bench_diag" in symbols:
        raise SystemExit("normal profile contains automatic referee diagnostic traffic")
    if args.motor_ident:
        missing |= {"MotorIdentInit", "MotorIdentTask"} - functions
        missing |= {"motor_ident_record"} - symbols
    elif "motor_ident_record" in symbols:
        raise SystemExit("normal profile contains the motor identification record")
    if friction_commissioning:
        forbidden = ((ACTUATORS-COMMISSIONING_FRICTION_ACTUATORS) | {"VisionInit", "VisionSend", "RemoteBenchTask", "CommissioningGimbalCmdTask"}) & functions
    elif loader_commissioning:
        forbidden = ((ACTUATORS-COMMISSIONING_LOADER_ACTUATORS) | {"VisionInit", "VisionSend", "RemoteBenchTask", "CommissioningGimbalCmdTask"}) & functions
    elif vehicle_commissioning:
        allowed_vehicle = COMMISSIONING_INTEGRATED_VISION_ACTUATORS if integrated_vision_commissioning else COMMISSIONING_INTEGRATED_ACTUATORS if integrated_commissioning else COMMISSIONING_VEHICLE_ACTUATORS
        forbidden = ((ACTUATORS - allowed_vehicle) |
                     ({"RemoteBenchTask", "ShootInit", "ShootTask"} if integrated_vision_commissioning else {"VisionInit", "VisionSend", "RemoteBenchTask", "ShootInit", "ShootTask"}) |
                     {"RobotCMDInit", "RobotCMDTask", "CommissioningGimbalCmdTask"}) & functions
    elif chassis_commissioning:
        forbidden = ((ACTUATORS - COMMISSIONING_CHASSIS_ACTUATORS) |
                     {"VisionInit", "VisionSend", "MX_USB_DEVICE_Init", "USBTransportProcess",
                      "USBTransportProcessRx", "RemoteBenchTask"}) & functions  # 仅链接人工底盘控制。
    elif vision_gimbal_commissioning:
        forbidden = ((ACTUATORS - COMMISSIONING_VISION_GIMBAL_ACTUATORS) |
                     {"ChassisInit", "ChassisTask", "ShootInit", "ShootTask", "RobotCMDInit",
                      "RobotCMDTask", "CommissioningGimbalCmdTask", "RemoteBenchTask"}) & functions
    elif gimbal_commissioning:
        forbidden = ((ACTUATORS - COMMISSIONING_GIMBAL_ACTUATORS) |
                     {"VisionInit", "VisionSend", "RemoteBenchTask", "ChassisInit", "ChassisTask",
                      "ShootInit", "ShootTask", "RobotCMDInit", "RobotCMDTask"}) & functions
    elif args.motor_ident:
        forbidden = (ACTUATORS - {"DJIMotorInit"}) & functions  # 识别固件只允许登记，不允许任何控制入口。
    elif args.profile in ("bench_safe", "commissioning"):
        forbidden = ACTUATORS & functions
    else:
        forbidden = (ROLE_FORBIDDEN[args.role] | COMMISSIONING_CHASSIS_COMMANDS) & functions
    if not friction_commissioning and not integrated_commissioning:
        forbidden |= {"CommissioningFrictionInit", "CommissioningFrictionTask", "RobotStopCommissioningFriction"} & functions
    if not loader_commissioning:
        forbidden |= {"CommissioningLoaderInit", "CommissioningLoaderTask", "RobotStopCommissioningLoader"} & functions
    if integrated_vision_commissioning:
        forbidden |= {"shooter_loader_motor", "shooter_loader_ref_diag", "friction_test_on_diag",
                      "VisionControlBuildShootCommand", "VisionControlSelectShootCommand",
                      "VisionControlBuildRemoteShootCommand", "VisionControlBuildMouseKeyShootCommand"} & symbols
    if shooter_commissioning:
        missing |= {"shooter_loader_motor", "shooter_loader_ref_diag"} - symbols
    elif friction_commissioning and "shooter_loader_motor" in symbols:
        forbidden |= {"shooter_loader_motor"} # 单独摩擦轮配置不能混入拨弹实例。
    if smc_observer:
        forbidden |= {"USBTransportSubmit", "RemoteBenchTask", "RemoteControlInit"} & functions  # 只接收，不回包或接入遥控。
    if missing or forbidden:
        raise SystemExit(f"profile check failed: missing={sorted(missing)}, forbidden={sorted(forbidden)}")

    if args.build_dir is not None:
        check_source_selection(args.build_dir.resolve(), args.profile, args.role,
                               args.vision_transport, args.ui_disabled, args.commissioning_target, smc_observer)
    print(f"PASS: {args.profile}/{args.role} linked profile, receive consumers, and selected sources: {args.elf}")


def check_source_selection(build_dir: Path, profile: str, role: str,
                           vision_transport: str, ui_disabled: bool, commissioning_target: str = "observe",
                           smc_observer: bool = False) -> None:
    """与配置报告、编译数据库和 Ninja 命令逐一比较已登记源码。"""
    report = build_dir / "mc02-selected-sources.txt"
    database = build_dir / "compile_commands.json"
    if not report.is_file() or not database.is_file():
        raise SystemExit("build directory is missing the selected-source report or compile database")
    lines = report.read_text(encoding="utf-8").splitlines()
    if (f"profile={profile}" not in lines or f"role={role}" not in lines
            or f"vision={vision_transport}" not in lines):
        raise SystemExit("selected-source report does not match the requested profile and role")
    integrated_vision_commissioning = profile == "commissioning" and commissioning_target == "integrated_vision"
    integrated_commissioning = profile == "commissioning" and commissioning_target in ("integrated", "integrated_vision")
    shooter_commissioning = profile == "commissioning" and commissioning_target == "shooter"
    friction_commissioning = profile == "commissioning" and commissioning_target in ("friction", "shooter")
    loader_commissioning = profile == "commissioning" and commissioning_target == "loader"
    vehicle_commissioning = profile == "commissioning" and commissioning_target in ("both", "integrated", "integrated_vision")
    chassis_commissioning = profile == "commissioning" and commissioning_target == "chassis"
    gimbal_commissioning = profile == "commissioning" and commissioning_target == "gimbal"
    vision_gimbal_commissioning = profile == "commissioning" and commissioning_target == "vision_gimbal"
    if profile == "commissioning":
        # 同时检查生成身份与禁止输出的模块，不能只凭产物名称判断用途。
        config = (build_dir / "generated" / "mc02_build_config.h").read_text(encoding="utf-8")
        if f"commissioning_target={commissioning_target}" not in lines:
            raise SystemExit("commissioning target does not match the selected-source report")
        identity = "integrated_trk" if integrated_vision_commissioning else "integrated_car" if integrated_commissioning else "shooter_test" if shooter_commissioning else "friction_test" if friction_commissioning else "loader_test" if loader_commissioning else "commission_car" if vehicle_commissioning else "commission_base" if chassis_commissioning else "commissioning"
        if f'#define MC02_BUILD_ROLE_NAME "{identity}"' not in config:
            raise SystemExit("commissioning build identity is missing")
        motion = ("COMMAND", "CHASSIS", "MOTOR_CONTROL")
        if integrated_vision_commissioning:
            disabled = ("SHOOTER", "HEATER", "SUPERCAP", "UI")
            enabled = ("COMMAND", "CHASSIS", "GIMBAL", "VISION", "MOTOR_CONTROL", "REMOTE", "IMU", "COMM_DISPATCH")
        elif integrated_commissioning:
            disabled=("HEATER","VISION","SUPERCAP","UI")
            enabled=("COMMAND","CHASSIS","GIMBAL","SHOOTER","MOTOR_CONTROL","REMOTE","IMU","COMM_DISPATCH")
        elif vehicle_commissioning:
            disabled = ("SHOOTER", "HEATER", "VISION", "SUPERCAP", "UI")
            enabled = ("COMMAND", "CHASSIS", "GIMBAL", "MOTOR_CONTROL", "REMOTE", "IMU", "COMM_DISPATCH")
        elif loader_commissioning or friction_commissioning:
            disabled = ("CHASSIS", "GIMBAL", "VISION", "HEATER", "SUPERCAP", "UI")
            enabled = ("COMMAND", "SHOOTER", "REMOTE", "IMU", "MOTOR_CONTROL", "COMM_DISPATCH")
        elif vision_gimbal_commissioning:
            disabled = ("CHASSIS", "SHOOTER", "HEATER", "SUPERCAP", "UI")
            enabled = ("COMMAND", "GIMBAL", "VISION", "MOTOR_CONTROL", "REMOTE", "IMU", "COMM_DISPATCH")
        elif gimbal_commissioning:
            disabled = ("CHASSIS", "SHOOTER", "HEATER", "VISION", "SUPERCAP", "UI")
            enabled = ("COMMAND", "GIMBAL", "MOTOR_CONTROL", "REMOTE", "IMU", "COMM_DISPATCH")
        else:
            disabled = ("GIMBAL", "SHOOTER", "HEATER") + (("VISION", "SUPERCAP", "UI") if chassis_commissioning else motion)
            enabled = motion + ("REMOTE", "IMU", "COMM_DISPATCH") if chassis_commissioning else ()
        for feature in disabled:
            if f"#define MC02_FEATURE_{feature} 0" not in config:
                raise SystemExit(f"commissioning unexpectedly enables {feature}")
        for feature in enabled:
            if f"#define MC02_FEATURE_{feature} 1" not in config:
                raise SystemExit(f"commissioning unexpectedly disables {feature}")
        for rail in ("24V_1", "24V_2", "5V"):
            if f"#define MC02_POWER_{rail}_STAGE 0u" not in config:
                raise SystemExit(f"commissioning unexpectedly enables {rail}")
    selected = {line for line in lines if line.endswith(".c")}
    if not PORTABLE_FRAMEWORK_SOURCES <= selected:
        raise SystemExit("selected-source report is missing a portable framework source")
    portable_sources = PORTABLE_FRAMEWORK_SOURCES | (OPTIONAL_PORTABLE_FRAMEWORK_SOURCES & selected)
    source_root = Path.cwd().resolve()
    compiled: set[str] = set()
    selected_counts: dict[str, int] = {}  # 每份配置选中的源码必须恰好编译一次。
    compiler_commands: list[str] = []
    portable_counts: dict[str, int] = {}  # 每个框架源文件必须恰好编译一次。
    attitude_counts: dict[str, int] = {}  # 适配器和可选上游源码也必须恰好编译一次。
    attitude_sources = {ATTITUDE_ADAPTER_SOURCE} | ({FUSION_SOURCE} & selected)
    for entry in json.loads(database.read_text(encoding="utf-8")):
        source = Path(entry["file"]).resolve()
        try:
            relative = source.relative_to(source_root).as_posix()
        except ValueError:
            continue
        compiled.add(relative)
        if relative in selected:
            selected_counts[relative] = selected_counts.get(relative, 0) + 1
        compiler_commands.append(entry.get("command", ""))
        if relative in portable_sources:
            portable_counts[relative] = portable_counts.get(relative, 0) + 1
            check_portable_includes(entry, source_root, relative)
        if relative in attitude_sources:
            attitude_counts[relative] = attitude_counts.get(relative, 0) + 1
            check_attitude_includes(entry, source_root, relative)
    expected_compiled = selected | DSP_SOURCES | NUMERIC_ADAPTER_SOURCES | ASSEMBLY_SOURCES
    missing = expected_compiled - compiled
    unexpected_compiled = compiled - expected_compiled
    unexpected = OPTIONAL_SOURCES & compiled
    # 姿态安装数据必须是当前车型的；整车视觉版和无视觉版不能多出一个发送者。
    if "framework/modules/imu/ins_task.c" in compiled and "vehicle/sentinel_robot/imu_mount.c" not in compiled:
        missing.add("vehicle/sentinel_robot/imu_mount.c")
    telemetry = "application/vision/ins_telemetry.c"
    if "application/vision/master_process.c" in compiled and not integrated_vision_commissioning:
        if telemetry not in compiled:
            missing.add(telemetry)
    elif telemetry in compiled and "framework/modules/communication/vision/vision_protocol_v2.c" not in compiled:
        unexpected.add(telemetry)
    observer_source = "application/diagnostics/vision/vision_smc_observer.c"
    if smc_observer:
        # 有数学函数不等于有驱动：生成配置、实际编译清单和链接符号要同时成立。
        if "vision_protocol=sp" not in lines or "target=Basic_Framework_MC02_smc_observer_bench_safe.elf" not in lines:
            raise SystemExit("SMC observer requires its own SP bench build")
        config = (build_dir / "generated" / "mc02_build_config.h").read_text(encoding="utf-8").splitlines()
        if '#define MC02_BUILD_ROLE_NAME "bench"' not in config:
            raise SystemExit("SMC observer must retain the bench role")
        for name in ("COMMAND", "REMOTE", "GIMBAL", "CHASSIS", "MOTOR_CONTROL", "SHOOTER", "HEATER"):
            if f"#define MC02_FEATURE_{name} 0" not in config:
                raise SystemExit(f"SMC observer cannot enable {name}")
        for driver in ("DJI", "DM", "HT", "LK"):
            if f"#define MC02_SELECTED_DRIVER_{driver} 0" not in config:
                raise SystemExit(f"SMC observer cannot select {driver}")
        if "#define MC02_FEATURE_VISION 1" not in config:
            raise SystemExit("SMC observer is missing the vision receiver")
        for rail in ("24V_1", "24V_2", "5V"):
            if not any(line.startswith(f"#define MC02_POWER_{rail}_STAGE 0u ") for line in config):
                raise SystemExit(f"SMC observer unexpectedly enables {rail}")
        math_source = "framework/modules/control/gimbal_smc.c"
        missing |= {observer_source, math_source, "application/diagnostics/vision/vision_protocol_observer.c"} - compiled
        unexpected |= {"application/vision/vision_control.c"} & compiled
        unexpected |= {s for s in compiled if s != math_source and s.startswith(
            ("application/cmd/", "application/gimbal/", "application/shoot/", "application/chassis/"))}
    else:
        unexpected |= {observer_source} & compiled
    trace_source = "application/diagnostics/sentry_pitch_record.c"
    if integrated_vision_commissioning:
        missing |= {trace_source} - compiled
    else:
        unexpected |= {trace_source} & compiled  # 其他车型或调试构建不能占用这块 DTCM。
    role_sources = {
        "single": set(),
        "chassis": {"application/gimbal/gimbal.c", "application/shoot/shoot.c", "application/cmd/robot_cmd.c"},
        "gimbal": {"application/chassis/chassis.c", "application/chassis/chassis_motion.c"},
    }
    commissioning_sources = {
        "application/cmd/commissioning/commissioning_chassis_cmd.c",  # 只发布本地人工底盘命令。
        "application/chassis/chassis_input_validation.c",  # 只在受限底盘构建中检查人工参数。
        "application/diagnostics/chassis_motion_diag.c",  # 只在受限底盘中接入读出命令。
    }
    if loader_commissioning or friction_commissioning:
        command_source="application/cmd/commissioning/commissioning_friction.c" if friction_commissioning else "application/cmd/commissioning/commissioning_loader.c"
        missing |= {command_source, "framework/runtime/supervision/robot_control_feedback.c",
                    "framework/runtime/supervision/robot_control_feedback_runtime.c", "framework/modules/motor/dji/dji_motor.c"} - compiled
        unexpected |= {"application/chassis/chassis.c", "application/gimbal/gimbal.c", "application/shoot/shoot.c",
                       "application/cmd/robot_cmd.c", "framework/platform/mc02/bsp/motor/dm/dmmotor.c", "application/diagnostics/bench/remote_bench.c"} & compiled
    elif vehicle_commissioning:
        required_vehicle_sources = {
            "application/cmd/vehicle/commissioning_vehicle_cmd.c", "application/cmd/vehicle/commissioning_vehicle_plan.c",
            "application/chassis/chassis_input_validation.c", "vehicle/sentinel_robot/gimbal_input.c", "application/gimbal/gimbal_input_validation.c",
            "application/chassis/chassis.c", "application/chassis/chassis_motion.c",
            "application/gimbal/gimbal.c", "application/gimbal/gimbal_pitch.c",
        "framework/modules/control/gimbal_smc.c", "application/gimbal/gimbal_follow.c",
            "framework/modules/motor/dji/dji_motor.c", "framework/platform/mc02/bsp/motor/dm/dmmotor.c"}
        if integrated_commissioning:
            required_vehicle_sources.discard("application/cmd/vehicle/commissioning_vehicle_cmd.c")
            required_vehicle_sources |= {"application/cmd/vehicle/commissioning_integrated_cmd.c", "application/cmd/vehicle/integrated_rc_mode.c"}
            if integrated_vision_commissioning:
                unexpected |= {"application/cmd/commissioning/commissioning_friction.c", "application/cmd/commissioning/commissioning_loader.c"} & compiled
            else:
                required_vehicle_sources.add("application/cmd/commissioning/commissioning_friction.c")
            unexpected |= {"application/cmd/vehicle/commissioning_vehicle_cmd.c"} & compiled
        if integrated_vision_commissioning:
            required_vehicle_sources |= {"application/vision/master_process.c",
                                         "application/vision/vision_control.c",
                                         "framework/modules/communication/vision/vision_protocol.c"}
        missing |= required_vehicle_sources - compiled
        forbidden_vehicle_sources = {"application/cmd/commissioning/commissioning_chassis_cmd.c",
                                     "application/cmd/commissioning/commissioning_gimbal_cmd.c",
                                     "application/cmd/robot_cmd.c", "application/shoot/shoot.c",
                                     "application/diagnostics/bench/remote_bench.c"}
        if not integrated_vision_commissioning:
            forbidden_vehicle_sources |= {"application/vision/master_process.c",
                                          "application/vision/vision_control.c"}
        unexpected |= forbidden_vehicle_sources & compiled
    elif chassis_commissioning:
        required_chassis_sources = commissioning_sources | {
            "application/chassis/chassis.c",  # 四轮登记和底盘周期计算。
            "framework/modules/motor/dji/dji_motor.c",  # 受限轮组使用的 CAN 电机驱动。
            "framework/modules/motor/dji/dji_motor_control_config.c",  # 启动前检查轮组反馈和前馈的声明。
        }
        missing |= required_chassis_sources - compiled
        unexpected |= (role_sources["chassis"] | {"application/vision/master_process.c",
                        "application/vision/vision_control.c", "application/diagnostics/bench/remote_bench.c"}) & compiled
    elif vision_gimbal_commissioning:
        required_vision_gimbal_sources = {
            "application/gimbal/gimbal.c", "application/gimbal/gimbal_pitch.c",
            "framework/modules/control/gimbal_smc.c", "application/gimbal/gimbal_follow.c",
            "application/cmd/commissioning/commissioning_vision_gimbal_cmd.c",
            "vehicle/sentinel_robot/gimbal_input.c", "application/gimbal/gimbal_input_validation.c",
            "application/vision/master_process.c", "application/vision/vision_control.c",
            "framework/modules/communication/vision/vision_protocol.c",
            "framework/modules/motor/dji/dji_motor.c", "framework/platform/mc02/bsp/motor/dm/dmmotor.c",
        }
        missing |= required_vision_gimbal_sources - compiled
        unexpected |= (role_sources["gimbal"] | {
            "application/cmd/commissioning/commissioning_gimbal_cmd.c", "application/cmd/robot_cmd.c",
            "application/shoot/shoot.c", "application/chassis/chassis_motion.c",
            "application/diagnostics/bench/remote_bench.c"}) & compiled
    elif gimbal_commissioning:
        required_gimbal_sources = {
            "application/gimbal/gimbal.c",
            "application/gimbal/gimbal_pitch.c",
        "framework/modules/control/gimbal_smc.c",
            "application/gimbal/gimbal_follow.c",
            "application/cmd/commissioning/commissioning_gimbal_cmd.c",
            "vehicle/sentinel_robot/gimbal_input.c", "application/gimbal/gimbal_input_validation.c",
            "framework/modules/motor/dji/dji_motor.c",
            "framework/platform/mc02/bsp/motor/dm/dmmotor.c",
        }
        missing |= required_gimbal_sources - compiled
        unexpected |= (role_sources["gimbal"] | {"application/cmd/robot_cmd.c", "application/shoot/shoot.c",
                        "application/vision/master_process.c", "application/diagnostics/bench/remote_bench.c"}) & compiled
    elif profile in ("bench_safe", "commissioning"):
        unexpected |= (commissioning_sources | {"application/chassis/chassis.c", "application/chassis/chassis_motion.c",
                       "application/gimbal/gimbal.c", "application/shoot/shoot.c",
                       "application/cmd/robot_cmd.c"}) & compiled
    else:
        unexpected |= (role_sources[role] | commissioning_sources) & compiled
    if not vehicle_commissioning:
        unexpected |= {"application/cmd/vehicle/commissioning_vehicle_cmd.c", "application/cmd/vehicle/commissioning_vehicle_plan.c"} & compiled
    selected_vision_macro = "VISION_USE_VCP" if vision_transport == "usb" else "VISION_USE_UART"
    rejected_vision_macro = "VISION_USE_UART" if vision_transport == "usb" else "VISION_USE_VCP"
    if not any(selected_vision_macro in command for command in compiler_commands):
        raise SystemExit(f"compile commands are missing the selected transport macro {selected_vision_macro}")
    if any(rejected_vision_macro in command for command in compiler_commands):
        raise SystemExit(f"compile commands contain the unselected transport macro {rejected_vision_macro}")
    if ui_disabled and ("framework/modules/communication/referee/referee_UI.c" in selected
                        or "framework/modules/communication/referee/referee_UI.c" in compiled):
        raise SystemExit("disabled referee UI source was selected or compiled")
    if missing or unexpected or unexpected_compiled:
        raise SystemExit(f"source selection failed: missing={sorted(missing)}, "
                         f"unexpected_optional={sorted(unexpected)}, "
                         f"unregistered={sorted(unexpected_compiled)}")
    if any(selected_counts.get(source, 0) != 1 for source in selected):
        raise SystemExit(f"selected sources must compile exactly once: {selected_counts}")
    if any(portable_counts.get(source, 0) != 1 for source in portable_sources):
        raise SystemExit(f"portable framework sources must compile exactly once: {portable_counts}")
    if any(attitude_counts.get(source, 0) != 1 for source in attitude_sources):
        raise SystemExit(f"attitude sources must compile exactly once: {attitude_counts}")

    target_line = next((line for line in lines if line.startswith("target=")), None)
    if target_line is None:
        raise SystemExit("selected-source report is missing the target name")
    target = target_line.removeprefix("target=")
    commands = subprocess.run(["ninja", "-C", str(build_dir), "-t", "commands", target],
                              capture_output=True, text=True, check=True, timeout=15).stdout
    link_command = find_link_command(commands, target)
    link_command = expand_link_response(link_command, build_dir)
    for source in selected:
        # 核对每份源码所属目标以及它是否真正进入最终链接。
        owner = source_target(source, portable_sources, target)
        object_path = f"{owner}.dir/{source}.obj"
        if object_path not in link_command:
            raise SystemExit(f"registered source is absent from the Ninja link command: {source}")
    for source in portable_sources:
        # 检查实际预处理依赖，避免相对路径或绝对路径包含绕过编译选项检查。
        object_path = f"CMakeFiles/mc02_portable_framework.dir/{source}.obj"
        deps = subprocess.run(["ninja", "-C", str(build_dir), "-t", "deps", object_path],
                              capture_output=True, text=True, check=True, timeout=15).stdout
        check_portable_dependencies(deps, source_root, build_dir, source)
    for source in attitude_sources:
        # 分别检查适配器和上游实现的真实头依赖，不让芯片或 RTOS 头从相对路径进入。
        owner = "mc02_attitude_adapter" if source == ATTITUDE_ADAPTER_SOURCE else "mc02_fusion_backend"
        object_path = f"CMakeFiles/{owner}.dir/{source}.obj"
        deps = subprocess.run(["ninja", "-C", str(build_dir), "-t", "deps", object_path],
                              capture_output=True, text=True, check=True, timeout=15).stdout
        check_attitude_dependencies(deps, source_root, build_dir, source)


def source_target(source: str, portable_sources: set[str], executable: str) -> str:
    """按 CMake 的分类规则查询源码应归属的目标。"""
    if source in portable_sources:
        return "mc02_portable_framework"
    if source == ATTITUDE_ADAPTER_SOURCE:
        return "mc02_attitude_adapter"
    if source == FUSION_SOURCE:
        return "mc02_fusion_backend"
    backend = ("framework/platform/mc02/cubemx/Core/", "framework/platform/mc02/cubemx/USB_DEVICE/", "framework/platform/mc02/bsp/",
               "framework/platform/mc02/startup/", "framework/platform/rtos/")
    if source.startswith(backend) or source in {
        "framework/runtime/diagnostics/bsp_crash_record.c",
        "framework/runtime/log/bsp_log.c",
        "framework/runtime/log/bsp_log_stdio.c",
        "framework/runtime/log/float_to_string.c",
        "framework/runtime/recovery/reset_recovery_policy.c",
        "framework/runtime/usb/usb_transport.c",
        "application/diagnostics/motor_ident.c",
    }:
        return "mc02_board_backend"
    if source.startswith(("framework/platform/mc02/cubemx/Drivers/", "framework/platform/mc02/cubemx/Middlewares/")):
        return "mc02_vendor_system"
    raise SystemExit(f"selected source has no isolated target: {source}")


def check_attitude_includes(entry: dict, source_root: Path, source: str) -> None:
    """只允许姿态适配或上游实现使用自身所需的头目录。"""
    allowed = {source_root / "framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion",
               source_root / "framework/runtime/log"}  # 格式诊断选项需要的公共路径。
    if source == ATTITUDE_ADAPTER_SOURCE:
        allowed.add(source_root / "framework/modules/algorithm")
    arguments = entry.get("arguments") or shlex.split(entry.get("command", ""))
    for index, argument in enumerate(arguments):
        if argument.startswith(("-include", "-imacros", "-iquote", "-idirafter")):
            raise SystemExit(f"attitude source {source} uses unsupported include option: {argument}")
        if argument in ("-I", "-isystem"):
            if index + 1 >= len(arguments):
                raise SystemExit(f"missing include path for {source}")
            directory = arguments[index + 1]
        elif argument.startswith("-I") and len(argument) > 2:
            directory = argument[2:]
        elif argument.startswith("-isystem") and len(argument) > len("-isystem"):
            directory = argument[len("-isystem"):]
        else:
            continue
        resolved = (Path(entry["directory"]) / directory).resolve()
        if resolved not in allowed:
            raise SystemExit(f"attitude source {source} inherits unsupported include: {resolved}")


def check_attitude_dependencies(deps: str, source_root: Path, build_dir: Path, source: str) -> None:
    """根据实际依赖拒绝姿态后端以相对路径包含芯片或 RTOS 头。"""
    lines = deps.splitlines()
    if not lines or "#deps" not in lines[0] or "(VALID)" not in lines[0]:
        raise SystemExit(f"attitude source {source} has no valid Ninja dependencies")
    allowed = [source_root / "framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion"]
    if source == ATTITUDE_ADAPTER_SOURCE:
        allowed.append(source_root / "framework/modules/algorithm")
    for line in lines[1:]:
        if not line.strip():
            continue
        dependency = (build_dir / line.strip()).resolve()
        if dependency.is_relative_to(source_root) and not any(
                dependency.is_relative_to(directory) for directory in allowed):
            raise SystemExit(f"attitude source {source} uses unsupported project header: {dependency}")


def check_portable_includes(entry: dict, source_root: Path, source: str) -> None:
    """只允许框架公开头和日志格式检查头进入可移植源文件的编译路径。"""
    allowed = {
        source_root / "application",
        source_root / "application/chassis",
        source_root / "application/cmd",
        source_root / "application/cmd/commissioning",
        source_root / "application/cmd/vehicle",
        source_root / "application/diagnostics",
        source_root / "application/diagnostics/bench",
        source_root / "application/diagnostics/vision",
        source_root / "application/gimbal",
        source_root / "application/shoot",
        source_root / "application/topics",
        source_root / "application/vision",
        source_root / "framework/build",
        source_root / "framework/common/checksum",
        source_root / "framework/common/time",
        source_root / "framework/contracts",
        source_root / "framework/modules/alarm",
        source_root / "framework/modules/algorithm",
        source_root / "framework/modules/communication/can",
        source_root / "framework/modules/communication/legacy",
        source_root / "framework/modules/communication/referee",
        source_root / "framework/modules/communication/time_sync",
        source_root / "framework/modules/communication/vision",
        source_root / "framework/modules/control",
        source_root / "framework/modules/imu",
        source_root / "framework/modules/imu/ports",
        source_root / "framework/modules/input",
        source_root / "framework/modules/kinematics",
        source_root / "framework/modules/kinematics/unsupported",
        source_root / "framework/modules/motor",
        source_root / "framework/modules/motor/dji",
        source_root / "framework/modules/motor/dm",
        source_root / "framework/modules/motor/ht",
        source_root / "framework/modules/motor/lk",
        source_root / "framework/modules/remote",
        source_root / "framework/modules/sensors/bmi088",
        source_root / "framework/platform/api",
        source_root / "framework/platform/api/usb",
        source_root / "framework/platform/mc02/bsp/adc",
        source_root / "framework/platform/mc02/bsp/crash",
        source_root / "framework/platform/mc02/bsp/observation",
        source_root / "framework/platform/mc02/bsp/param",
        source_root / "framework/platform/mc02/bsp/reset_recovery",
        source_root / "framework/platform/mc02/bsp/safety",
        source_root / "framework/platform/mc02/bsp/startup",
        source_root / "framework/platform/mc02/bsp/watchdog",
        source_root / "framework/runtime/can",
        source_root / "framework/runtime/composition",
        source_root / "framework/runtime/diagnostics",
        source_root / "framework/runtime/health",
        source_root / "framework/runtime/log",
        source_root / "framework/runtime/messaging",
        source_root / "framework/runtime/monitoring",
        source_root / "framework/runtime/recovery",
        source_root / "framework/runtime/safety",
        source_root / "framework/runtime/startup",
        source_root / "framework/runtime/supervision",
        source_root / "framework/runtime/tasks",
        source_root / "framework/runtime/usb",
        source_root / "vehicle/sentinel_robot",
        Path(entry["directory"]).resolve() / "generated",
    }
    arguments = entry.get("arguments") or shlex.split(entry.get("command", ""))
    for index, argument in enumerate(arguments):
        # 同时处理 -Ipath、-I path 和 -isystem path，防止换一种写法绕过检查。
        if argument.startswith(("-include", "-imacros", "-iquote", "-idirafter")):
            raise SystemExit(f"portable framework source {source} uses unsupported include option: {argument}")
        if argument in ("-I", "-isystem"):
            if index + 1 >= len(arguments):
                raise SystemExit(f"missing include path for {source}")
            directory = arguments[index + 1]
        elif argument.startswith("-I") and len(argument) > 2:
            directory = argument[2:]
        elif argument.startswith("-isystem") and len(argument) > len("-isystem"):
            directory = argument[len("-isystem"):]
        else:
            continue
        resolved = (Path(entry["directory"]) / directory).resolve()
        if resolved not in allowed:
            raise SystemExit(f"portable framework source {source} inherits unsupported include: {resolved}")


def find_link_command(commands: str, target: str) -> str:
    """从 Ninja 命令中找出生成指定 ELF 的唯一链接命令。"""
    matches = []
    for line in commands.splitlines():
        arguments = shlex.split(line)
        # 编译命令的输出是 .obj，只有最终链接命令输出目标 ELF。
        direct = any(argument == "-o" and index + 1 < len(arguments) and
                     Path(arguments[index + 1]).name == target
                     for index, argument in enumerate(arguments))
        # Windows Ninja 把整个链接命令包进 cmd.exe 的引号，shlex 会把内部参数当成一个字符串。
        wrapped = any(Path((match.group(1) or match.group(2)).replace("\\", "/")).name == target
                      for match in re.finditer(r'(?:^|\s)-o\s+(?:"([^"]+)"|([^\s"]+))', line))
        if direct or wrapped:
            matches.append(line)
    if len(matches) != 1:
        raise SystemExit(f"expected one link command for {target}, got {len(matches)}")
    return matches[0]


def expand_link_response(command: str, build_dir: Path) -> str:
    """读取链接命令实际使用的响应文件；缺失或越出构建目录时拒绝检查。"""
    matches = list(re.finditer(r'(?:^|\s)@(?:"([^"]+)"|([^\s"]+))', command))
    if not matches:
        return command  # 没有响应文件时继续检查原始命令。
    if len(matches) != 1:
        raise SystemExit("link command must reference at most one response file")
    name = (matches[0].group(1) or matches[0].group(2)).replace("\\", "/")
    response = (build_dir / name).resolve()  # 仅允许读取当前构建目录内的实际链接输入。
    if not response.is_relative_to(build_dir.resolve()) or not response.is_file():
        raise SystemExit(f"link response file missing or outside build directory: {name}")
    contents = response.read_text(encoding="utf-8")
    if re.search(r'(?:^|\s)@', contents):
        raise SystemExit("nested link response files are not supported")
    return command.replace("\\", "/") + "\n" + contents.replace("\\", "/")


def check_portable_dependencies(deps: str, source_root: Path, build_dir: Path, source: str) -> None:
    """检查 Ninja 记录的实际头依赖；标准库可以来自工程目录之外。"""
    lines = deps.splitlines()
    if not lines or "#deps" not in lines[0] or "(VALID)" not in lines[0]:
        raise SystemExit(f"portable framework source {source} has no valid Ninja dependencies")
    allowed = (
        source_root / "application/diagnostics/bench",
        source_root / "application/diagnostics/vision",
        source_root / "application/vision",
        source_root / "framework/common/checksum",
        source_root / "framework/common/time",
        source_root / "framework/modules/alarm",
        source_root / "framework/modules/algorithm",
        source_root / "framework/modules/communication/can",
        source_root / "framework/modules/communication/referee",
        source_root / "framework/modules/communication/time_sync",
        source_root / "framework/modules/communication/vision",
        source_root / "framework/modules/imu",
        source_root / "framework/modules/imu/ports",
        source_root / "framework/modules/motor",
        source_root / "framework/modules/remote",
        source_root / "framework/platform/api",
        source_root / "framework/runtime/log",
        source_root / "framework/runtime/messaging",
        source_root / "framework/runtime/monitoring",
        source_root / "framework/runtime/safety",
        source_root / "framework/runtime/tasks",
        source_root / "framework/runtime/usb",
    )
    for line in lines[1:]:
        # 依赖可能为相对构建目录的路径，也可能为绝对路径。
        if not line.strip():
            continue
        dependency = (build_dir / line.strip()).resolve()
        # 限定公开声明文件，禁止借用同目录下的硬件实现头。
        public_files = {source_root / "framework/platform/api/platform_resources.h",
                        source_root / "framework/platform/api/platform_analog.h",
                        source_root / "framework/platform/api/platform_buzzer.h",
                        source_root / "framework/platform/api/platform_rgb.h",
                        source_root / "application/topics/robot_topics.h",
                        source_root / "framework/runtime/can/robot_can_bridge_task.h",
                        source_root / "application/topics/robot_can_bridge.h",
                        source_root / "application/topics/chassis_topic_codec.h",  # 底盘话题字节格式。
                        source_root / "application/diagnostics/robot_topics_diag.h",
                        source_root / "framework/build/build_selection.h",
                        source_root / "framework/runtime/composition/vehicle_selection.h",
                        source_root / "framework/runtime/composition/module_plan.h",
                        source_root / "framework/runtime/tasks/robot_task_create.h",
                        source_root / "framework/runtime/startup/ins_startup.h",  # 姿态启动结果供协调任务使用。
                        source_root / "framework/runtime/startup/robot_startup.h",  # 启动协调的公开入口。
                        source_root / "framework/runtime/tasks/robot_monitor_plan.h",  # 车型任务监控配置入口。
                        source_root / "framework/runtime/tasks/robot_task.h",
                        source_root / "framework/runtime/startup/pre_scheduler.h",
                        source_root / "application/robot.h",
                        source_root / "application/robot_control_tasks.h",
                        source_root / "framework/contracts/board_role.h",
                        source_root / "application/topics/robot_messages.h",
                        source_root / "framework/contracts/config.h",
                        source_root / "framework/runtime/tasks/motor_task.h",  # 周期配置与派发接口不依赖厂商头。
                        source_root / "framework/contracts/control_task_config.h",  # 公用周期、监控和栈参数。
                        source_root / "vehicle/sentinel_robot/sentinel_config.h",
                        source_root / "vehicle/sentinel_robot/vehicle_input_limits.h",
                        source_root / "vehicle/sentinel_robot/sentinel_chassis_config.h",  # 实测几何与人工映射。
                        source_root / "framework/contracts/shoot_config_types.h",
                        source_root / "application/chassis/chassis_motion.h",
                        source_root / "application/chassis/chassis_feedback.h",  # 不含驱动类型的只读速度和位姿。
                        source_root / "application/diagnostics/chassis_motion_diag.h",  # 诊断登记入口。
                        source_root / "application/chassis/chassis.h",
                        source_root / "framework/platform/api/chassis_supercap_legacy.h",
                        source_root / "framework/modules/kinematics/chassis_kinematics.h",
                        source_root / "framework/modules/kinematics/omni.h",
                        source_root / "framework/modules/kinematics/mecanum.h",
                        source_root / "application/cmd/robot_cmd.h",
                        source_root / "application/cmd/commissioning/commissioning_chassis_cmd.h",  # 受限人工底盘发布接口。
                        source_root / "application/cmd/robot_manual_motion.h",  # 人工目标的单位转换接口。
                        source_root / "framework/modules/input/std_cmd.h",  # 不依赖平台的人工意图定义。
                        source_root / "framework/modules/input/std_cmd_remote.h",  # 遥控输入映射接口。
                        source_root / "application/gimbal/gimbal.h",
                        source_root / "application/gimbal/gimbal_pitch.h",
                        source_root / "framework/modules/control/gimbal_smc.h",  # 达妙 pitch 闭环接口。
                        source_root / "application/gimbal/gimbal_follow.h",  # 双 yaw 追中纯计算接口。
                        source_root / "application/cmd/commissioning/commissioning_loader.h",
                        source_root / "application/cmd/commissioning/commissioning_friction.h",
                        source_root / "application/cmd/vehicle/commissioning_integrated_cmd.h", # 整车统一仲裁接口。
                        source_root / "application/cmd/vehicle/integrated_rc_mode.h", # 开关矩阵纯计算接口。
                        source_root / "application/cmd/vehicle/commissioning_vehicle_cmd.h",  # 整车成对命令公开入口。
                        source_root / "application/cmd/vehicle/commissioning_vehicle_plan.h",  # 整车目标纯计算。
                        source_root / "application/cmd/commissioning/commissioning_gimbal_cmd.h",  # 云台调试命令入口。
                        source_root / "application/cmd/commissioning/commissioning_vision_gimbal_cmd.h",  # 禁火视觉云台命令入口。
                        source_root / "application/gimbal/commissioning_gimbal_config.h",  # 云台调试输入参数。
                        source_root / "framework/modules/motor/dm/dmmotor.h",  # 达妙力矩驱动公开接口。
                        source_root / "application/shoot/shoot.h",
                        source_root / "framework/contracts/robot_can_bridge_config.h",
                        source_root / "framework/runtime/startup/init_diagnostic.h",
                        source_root / "framework/runtime/startup/alarm_startup.h",
                        source_root / "framework/runtime/startup/log_startup.h",  # 无 HAL 类型的日志启动结果。
                        source_root / "framework/runtime/can/robot_can_capacity.h",  # 纯计算容量计划。
                        source_root / "framework/runtime/can/robot_can_guard.h",  # 模块与逻辑总线依赖。
                        source_root / "framework/runtime/can/robot_can_runtime.h",  # 运行期核心总线故障入口。
                        source_root / "framework/runtime/can/robot_can_motor_recovery.h",  # 核心电机恢复身份匹配。
                        source_root / "framework/runtime/can/robot_can_recovery_coordinator.h",  # 单板人工恢复协调接口。
                        source_root / "framework/runtime/supervision/robot_control_feedback.h",  # 按用途汇总反馈。
                        source_root / "framework/runtime/supervision/robot_control_feedback_runtime.h",  # 反馈绑定和周期提交。
                        source_root / "framework/runtime/can/robot_can_requirements.h",  # 车型设备需求入口。
                        source_root / "framework/runtime/supervision/robot_param_guard.h",  # 维护操作公开回调。
                        source_root / "framework/runtime/supervision/robot_power.h",  # 模块电源阶段声明。
                        source_root / "framework/runtime/health/vehicle_health.h",
                        source_root / "framework/runtime/health/vehicle_health_source.h",
                        source_root / "framework/modules/motor/ht/ht_motor_task.h",
                        source_root / source,
                        source_root / "framework/contracts/general_def.h",
                        source_root / "framework/modules/experimental/power/power_manager.h",  # 当前功率占位模块的公开接口。
                        source_root / "framework/modules/sensors/bmi088/bmi088_data.h",
                        source_root / "framework/modules/sensors/bmi088/bmi088_calibration.h",
                        source_root / "framework/modules/sensors/bmi088/bmi088.h",  # 传感器接口不包含板级类型。
                        source_root / "framework/platform/api/platform_spi_blocking.h",  # 同步 SPI 设备接口。
                        source_root / "framework/platform/api/platform_power.h",  # 只含逻辑电源编号与框架函数。
                        source_root / "framework/platform/mc02/bsp/startup/platform_feature_startup.h",  # 已选外设的启动结果接口。
                        source_root / "framework/runtime/startup/platform_clock_guard.h",
                        source_root / "framework/runtime/startup/platform_startup_wait.h",
                        source_root / "framework/platform/mc02/bsp/startup/platform_clock_startup.h",  # 早期固定期限和时钟失败接口。
                        source_root / "framework/platform/mc02/bsp/pwm/legacy/platform_pwm_legacy.h",  # 旧 PWM 的不透明设备接口。
                        source_root / "framework/platform/mc02/bsp/adc/bsp_adc.h",
                        source_root / "framework/platform/mc02/bsp/observation/bsp_observation.h",
                        source_root / "framework/platform/mc02/bsp/safety/bsp_safety.h",
                        source_root / "framework/platform/mc02/bsp/startup/bsp_init.h",
                        source_root / "framework/platform/mc02/bsp/param/bsp_param.h",
                        source_root / "framework/platform/mc02/bsp/watchdog/bsp_watchdog.h",
                        source_root / "framework/platform/mc02/bsp/reset_recovery/bsp_reset_recovery.h",
                        source_root / "framework/runtime/recovery/reset_recovery_policy.h",
                        source_root / "framework/platform/mc02/bsp/crash/bsp_crash.h",
                        source_root / "framework/runtime/diagnostics/bsp_crash_record.h",
                        source_root / "framework/platform/api/platform_probe.h",
                        build_dir.resolve() / "generated/mc02_build_config.h"}
        # 只允许整车仲裁和它的档位实现引用九档表，不能给其他模块放开整个 cmd 目录。
        if source in {"application/cmd/vehicle/commissioning_integrated_cmd.c", "application/cmd/vehicle/integrated_rc_mode.c"}:
            public_files.add(source_root / "application/cmd/vehicle/integrated_rc_mode.h")
        if source in {"application/cmd/vehicle/commissioning_integrated_cmd.c", "application/gimbal/gimbal.c",
                      "application/gimbal/gimbal_pitch.c", "application/diagnostics/sentry_pitch_record.c",
                      "application/robot.c"}:
            public_files.add(source_root / "application/diagnostics/sentry_pitch_record.h")
        if source == "framework/modules/sensors/bmi088/bmi088.c":
            # 寄存器和内部温度换算只供 BMI088 驱动使用，不放宽其他框架源码的依赖。
            public_files.update({source_root / "framework/modules/sensors/bmi088/bmi088_regNdef.h",
                                 source_root / "framework/modules/sensors/bmi088/bmi088_temperature.h"})
        if dependency.is_relative_to(source_root) and dependency not in public_files and not any(
                dependency.is_relative_to(directory) for directory in allowed):
            raise SystemExit(f"portable framework source {source} uses unsupported project header: {dependency}")

if __name__ == "__main__":
    main()
