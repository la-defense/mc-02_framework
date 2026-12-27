# 公共声明仍供现行参数类型引用；实现是否参与链接由源码清单决定。
set(MC02_INCLUDE_DIRS ${MC02_PLATFORM_INCLUDE_DIRS} ${MC02_EXTRA_INCLUDE_DIRS}
    application/gimbal framework/build framework/contracts framework/runtime/composition application/chassis application/diagnostics framework/modules/kinematics framework/modules/kinematics/unsupported framework/platform/api application/diagnostics/bench framework/modules/communication/referee application/diagnostics/bench framework/modules/remote
    framework/modules/motor/dji framework/modules/motor/ht framework/modules/motor/lk
    application/diagnostics/vision application/vision framework/modules/communication/vision # 公共消息仍使用头文件中的兼容类型，受限底盘不链接视觉实现。
    framework/platform/mc02/bsp/super_cap framework/modules/alarm
    framework/platform/api/usb framework/platform/mc02/bsp/diagnostics)
foreach(source IN LISTS MC02_SELECTED_SOURCES)
    get_filename_component(source_dir "${source}" DIRECTORY)
    if(source_dir MATCHES "^(application|framework|vehicle)(/|$)" AND
       NOT source_dir MATCHES "^framework/platform/mc02/cubemx/")
        list(APPEND MC02_INCLUDE_DIRS "${source_dir}")
    endif()
endforeach()
list(REMOVE_DUPLICATES MC02_INCLUDE_DIRS)
foreach(include_dir IN LISTS MC02_INCLUDE_DIRS)
    if(NOT IS_DIRECTORY "${CMAKE_SOURCE_DIR}/${include_dir}")
        message(FATAL_ERROR "已登记的头文件目录不存在：${include_dir}")
    endif()
endforeach()

set(MC02_ASM_SOURCES
    framework/platform/mc02/startup/startup_stm32h723xx.s
    framework/platform/mc02/cubemx/Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT_ASM_ARMv7M.s)
set_source_files_properties(${MC02_ASM_SOURCES} PROPERTIES COMPILE_FLAGS "-x assembler-with-cpp")

# 这些框架文件只依赖自有接口和标准 C；单独编译以阻止继承芯片或 RTOS 头路径。
set(MC02_PORTABLE_FRAMEWORK_SOURCES
    framework/runtime/startup/platform_startup_wait.c # 启动前有界等待，不依赖厂商或 RTOS 头。
    framework/runtime/startup/platform_clock_guard.c # 主时钟配置的固定期限和停表保护。
    framework/runtime/tasks/platform_periodic.c # 固定周期、跳拍与执行预算的可移植计算。
    framework/runtime/startup/init_diagnostic.c # 初始化阶段与故障事件记录。
    framework/runtime/health/vehicle_health.c # 整车健康信息的采集和发布。
    application/diagnostics/vehicle_health_diag.c # 健康信息的只读诊断应答。
    framework/runtime/startup/pre_scheduler.c
    application/robot.c # 整车启动与周期协调。
    framework/runtime/config/vehicle_validation.c # 车型配置选择与参数校验。
    framework/runtime/composition/module_plan.c # 模块依赖和启动结果。
    framework/runtime/composition/vehicle_selection.c # 车型身份和模块计划。
    ${MC02_VEHICLE_CONFIG_SOURCE_DIR}/sentinel_config.c # 哨兵静态车型配置。
    framework/runtime/monitoring/daemon.c # 来源期限、状态和事件队列。
    framework/runtime/monitoring/daemon_event_task.c # 来源事件处理任务的框架入口。
    framework/runtime/messaging/message_center.c # 有界消息与话题目录。
    framework/runtime/safety/robot_safety.c # 整车许可、故障与急停状态。
    framework/runtime/safety/can_recovery.c # 核心反馈与新命令的恢复顺序。
    framework/runtime/safety/robot_control_policy.c) # 三模式来源与分功能许可计算。
# 板间通信和时间映射仅在车型选择时进入独立目标。
set(MC02_OPTIONAL_PORTABLE_SOURCES
    framework/modules/input/std_cmd.c # 人工 SI 意图与来源期限。
    framework/modules/input/std_cmd_remote.c # 遥控和键盘输入映射。
    application/cmd/robot_manual_motion.c # 人工意图到应用消息的单位转换。
    framework/modules/algorithm/QuaternionEKF.c # 四元数姿态估计，矩阵调用经框架接口。
    framework/modules/algorithm/controller.c # 通用 PID 计算。
    framework/common/checksum/crc.c # 软件 CRC 计算。
    framework/modules/algorithm/kalman_filter.c # 通用卡尔曼滤波。
    framework/modules/algorithm/math_utils.c # 标量数值工具。
    framework/modules/algorithm/sample_filter.c # 有界采样滤波。
    framework/modules/algorithm/vector3.c # 三维向量计算。
    application/vision/ins_telemetry.c
    application/vision/vision_control.c # 视觉数据到控制命令的检查和换算。
    framework/modules/communication/vision/vision_protocol.c # SP 协议帧查找与校验。
    application/diagnostics/vision/vision_protocol_observer.c # 只读字段检查和诊断期限。
    application/diagnostics/vision/vision_smc_observer.c # 仅裸板虚拟轴试算。
    framework/modules/communication/vision/vision_protocol_v2.c # V2 协议帧编解码和校验。
    framework/modules/experimental/power/power_manager.c # 当前功率管理占位实现。
    framework/modules/communication/can/can_topic_wire.c # 板间话题帧编码和校验。
    framework/modules/communication/can/can_topic_transport.c # 话题分片发送与接收。
    framework/modules/communication/can/can_topic_bridge.c # 话题与板间传输转换。
    framework/modules/communication/can/can_topic_link.c # 逻辑 CAN 端点和桥接。
    framework/modules/communication/can/can_time_sync.c # 板间时间同步交互。
    framework/modules/communication/time_sync/time_mapping.c # 不同时钟之间的时间换算。
    framework/modules/communication/referee/referee_UI.c # 裁判图形编码和发送状态。
    framework/modules/communication/referee/referee_task.c # 裁判界面状态与字段更新。
    framework/modules/communication/referee/referee_tx_budget.c # 裁判通信发送额度。
    application/diagnostics/bench/referee_bench.c # 禁热裁判诊断的有限发送流程。
    framework/modules/communication/referee/rm_referee.c # 裁判协议解析和逻辑串口接入。
    framework/modules/remote/remote_control.c # 遥控解析与逻辑串口接入。
    application/diagnostics/bench/remote_bench.c # 裸板遥控诊断状态与失效处理。
    framework/modules/remote/remote_safety.c # 遥控手势与安全请求。
    application/vision/master_process.c # 上位机协议和传输状态处理。
    framework/modules/sensors/bmi088/bmi088.c # 寄存器协议、同步采样和标定。
    ${MC02_VEHICLE_CONFIG_SOURCE_DIR}/imu_mount.c
    framework/modules/imu/ins_task.c # 姿态采样、解算和安全状态。
    framework/modules/imu/imu_heater.c # 温控策略使用逻辑 PWM 与模拟输入。
    framework/modules/motor/dji/dji_motor.c # DJI 普通控制及逻辑 CAN 接口。
    framework/modules/motor/dji/dji_motor_control_config.c # 车型预检和 DJI 登记使用的纯配置检查。
    framework/modules/motor/lk/LK9025.c # LK 反馈及按逻辑总线组帧。
    framework/modules/motor/ht/HT04.c # HT 反馈、模式命令与周期控制。
    framework/runtime/tasks/motor_task.c # 单一通信派发和电机周期任务。
    framework/modules/motor/motor_feedback.c # 电机能力和输出轴换算。
    framework/modules/motor/motor_pid.c # 电机控制周期与 PID 状态。
    framework/runtime/monitoring/task_monitor.c # 任务进度、期限及核心故障策略。
    framework/modules/alarm/robot_alarm.c # 安全状态与灯声输出的告警协调。
    framework/modules/alarm/robot_alarm_policy.c # 故障仲裁、节奏与静音策略。
    framework/modules/alarm/buzzer.c # 音符映射和蜂鸣器输出参数检查。
    framework/modules/alarm/led.c # RGB 输出状态转换和任务推进。
    framework/runtime/startup/alarm_startup.c # 按核心依赖处理告警初始化结果。
    framework/runtime/startup/log_startup.c # 按核心依赖检查日志出口。
    framework/runtime/can/robot_can_guard.c # 诊断后检查 CAN 核心依赖。
    framework/runtime/can/robot_can_runtime.c # 运行时核心 CAN 故障通知安全管理。
    framework/runtime/can/robot_can_motor_recovery.c # 按车型逐台核对 CAN 恢复反馈。
    framework/runtime/can/robot_can_recovery_coordinator.c # 组合人工输入、反馈与总线恢复检查。
    framework/runtime/supervision/robot_control_feedback.c # 逐台核对电机反馈与机构期限。
    framework/runtime/supervision/robot_control_feedback_runtime.c # 整车启动绑定和运行期反馈提交。
    framework/runtime/can/robot_can_capacity.c # 启动前检查 CAN 端点容量。
    framework/runtime/can/robot_can_requirements.c # 统计车型使用的 CAN 端点。
    framework/runtime/tasks/robot_task.c # 现有任务循环与周期维护。
    framework/runtime/startup/ins_startup.c # 姿态初始化结果和核心／辅助故障处理。
    framework/runtime/startup/robot_startup.c # 调度器运行后的设备初始化和任务放行。
    framework/runtime/supervision/robot_power.c # 电源阶段和模块依赖检查。
    framework/runtime/supervision/robot_param_guard.c # 参数维护的任务监控与温控保护。
    framework/runtime/tasks/robot_monitor_plan.c # 车型依赖到任务监控的映射。
    application/gimbal/gimbal.c # 云台命令、反馈和电机控制。
    application/cmd/commissioning/commissioning_friction.c
    application/cmd/commissioning/commissioning_loader.c
    framework/modules/control/gimbal_smc.c
    application/gimbal/gimbal_pitch.c # pitch 外部 IMU 闭环。
    application/diagnostics/sentry_pitch_record.c # 仅综合视觉版选入的分拍只读记录。
    application/gimbal/gimbal_follow.c # 双 yaw 精瞄与追中计算。
    ${MC02_VEHICLE_CONFIG_SOURCE_DIR}/gimbal_input.c
    application/gimbal/gimbal_input_validation.c # 受限云台人工输入校验。
    application/cmd/vehicle/commissioning_vehicle_cmd.c # 整车统一人工来源和成对发布。
    application/cmd/vehicle/commissioning_integrated_cmd.c # 新开关矩阵下整车唯一仲裁者。
    application/cmd/vehicle/integrated_rc_mode.c # 双下准备和运动／发射模式纯计算。
    application/cmd/vehicle/commissioning_vehicle_plan.c # 整车方向跟随与目标纯计算。
    application/cmd/commissioning/commissioning_gimbal_cmd.c # 受限云台人工命令入口。
    application/cmd/commissioning/commissioning_vision_gimbal_cmd.c # 仅云台 SP 视觉诊断命令入口。
    application/shoot/shoot.c # 发射命令和拨弹时序。
    application/chassis/chassis.c # 底盘命令、反馈和电机控制。
    application/chassis/chassis_motion.c # 底盘模式和轮速目标计算。
    application/diagnostics/chassis_motion_diag.c # 底盘速度和里程计的只读编码。
    framework/modules/kinematics/chassis_kinematics.c # 轮组几何校验与运动映射。
    framework/modules/kinematics/mecanum.c # 麦轮几何到轮速的适配。
    framework/modules/kinematics/omni.c # 全向轮几何到轮速的适配。
    application/topics/chassis_topic_codec.c # 双板底盘话题的字节编解码。
    application/topics/robot_topics.c # 车型启用的话题和消息目录。
    application/diagnostics/robot_topics_diag.c # 话题统计的诊断输出。
    application/topics/robot_can_bridge.c # 双板话题与逻辑 CAN 的适配。
    application/cmd/robot_cmd.c # 遥控、视觉和控制命令仲裁。
    framework/runtime/monitoring/runtime_stats.c # 不依赖屏幕、按键和厂商库的统计服务。
    framework/runtime/tasks/robot_task_create.c # 已选任务的创建与失败处理。
    application/chassis/chassis_input_validation.c # 受限底盘车型校验不访问厂商或 RTOS 接口。
    ${MC02_VEHICLE_CONFIG_SOURCE_DIR}/sentinel_chassis_config.c # 实测几何、限值与人工映射的纯配置来源。
    application/cmd/commissioning/commissioning_chassis_cmd.c) # 受限底盘的输入与消息均走可移植接口。
foreach(source IN LISTS MC02_OPTIONAL_PORTABLE_SOURCES)
    if(source IN_LIST MC02_SELECTED_SOURCES)
        list(APPEND MC02_PORTABLE_FRAMEWORK_SOURCES "${source}")
    endif()
endforeach()
set(MC02_EXECUTABLE_SOURCES ${MC02_SELECTED_SOURCES})
list(REMOVE_ITEM MC02_EXECUTABLE_SOURCES ${MC02_PORTABLE_FRAMEWORK_SOURCES})
# 姿态适配单独持有算法后端头；不向业务目标提供第三方头路径。
set(MC02_ATTITUDE_ADAPTER_SOURCE framework/modules/algorithm/attitude_filter.c)
list(REMOVE_ITEM MC02_EXECUTABLE_SOURCES ${MC02_ATTITUDE_ADAPTER_SOURCE})
add_library(mc02_attitude_adapter OBJECT ${MC02_ATTITUDE_ADAPTER_SOURCE})
target_include_directories(mc02_attitude_adapter PRIVATE framework/modules/algorithm) # 框架姿态和矩阵接口。
mc02_apply_format_diagnostics(mc02_attitude_adapter)
if(MC02_IMU_BACKEND STREQUAL "fusion")
    target_include_directories(mc02_attitude_adapter PRIVATE framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion) # 仅适配器读取 Fusion 类型。
    set(MC02_FUSION_SOURCE framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion/FusionAhrs.c)
    list(REMOVE_ITEM MC02_EXECUTABLE_SOURCES ${MC02_FUSION_SOURCE})
    add_library(mc02_fusion_backend OBJECT ${MC02_FUSION_SOURCE})
    target_include_directories(mc02_fusion_backend PRIVATE framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion) # 上游实现所需头文件。
endif()
# 板级实现和第三方系统库分别编译；不能将未分类的业务源码留给固件入口。
set(MC02_BOARD_BACKEND_SOURCES)
set(MC02_VENDOR_SYSTEM_SOURCES)
foreach(source IN LISTS MC02_EXECUTABLE_SOURCES)
    if(source MATCHES "^(framework/platform/mc02/cubemx/Core/|framework/platform/mc02/cubemx/USB_DEVICE/|framework/platform/mc02/(bsp|startup)/|framework/platform/rtos/)" OR
       source STREQUAL "framework/runtime/diagnostics/bsp_crash_record.c" OR
       source STREQUAL "framework/runtime/log/bsp_log.c" OR
       source STREQUAL "framework/runtime/log/bsp_log_stdio.c" OR
       source STREQUAL "framework/runtime/log/float_to_string.c" OR
       source STREQUAL "framework/runtime/recovery/reset_recovery_policy.c" OR
       source STREQUAL "framework/runtime/usb/usb_transport.c" OR
       source STREQUAL "application/diagnostics/motor_ident.c")
        list(APPEND MC02_BOARD_BACKEND_SOURCES "${source}") # 板级初始化、系统适配和 BSP。
    elseif(source MATCHES "^(framework/platform/mc02/cubemx/Drivers/|framework/platform/mc02/cubemx/Middlewares/)")
        list(APPEND MC02_VENDOR_SYSTEM_SOURCES "${source}") # HAL、RTOS、USB 和 RTT 上游实现。
    endif()
endforeach()
list(REMOVE_ITEM MC02_EXECUTABLE_SOURCES ${MC02_BOARD_BACKEND_SOURCES} ${MC02_VENDOR_SYSTEM_SOURCES})
if(MC02_EXECUTABLE_SOURCES)
    # 迫使新增源码明确归属，避免它继承固件入口的 HAL 和 RTOS 头路径。
    message(FATAL_ERROR "Selected sources have no isolated target: ${MC02_EXECUTABLE_SOURCES}")
endif()
add_library(mc02_board_backend OBJECT ${MC02_BOARD_BACKEND_SOURCES})
target_include_directories(mc02_board_backend PRIVATE ${MC02_INCLUDE_DIRS} "${CMAKE_BINARY_DIR}/generated"
    application/diagnostics # 只读电机识别入口与车型电机编号。
    framework/modules/motor/dm # 达妙驱动需要自己的公开头。
    ${MC02_VEHICLE_CONFIG_SOURCE_DIR}) # 保持板级适配所需路径。
mc02_apply_format_diagnostics(mc02_board_backend)
add_library(mc02_vendor_system OBJECT ${MC02_VENDOR_SYSTEM_SOURCES})
target_include_directories(mc02_vendor_system PRIVATE ${MC02_INCLUDE_DIRS} "${CMAKE_BINARY_DIR}/generated") # 上游实现沿用当前平台配置。
add_library(mc02_portable_framework OBJECT ${MC02_PORTABLE_FRAMEWORK_SOURCES})
# 基础五项对应 INS、通信／电机、整车、设备维护和 UART 发送。
set(mc02_monitor_capacity 5)
if((MC02_PROFILE STREQUAL "robot" OR MC02_COMMISSIONING_CHASSIS) AND MC02_FEATURE_CHASSIS AND NOT MC02_COMMISSIONING_VEHICLE)
    math(EXPR mc02_monitor_capacity "${mc02_monitor_capacity} + 1") # 独立底盘。
endif()
if(MC02_PROFILE STREQUAL "robot" AND MC02_FEATURE_GIMBAL)
    math(EXPR mc02_monitor_capacity "${mc02_monitor_capacity} + 1") # 独立云台。
endif()
if(MC02_PROFILE STREQUAL "robot" AND MC02_FEATURE_SHOOTER)
    math(EXPR mc02_monitor_capacity "${mc02_monitor_capacity} + 1") # 独立发射模块。
endif()
target_compile_definitions(mc02_portable_framework PRIVATE MC02_MONITOR_CONFIGURED_CAPACITY=${mc02_monitor_capacity})
# 仅给公共目标提供接口目录；每个实际头依赖由 check_firmware_profile.py 再核验。
target_include_directories(mc02_portable_framework PRIVATE
    application
    application/chassis
    application/cmd
    application/cmd/commissioning
    application/cmd/vehicle
    application/diagnostics
    application/diagnostics/bench
    application/diagnostics/vision
    application/gimbal
    application/shoot
    application/topics
    application/vision
    framework/build
    framework/common/checksum
    framework/common/time
    framework/contracts
    framework/modules/alarm
    framework/modules/algorithm
    framework/modules/communication/can
    framework/modules/communication/legacy
    framework/modules/communication/referee
    framework/modules/communication/time_sync
    framework/modules/communication/vision
    framework/modules/control
    framework/modules/imu
    framework/modules/imu/ports
    framework/modules/input
    framework/modules/kinematics
    framework/modules/kinematics/unsupported
    framework/modules/motor
    framework/modules/motor/dji
    framework/modules/motor/dm
    framework/modules/motor/ht
    framework/modules/motor/lk
    framework/modules/remote
    framework/modules/sensors/bmi088
    framework/platform/api
    framework/platform/api/usb
    framework/platform/mc02/bsp/adc
    framework/platform/mc02/bsp/crash
    framework/platform/mc02/bsp/observation
    framework/platform/mc02/bsp/param
    framework/platform/mc02/bsp/reset_recovery
    framework/platform/mc02/bsp/safety
    framework/platform/mc02/bsp/startup
    framework/platform/mc02/bsp/watchdog
    framework/runtime/can
    framework/runtime/composition
    framework/runtime/diagnostics
    framework/runtime/health
    framework/runtime/log
    framework/runtime/messaging
    framework/runtime/monitoring
    framework/runtime/recovery
    framework/runtime/safety
    framework/runtime/startup
    framework/runtime/supervision
    framework/runtime/tasks
    framework/runtime/usb
    ${MC02_VEHICLE_CONFIG_SOURCE_DIR}
    "${CMAKE_BINARY_DIR}/generated")
mc02_apply_format_diagnostics(mc02_portable_framework)

add_executable(${MC02_OUTPUT_BASENAME}.elf ${MC02_EXECUTABLE_SOURCES}
    $<TARGET_OBJECTS:mc02_portable_framework> $<TARGET_OBJECTS:mc02_attitude_adapter>
    $<TARGET_OBJECTS:mc02_board_backend> $<TARGET_OBJECTS:mc02_vendor_system>
    ${MC02_ASM_SOURCES} ${LINKER_SCRIPT})
if(TARGET mc02_fusion_backend)
    target_sources(${MC02_OUTPUT_BASENAME}.elf PRIVATE $<TARGET_OBJECTS:mc02_fusion_backend>) # 仅选择 Fusion 时链接上游实现。
endif()
# 保留USB任务和恢复后端的静态栈使用报告，配合裸板历史最小余量核对。
set_source_files_properties(framework/platform/mc02/startup/scheduler.c framework/runtime/usb/usb_transport.c
    framework/platform/mc02/bsp/usb/usb_transport_port_stm32.c framework/platform/mc02/cubemx/USB_DEVICE/Target/usbd_conf.c
    PROPERTIES COMPILE_OPTIONS "-fstack-usage")
target_include_directories(${MC02_OUTPUT_BASENAME}.elf PRIVATE ${MC02_INCLUDE_DIRS})
target_include_directories(${MC02_OUTPUT_BASENAME}.elf PRIVATE "${CMAKE_BINARY_DIR}/generated"
    framework/modules/motor/dm) # 云台 pitch 使用达妙力矩接口。
mc02_apply_format_diagnostics(${MC02_OUTPUT_BASENAME}.elf)
mc02_add_dsp(mc02_dsp FALSE)
target_link_libraries(${MC02_OUTPUT_BASENAME}.elf PRIVATE mc02_dsp m)

add_custom_command(TARGET ${MC02_OUTPUT_BASENAME}.elf POST_BUILD
    COMMENT "生成 HEX/BIN 并显示固件大小"
    COMMAND ${CMAKE_OBJCOPY} -Oihex $<TARGET_FILE:${MC02_OUTPUT_BASENAME}.elf> ${PROJECT_BINARY_DIR}/${MC02_OUTPUT_BASENAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -Obinary $<TARGET_FILE:${MC02_OUTPUT_BASENAME}.elf> ${PROJECT_BINARY_DIR}/${MC02_OUTPUT_BASENAME}.bin
    COMMAND ${SIZE} $<TARGET_FILE:${MC02_OUTPUT_BASENAME}.elf>)

file(WRITE "${CMAKE_BINARY_DIR}/mc02-selected-sources.txt" "profile=${MC02_PROFILE}\nrole=${MC02_BOARD_ROLE}\ncommissioning_target=${MC02_COMMISSIONING_TARGET}\nvision=${MC02_VISION_TRANSPORT}\nvision_protocol=${MC02_VISION_PROTOCOL}\nimu_backend=${MC02_IMU_BACKEND}\ntarget=${MC02_OUTPUT_BASENAME}.elf\n")
foreach(source IN LISTS MC02_SELECTED_SOURCES)
    file(APPEND "${CMAKE_BINARY_DIR}/mc02-selected-sources.txt" "${source}\n")
endforeach()
