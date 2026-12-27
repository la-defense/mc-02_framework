# 固件源码按平台、当前通信依赖和板卡角色登记；新增自有 .c 必须写入对应清单。
# 本文件只列参与固件编译的源码，不控制主机测试和历史归档测试。
# 活动分支使用真实配置；独立源码选择测试可显式给出fixture，不自动回退。
if(NOT MC02_VEHICLE_CONFIG_SOURCE_DIR)
    message(FATAL_ERROR "Missing explicit vehicle configuration directory")
endif()
set(MC02_PLATFORM_C_SOURCES
    framework/platform/mc02/startup/board_entry.c
    framework/platform/mc02/cubemx/Core/Src/main.c
    framework/platform/mc02/cubemx/Core/Src/gpio.c
    framework/platform/mc02/startup/scheduler.c
    framework/platform/mc02/cubemx/Core/Src/adc.c
    framework/platform/mc02/cubemx/Core/Src/dma.c
    framework/platform/mc02/cubemx/Core/Src/fdcan.c
    framework/platform/mc02/bsp/i2c/i2c2_stm32.c
    framework/platform/mc02/cubemx/Core/Src/spi.c
    framework/platform/mc02/cubemx/Core/Src/tim.c
    framework/platform/mc02/cubemx/Core/Src/usart.c
    framework/platform/mc02/cubemx/Core/Src/stm32h7xx_it.c
    framework/platform/mc02/cubemx/Core/Src/stm32h7xx_hal_msp.c
    framework/platform/mc02/cubemx/Core/Src/stm32h7xx_hal_timebase_tim.c
    framework/platform/mc02/startup/system_stm32h7xx.c
    framework/platform/mc02/startup/sysmem.c
    framework/platform/mc02/startup/syscalls.c
    framework/platform/mc02/cubemx/USB_DEVICE/App/usb_device.c
    framework/platform/mc02/cubemx/USB_DEVICE/App/usbd_desc.c
    framework/platform/mc02/cubemx/USB_DEVICE/App/usbd_cdc_if.c
    framework/platform/mc02/cubemx/USB_DEVICE/Target/usbd_conf.c
    framework/platform/mc02/cubemx/Middlewares/Third_Party/FreeRTOS/Source/croutine.c
    framework/platform/mc02/cubemx/Middlewares/Third_Party/FreeRTOS/Source/event_groups.c
    framework/platform/mc02/cubemx/Middlewares/Third_Party/FreeRTOS/Source/list.c
    framework/platform/mc02/cubemx/Middlewares/Third_Party/FreeRTOS/Source/queue.c
    framework/platform/mc02/cubemx/Middlewares/Third_Party/FreeRTOS/Source/stream_buffer.c
    framework/platform/mc02/cubemx/Middlewares/Third_Party/FreeRTOS/Source/tasks.c
    framework/platform/mc02/cubemx/Middlewares/Third_Party/FreeRTOS/Source/timers.c
    framework/platform/mc02/cubemx/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS/cmsis_os.c
    framework/platform/mc02/cubemx/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c
    framework/platform/mc02/cubemx/Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c
    framework/platform/mc02/cubemx/Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT.c
    framework/platform/mc02/cubemx/Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c
    framework/platform/mc02/cubemx/Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c
    framework/platform/mc02/cubemx/Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.c
    framework/platform/mc02/cubemx/Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_adc.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_adc_ex.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_cortex.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma_ex.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_exti.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_fdcan.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_flash.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_flash_ex.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_gpio.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_hsem.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_i2c.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_i2c_ex.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_mdma.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pcd.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pcd_ex.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pwr.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pwr_ex.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc_ex.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_spi.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_spi_ex.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_tim.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_tim_ex.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart_ex.c
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_ll_usb.c)

set(MC02_BSP_C_SOURCES
    framework/platform/mc02/bsp/adapters/platform_power_stm32.c # MC-02 电源使能映射，裸板固件禁止开启。
    framework/platform/mc02/bsp/startup/platform_feature_startup.c # 按启用功能准备当前板载 SPI 与 PWM。
    framework/platform/mc02/bsp/bindings/platform_uart_irq_stm32.c # 按串口管理自身和专用 DMA 中断。
    framework/platform/mc02/bsp/adapters/platform_exti_stm32.c # 逐引脚处理板载 IMU 的共享 EXTI 组。
    framework/runtime/startup/platform_startup_wait.c # 启动前固定期限与检查次数。
    framework/runtime/startup/platform_clock_guard.c # 主时钟配置所需的固定上限。
    framework/platform/rtos/freertos/platform_os_freertos.c # 任务接口的 FreeRTOS 后端。
    framework/runtime/tasks/platform_periodic.c # 固定拍点不随任务耗时漂移。
    framework/platform/rtos/freertos/platform_periodic_freertos.c # 任务用 FreeRTOS 计数按绝对时刻等待。
    framework/platform/rtos/freertos/platform_task_batch_freertos.c # 协调任务的短暂创建批次。
    framework/platform/rtos/freertos/platform_signal_freertos.c # 可合并任务信号位的 FreeRTOS 后端。
    framework/platform/mc02/bsp/os/platform_sync_freertos.c # 任务临界区与原有毫秒时钟的后端。
    framework/platform/rtos/freertos/platform_task_stats_freertos.c # 有界任务运行统计的 FreeRTOS 后端。
    framework/platform/mc02/bsp/os/platform_irq_stm32.c # STM32 中断屏蔽状态保存与恢复。
    framework/platform/mc02/bsp/bindings/board_can_stm32.c # MC-02 逻辑 CAN 编号和 FDCAN 控制器的板级绑定。
    framework/platform/mc02/bsp/bindings/board_spi_stm32.c # MC-02 逻辑 SPI 编号与控制器绑定。
    framework/platform/mc02/bsp/bindings/board_gpio_stm32.c # MC-02 逻辑 GPIO 与板载片选绑定。
    framework/platform/mc02/bsp/adapters/platform_pwm_stm32.c # 板载加热 PWM 的逻辑通道适配。
    framework/platform/mc02/bsp/adapters/platform_adc_stm32.c # 电源电压逻辑模拟输入适配。
    framework/platform/mc02/bsp/adc/bsp_adc_calibration.c # ADC 偏移校准使用启动总期限。
    framework/platform/mc02/bsp/can/platform_can_stm32.c # 逻辑 CAN 总线的发送队列适配。
    framework/platform/mc02/bsp/can/platform_can_oneshot_stm32.c # 一次性 CAN 命令的逻辑总线适配。
    framework/platform/mc02/bsp/adapters/platform_spi_blocking_stm32.c # 同步 SPI 状态与阻塞模式检查。
    framework/platform/mc02/bsp/adapters/platform_spi_register_stm32.c # 逻辑 SPI 总线和片选注册。
    framework/platform/mc02/bsp/adapters/platform_pwm_legacy_stm32.c # 旧 PWM 注册行为放在板级后端。
    framework/platform/mc02/bsp/can/platform_can_status_stm32.c # 逻辑 CAN 控制器状态查询。
    framework/platform/mc02/bsp/can/platform_can_periodic_stm32.c # 逻辑 CAN 周期发送及发送前检查。
    framework/platform/mc02/bsp/can/platform_can_rx_stm32.c # 逻辑 CAN 接收端点适配。
    framework/platform/mc02/bsp/can/platform_can_start_stm32.c # 逻辑 CAN 总线的独立启动入口。
    framework/platform/mc02/bsp/bindings/board_numeric_caps_mc02.c # MC-02 数值硬件和当前编译能力声明。
    framework/platform/mc02/bsp/bindings/ins_sensor_mc02.c # INS 与板载 BMI088 的 SPI 绑定。
    framework/platform/mc02/bsp/adapters/platform_probe_stm32.c # 原有 DWT 周期计数与短时探针适配。
    framework/platform/mc02/bsp/adapters/platform_delay_500us_stm32.c # BMI088 标定样本之间的短等待。
    framework/platform/mc02/bsp/adapters/platform_probe_elapsed_stm32.c # 原有短时探针的微秒耗时查询。
    framework/platform/mc02/bsp/adapters/platform_time_us_stm32.c # 保留现有微秒运行时间的框架入口。
    framework/platform/mc02/bsp/adapters/platform_timeline_ms_stm32.c # 保留现有浮点毫秒诊断时间。
    framework/platform/mc02/bsp/adapters/platform_dispatch_stm32.c # 任务派发绑定到现有 CAN 和串口队列。
    framework/platform/mc02/bsp/adapters/platform_maintenance_stm32.c # 周期维护绑定到原有 SPI、ADC 和 CAN 入口。
    framework/platform/mc02/bsp/can/platform_can_diagnostic_stm32.c # 显式启用时才连接板级 CAN 回环诊断。
    framework/platform/mc02/bsp/adapters/platform_context_stm32.c # 查询当前线程或异常处理上下文。
    framework/platform/mc02/bsp/adapters/platform_startup_delay_stm32.c # 保留调度器启动前的 DWT 等待。
    framework/platform/mc02/bsp/startup/platform_clock_startup_stm32.c # H723 时钟配置固定期限与失败恢复。
    framework/platform/mc02/bsp/adapters/platform_safety_stm32.c # 核心故障与看门狗绑定到原有安全路径。
    framework/platform/rtos/freertos/platform_scheduler_freertos.c # 查询调度器的既有运行状态。
    framework/platform/mc02/bsp/bindings/board_uart_stm32.c # MC-02 逻辑 UART 与物理串口绑定。
    framework/platform/mc02/bsp/bindings/platform_uart_stm32.c # 逻辑 UART 接收注册与重启适配。
    framework/platform/mc02/bsp/bindings/platform_uart_tx_stm32.c # 逻辑 UART 发送队列适配。
    framework/platform/mc02/bsp/bindings/platform_uart_task_stm32.c # UART 发送服务任务创建适配。
    framework/platform/mc02/bsp/observation/bsp_observation.c
    framework/platform/mc02/bsp/startup/bsp_init.c
    framework/platform/mc02/bsp/os/callback_dispatch.c
    framework/platform/mc02/bsp/adc/bsp_adc.c
    framework/platform/mc02/bsp/can/bsp_can.c
    framework/platform/mc02/bsp/crash/bsp_crash.c
    framework/platform/mc02/bsp/crash/bsp_crash_frame.c
    framework/platform/mc02/bsp/crash/bsp_crash_guard.c
    framework/runtime/diagnostics/bsp_crash_record.c
    framework/platform/mc02/bsp/dwt/bsp_dwt.c
    framework/platform/mc02/bsp/flash/bsp_flash.c
    framework/platform/mc02/bsp/gpio/bsp_gpio.c
    framework/platform/mc02/bsp/i2c/bsp_iic.c
    framework/runtime/log/bsp_log.c
    framework/platform/mc02/bsp/log/bsp_log_port_stm32.c
    framework/runtime/log/bsp_log_stdio.c
    framework/runtime/log/float_to_string.c
    framework/platform/mc02/bsp/param/bsp_param.c
    framework/platform/mc02/bsp/pwm/bsp_pwm.c
    framework/platform/mc02/bsp/reset_recovery/bsp_reset_recovery.c
    framework/runtime/recovery/reset_recovery_policy.c
    framework/platform/mc02/bsp/safety/bsp_safety.c
    framework/platform/mc02/bsp/safety/bsp_safety_error.c
    framework/platform/mc02/bsp/spi/bsp_spi.c
    framework/runtime/usb/usb_transport.c
    framework/platform/mc02/bsp/usb/usb_transport_port_stm32.c
    framework/platform/mc02/bsp/usart/bsp_usart.c
    framework/platform/mc02/bsp/usart/bsp_usart_tx.c
    framework/platform/mc02/bsp/usart/usart_tx_port.c
    framework/platform/mc02/bsp/usart/usart_tx_task.c
    framework/platform/mc02/bsp/watchdog/bsp_watchdog.c
    framework/platform/mc02/bsp/ws2812/ws2812.c)

set(MC02_COMMON_MODULE_C_SOURCES
    framework/modules/algorithm/attitude_filter.c
    framework/modules/algorithm/QuaternionEKF.c
    framework/modules/algorithm/controller.c
    framework/common/checksum/crc.c
    framework/modules/algorithm/kalman_filter.c
    framework/modules/algorithm/math_utils.c
    framework/modules/algorithm/sample_filter.c
    framework/modules/algorithm/vector3.c
    framework/modules/sensors/bmi088/bmi088.c
    framework/runtime/monitoring/daemon.c
    framework/runtime/monitoring/daemon_event_task.c
    ${MC02_VEHICLE_CONFIG_SOURCE_DIR}/imu_mount.c
    framework/modules/imu/ins_task.c
    framework/runtime/messaging/message_center.c
    framework/modules/motor/dji/dji_motor.c
    framework/modules/motor/dji/dji_motor_control_config.c # 车型检查和 DJI 电机登记共用的纯配置检查。
    framework/platform/mc02/bsp/diagnostics/dji_can_diagnostic_stm32.c # 已选 DJI 驱动的板级回环诊断，默认不启用。
    framework/modules/motor/ht/HT04.c
    framework/modules/motor/lk/LK9025.c
    framework/modules/motor/motor_feedback.c
    framework/modules/motor/motor_pid.c
    framework/runtime/tasks/motor_task.c
    framework/modules/experimental/power/power_manager.c
    framework/modules/communication/referee/referee_task.c
    framework/modules/communication/referee/referee_tx_budget.c
    framework/modules/communication/referee/rm_referee.c
    framework/modules/remote/remote_control.c
    framework/modules/remote/remote_safety.c
    framework/runtime/safety/robot_safety.c
    framework/runtime/safety/can_recovery.c # 核心反馈与新命令的恢复顺序。
    framework/runtime/safety/robot_control_policy.c # 安全管理所需的纯C模式策略。
    framework/platform/mc02/bsp/super_cap/super_cap.c
    framework/runtime/monitoring/task_monitor.c
    framework/modules/alarm/buzzer.c
    framework/modules/alarm/led.c
    framework/modules/alarm/robot_alarm.c
    framework/modules/alarm/robot_alarm_policy.c)

if(MC02_IMU_BACKEND STREQUAL "fusion")
    list(APPEND MC02_COMMON_MODULE_C_SOURCES framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion/FusionAhrs.c)
endif()

if(MC02_FEATURE_COMMAND AND MC02_FEATURE_REMOTE)
    list(APPEND MC02_COMMON_MODULE_C_SOURCES
        framework/modules/input/std_cmd.c # 人工输入的 SI 单位及期限检查。
        framework/modules/input/std_cmd_remote.c) # 遥控和键盘按车型映射。
endif()

set(MC02_APPLICATION_COMMON_C_SOURCES
    framework/runtime/tasks/robot_task.c # 常驻任务的周期执行与监控。
    framework/runtime/startup/ins_startup.c # 姿态初始化和按车型分类的失败处理。
    framework/runtime/startup/log_startup.c # 按车型核心依赖检查日志出口。
    framework/runtime/can/robot_can_guard.c # 诊断后传播总线隔离与依赖失败。
    framework/runtime/can/robot_can_runtime.c # 按车型核心依赖观察运行期 CAN 故障。
    framework/runtime/can/robot_can_motor_recovery.c # 将核心电机配置对应到恢复反馈。
    framework/runtime/can/robot_can_recovery_coordinator.c # 在单板命令周期推进恢复检查。
    framework/runtime/can/robot_can_capacity.c # 启动前检查 CAN 端点容量。
    framework/runtime/can/robot_can_requirements.c # 汇总车型实际 CAN 端点需求。
    framework/runtime/startup/robot_startup.c # 启动协调者按顺序完成设备与任务准备。
    framework/runtime/tasks/robot_monitor_plan.c # 按车型依赖选择姿态任务监控角色。
    framework/runtime/tasks/robot_task_create.c # 使用框架接口创建现有整车任务。
    framework/runtime/startup/init_diagnostic.c
    framework/runtime/health/vehicle_health.c
    application/diagnostics/vehicle_health_diag.c
    framework/platform/mc02/bsp/adapters/vehicle_health_port_stm32.c
    framework/runtime/startup/pre_scheduler.c
    application/robot.c
    framework/runtime/supervision/robot_power.c # 车型电源阶段及模块依赖协调。
    framework/runtime/supervision/robot_param_guard.c # Flash 维护与可选温控保护的配对。
    framework/runtime/config/vehicle_validation.c
    framework/runtime/composition/module_plan.c
    framework/runtime/composition/vehicle_selection.c
    ${MC02_VEHICLE_CONFIG_SOURCE_DIR}/sentinel_chassis_config.c # 实测几何、限值与人工映射的唯一来源。
    ${MC02_VEHICLE_CONFIG_SOURCE_DIR}/sentinel_config.c)
set(MC02_APPLICATION_SINGLE_C_SOURCES
    application/chassis/chassis.c
    application/chassis/chassis_motion.c
    application/cmd/robot_cmd.c
    application/cmd/robot_manual_motion.c # 人工 SI 意图到现有应用单位的转换。
    application/gimbal/gimbal.c
    framework/modules/control/gimbal_smc.c
    application/gimbal/gimbal_pitch.c # 达妙 pitch 的外部 IMU 闭环。
    application/gimbal/gimbal_follow.c # 双 yaw 精瞄与追中计算。
    application/shoot/shoot.c)
if(MC02_FEATURE_COMMAND AND MC02_FEATURE_REMOTE AND MC02_SELECTED_DRIVER_DJI)
    list(APPEND MC02_APPLICATION_SINGLE_C_SOURCES
        framework/runtime/supervision/robot_control_feedback.c # 汇总车型启用机构的实际反馈及其期限。
        framework/runtime/supervision/robot_control_feedback_runtime.c) # 单板命令任务采集与提交整车反馈。
endif()
set(MC02_APPLICATION_CHASSIS_C_SOURCES
    application/topics/robot_can_bridge.c
    application/chassis/chassis.c
    application/chassis/chassis_motion.c)
set(MC02_APPLICATION_GIMBAL_C_SOURCES
    application/topics/robot_can_bridge.c
    application/cmd/robot_cmd.c
    application/cmd/robot_manual_motion.c # 云台侧人工意图转换。
    application/gimbal/gimbal.c
    framework/modules/control/gimbal_smc.c
    application/gimbal/gimbal_pitch.c # 云台 pitch 闭环在单板与云台板共用。
    application/gimbal/gimbal_follow.c # 双 yaw 精瞄与追中计算。
    application/shoot/shoot.c)
set(MC02_APPLICATION_GIMBAL_COMMISSIONING_C_SOURCES
    application/gimbal/gimbal.c
    framework/modules/control/gimbal_smc.c
    application/gimbal/gimbal_pitch.c
    application/gimbal/gimbal_follow.c
    application/cmd/commissioning/commissioning_gimbal_cmd.c
    ${MC02_VEHICLE_CONFIG_SOURCE_DIR}/gimbal_input.c
    application/gimbal/gimbal_input_validation.c
    application/topics/robot_topics.c
    framework/runtime/supervision/robot_control_feedback.c
    framework/runtime/supervision/robot_control_feedback_runtime.c)

if(MC02_PROFILE STREQUAL "robot" OR MC02_COMMISSIONING_CHASSIS)
    list(APPEND MC02_APPLICATION_COMMON_C_SOURCES
        application/topics/chassis_topic_codec.c
        application/topics/robot_topics.c
        application/diagnostics/robot_topics_diag.c)
endif()
set(MC02_NEEDS_TIME_MAPPING FALSE)
if(MC02_FEATURE_HEATER)
    # 温控未选用时不编译加热器驱动；禁热状态下的长操作仍由任务监控限时。
    list(APPEND MC02_COMMON_MODULE_C_SOURCES framework/modules/imu/imu_heater.c)
endif()
if(MC02_FEATURE_VISION)
    if(NOT MC02_COMMISSIONING_INTEGRATED_VISION OR MC02_VISION_PROTOCOL STREQUAL "v2")
        list(APPEND MC02_COMMON_MODULE_C_SOURCES application/vision/ins_telemetry.c)
    endif()
    if(MC02_BENCH_PROTOCOL_OBSERVER)
        list(APPEND MC02_COMMON_MODULE_C_SOURCES application/diagnostics/vision/vision_protocol_observer.c) # 只读接收结果。
        if(MC02_BENCH_SMC_OBSERVER)
            list(APPEND MC02_COMMON_MODULE_C_SOURCES
                application/diagnostics/vision/vision_smc_observer.c # 两帧间只统计导数造成的差异。
                framework/modules/control/gimbal_smc.c) # 只引用数学函数，不编入云台任务或电机。
        endif()
    endif()
    list(APPEND MC02_COMMON_MODULE_C_SOURCES application/vision/master_process.c)
    if(NOT MC02_BENCH_SMC_OBSERVER)
        list(APPEND MC02_COMMON_MODULE_C_SOURCES application/vision/vision_control.c) # 试算版不编入视觉命令转换。
    endif()
    if(MC02_VISION_PROTOCOL STREQUAL "v2")
        list(APPEND MC02_COMMON_MODULE_C_SOURCES framework/modules/communication/vision/vision_protocol_v2.c)
        set(MC02_NEEDS_TIME_MAPPING TRUE)
    else()
        list(APPEND MC02_COMMON_MODULE_C_SOURCES framework/modules/communication/vision/vision_protocol.c)
    endif()
endif()

# 只有双板固件使用板间话题与时间交换；单板不占用这些源码。
if(MC02_PROFILE STREQUAL "robot" AND NOT MC02_BOARD_ROLE STREQUAL "single")
    list(APPEND MC02_COMMON_MODULE_C_SOURCES
        framework/modules/communication/can/can_topic_wire.c
        framework/modules/communication/can/can_topic_transport.c
        framework/modules/communication/can/can_topic_bridge.c
        framework/modules/communication/can/can_topic_link.c
        framework/modules/communication/can/can_time_sync.c)
    set(MC02_NEEDS_TIME_MAPPING TRUE)
endif()
if(MC02_NEEDS_TIME_MAPPING)
    list(APPEND MC02_COMMON_MODULE_C_SOURCES framework/modules/communication/time_sync/time_mapping.c)
endif()

# 未启用模块连同其输出驱动退出源码清单；依赖者使用同一份生成选择。
if(MC02_FEATURE_RUNTIME_STATS)
    list(APPEND MC02_COMMON_MODULE_C_SOURCES framework/runtime/monitoring/runtime_stats.c)
endif()
if(NOT MC02_FEATURE_ALARM)
    list(FILTER MC02_COMMON_MODULE_C_SOURCES EXCLUDE REGEX "^framework/modules/alarm/")
    list(REMOVE_ITEM MC02_BSP_C_SOURCES framework/platform/mc02/bsp/ws2812/ws2812.c)
else()
    list(APPEND MC02_BSP_C_SOURCES framework/platform/mc02/bsp/adapters/platform_buzzer_mc02.c) # 板载蜂鸣器 PWM 绑定。
    list(APPEND MC02_BSP_C_SOURCES framework/platform/mc02/bsp/adapters/platform_rgb_mc02.c) # 板载 RGB 异步输出绑定。
    list(APPEND MC02_APPLICATION_COMMON_C_SOURCES framework/runtime/startup/alarm_startup.c) # 按依赖处理告警降级。
endif()
foreach(pair IN ITEMS "DJI;dji/dji_motor.c" "LK;lk/LK9025.c" "HT;ht/HT04.c")
    list(GET pair 0 driver)
    list(GET pair 1 implementation)
    if(NOT MC02_SELECTED_DRIVER_${driver})
        list(REMOVE_ITEM MC02_COMMON_MODULE_C_SOURCES "framework/modules/motor/${implementation}")
    endif()
endforeach()
if(NOT MC02_SELECTED_DRIVER_DJI)
    list(REMOVE_ITEM MC02_COMMON_MODULE_C_SOURCES framework/platform/mc02/bsp/diagnostics/dji_can_diagnostic_stm32.c) # 无 DJI 电机时不编入诊断。
    list(REMOVE_ITEM MC02_COMMON_MODULE_C_SOURCES framework/modules/motor/dji/dji_motor_control_config.c) # 无 DJI 电机时无需校验这类控制来源。
endif()
if(MC02_SELECTED_DRIVER_DM)
    list(APPEND MC02_COMMON_MODULE_C_SOURCES framework/platform/mc02/bsp/motor/dm/dmmotor.c) # 达妙力矩驱动与独立任务。
endif()
if(MC02_PLATFORM_TIM5_PERIODIC)
    list(APPEND MC02_BSP_C_SOURCES framework/platform/mc02/bsp/adapters/platform_periodic_tim5_stm32.c) # 底盘唤醒或独立定时自测使用 TIM5。
endif()
if(MC02_SELECTED_DRIVER_HT)
    list(APPEND MC02_BSP_C_SOURCES framework/platform/mc02/bsp/adapters/platform_ht_delay_stm32.c) # 仅 HT 沿用的初始化忙等。
endif()
if(NOT MC02_FEATURE_SUPERCAP)
    list(REMOVE_ITEM MC02_COMMON_MODULE_C_SOURCES framework/platform/mc02/bsp/super_cap/super_cap.c)
else()
    list(APPEND MC02_APPLICATION_COMMON_C_SOURCES framework/platform/mc02/bsp/adapters/chassis_supercap_legacy.c) # 保留旧电容启动检查与板级绑定。
endif()
if(NOT MC02_FEATURE_MOTOR_CONTROL AND NOT MC02_FEATURE_COMM_DISPATCH)
    list(REMOVE_ITEM MC02_COMMON_MODULE_C_SOURCES framework/runtime/tasks/motor_task.c)
endif()
if(NOT MC02_FEATURE_REFEREE)
    list(REMOVE_ITEM MC02_COMMON_MODULE_C_SOURCES framework/modules/communication/referee/referee_task.c
        framework/modules/communication/referee/referee_tx_budget.c framework/modules/communication/referee/rm_referee.c)
endif()
if(NOT MC02_FEATURE_REMOTE)
    list(REMOVE_ITEM MC02_COMMON_MODULE_C_SOURCES framework/modules/remote/remote_control.c
        framework/modules/remote/remote_safety.c)
endif()
if(MC02_FEATURE_CHASSIS)
    list(APPEND MC02_APPLICATION_COMMON_C_SOURCES framework/modules/kinematics/chassis_kinematics.c
        "framework/modules/kinematics/${MC02_CHASSIS_TYPE}.c")
endif()

# 按配置追加确实被入口调用的可选实现；其他保留模块不进入固件。
set(MC02_SELECTED_SOURCES ${MC02_PLATFORM_C_SOURCES} ${MC02_BSP_C_SOURCES} ${MC02_COMMON_MODULE_C_SOURCES} ${MC02_APPLICATION_COMMON_C_SOURCES})
if(MC02_COMMISSIONING_FRICTION)
    list(APPEND MC02_SELECTED_SOURCES application/cmd/commissioning/commissioning_friction.c
        application/topics/robot_topics.c framework/runtime/supervision/robot_control_feedback.c
        framework/runtime/supervision/robot_control_feedback_runtime.c)
elseif(MC02_COMMISSIONING_LOADER)
    list(APPEND MC02_SELECTED_SOURCES application/cmd/commissioning/commissioning_loader.c
        application/topics/robot_topics.c framework/runtime/supervision/robot_control_feedback.c
        framework/runtime/supervision/robot_control_feedback_runtime.c)
elseif(MC02_COMMISSIONING_VEHICLE)
    set(vehicle_sources ${MC02_APPLICATION_GIMBAL_COMMISSIONING_C_SOURCES})
    list(REMOVE_ITEM vehicle_sources application/cmd/commissioning/commissioning_gimbal_cmd.c)
    if(MC02_COMMISSIONING_INTEGRATED)
        list(APPEND MC02_SELECTED_SOURCES application/cmd/vehicle/commissioning_integrated_cmd.c
            application/cmd/vehicle/integrated_rc_mode.c)
        if(MC02_COMMISSIONING_INTEGRATED_VISION)
            list(APPEND MC02_SELECTED_SOURCES application/diagnostics/sentry_pitch_record.c)
        else()
            list(APPEND MC02_SELECTED_SOURCES application/cmd/commissioning/commissioning_friction.c)
        endif()
    else()
        list(APPEND MC02_SELECTED_SOURCES application/cmd/vehicle/commissioning_vehicle_cmd.c)
    endif()
    list(APPEND MC02_SELECTED_SOURCES ${vehicle_sources}
        application/cmd/vehicle/commissioning_vehicle_plan.c
        application/cmd/robot_manual_motion.c
        application/chassis/chassis_input_validation.c
        application/chassis/chassis.c
        application/chassis/chassis_motion.c
        application/diagnostics/chassis_motion_diag.c)
elseif(MC02_COMMISSIONING_VISION_GIMBAL)
    set(gimbal_vision_sources ${MC02_APPLICATION_GIMBAL_COMMISSIONING_C_SOURCES})
    list(REMOVE_ITEM gimbal_vision_sources application/cmd/commissioning/commissioning_gimbal_cmd.c)
    list(APPEND MC02_SELECTED_SOURCES ${gimbal_vision_sources}
        application/cmd/commissioning/commissioning_vision_gimbal_cmd.c)
elseif(MC02_COMMISSIONING_GIMBAL)
    list(APPEND MC02_SELECTED_SOURCES ${MC02_APPLICATION_GIMBAL_COMMISSIONING_C_SOURCES})
elseif(MC02_COMMISSIONING_CHASSIS)
    list(APPEND MC02_SELECTED_SOURCES        application/chassis/chassis_input_validation.c # 启动前检查受限底盘的人工配置。
        application/cmd/commissioning/commissioning_chassis_cmd.c # 受限底盘只发布本地人工控制目标。
        application/cmd/robot_manual_motion.c # 复用既有人工单位换算。
        application/chassis/chassis.c # 四轮登记与独立底盘任务。
        application/diagnostics/chassis_motion_diag.c # 受限调试串口按需读取轮速估计和里程计。
        application/chassis/chassis_motion.c # 保留车型设定的轮速上限。
        framework/runtime/supervision/robot_control_feedback.c # 核对每个必需的轮电机。
        framework/runtime/supervision/robot_control_feedback_runtime.c) # 将轮组反馈期限独立交给安全管理。
elseif(MC02_PROFILE STREQUAL "robot")
    if(MC02_BOARD_ROLE STREQUAL "single")
        list(APPEND MC02_SELECTED_SOURCES ${MC02_APPLICATION_SINGLE_C_SOURCES})
    elseif(MC02_BOARD_ROLE STREQUAL "chassis")
        list(APPEND MC02_SELECTED_SOURCES ${MC02_APPLICATION_CHASSIS_C_SOURCES})
    else()
        list(APPEND MC02_SELECTED_SOURCES ${MC02_APPLICATION_GIMBAL_C_SOURCES})
    endif()
    if(MC02_ENABLE_REFEREE_UI)
        list(APPEND MC02_SELECTED_SOURCES framework/modules/communication/referee/referee_UI.c)
    endif()
else()
    if(MC02_BENCH_RC_DIAGNOSTICS)
        list(APPEND MC02_SELECTED_SOURCES application/diagnostics/bench/remote_bench.c)
    endif()
    if(MC02_BENCH_REFEREE_DIAGNOSTICS)
        list(APPEND MC02_SELECTED_SOURCES application/diagnostics/bench/referee_bench.c)
    endif()
    if(MC02_BENCH_USB_DIAGNOSTICS)
        list(APPEND MC02_SELECTED_SOURCES framework/platform/mc02/bsp/diagnostics/usb_diagnostic.c)
    endif()
    if(MC02_BENCH_MOTOR_IDENT_DIAGNOSTICS)
        list(APPEND MC02_SELECTED_SOURCES application/diagnostics/motor_ident.c) # 只登记反馈的识别入口。
    endif()
endif()

foreach(source IN LISTS MC02_SELECTED_SOURCES)
    if(NOT EXISTS "${CMAKE_SOURCE_DIR}/${source}")
        message(FATAL_ERROR "源码清单中的文件不存在：${source}")
    endif()
endforeach()

# 观测模块只引用当前配置登记的源码，避免诊断功能强行链接未选驱动。
function(mc02_set_observation_source_flag flag source)
    list(FIND MC02_SELECTED_SOURCES "${source}" source_index)
    if(source_index EQUAL -1)
        add_compile_definitions(${flag}=0)
    else()
        add_compile_definitions(${flag}=1)
    endif()
endfunction()
mc02_set_observation_source_flag(MC02_OBS_HAS_INS framework/modules/imu/ins_task.c)
mc02_set_observation_source_flag(MC02_OBS_HAS_MOTOR framework/runtime/tasks/motor_task.c)
mc02_set_observation_source_flag(MC02_OBS_HAS_DJI framework/modules/motor/dji/dji_motor.c)
mc02_set_observation_source_flag(MC02_OBS_HAS_CAN framework/platform/mc02/bsp/can/bsp_can.c)
mc02_set_observation_source_flag(MC02_OBS_HAS_UART framework/platform/mc02/bsp/usart/usart_tx_task.c)
mc02_set_observation_source_flag(MC02_OBS_HAS_USB framework/runtime/usb/usb_transport.c)
set(MC02_EXTRA_INCLUDE_DIRS
    framework/modules/motor/dm # 平台驱动与上层共用 DM 对外接口。
    framework/modules/imu/ports # 安装修正和传感器接口。
    framework/common/checksum
    framework/common/time
    framework/modules/communication/vision
    application application/topics framework/build framework/contracts framework/runtime/can framework/runtime/composition framework/runtime/health framework/runtime/startup framework/runtime/supervision framework/runtime/tasks
    application/gimbal framework/build framework/contracts framework/runtime/composition
    framework/contracts
    framework/modules/motor framework/runtime/tasks
    framework/platform/mc02/bsp/os framework/platform/mc02/bsp/startup)
