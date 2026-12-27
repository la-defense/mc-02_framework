# 主机行为回归入口：CMake 配置后构建，再用 CTest 执行；硬件操作不在此处运行。
cmake_minimum_required(VERSION 3.21)
project(mc02_host_tests C)
# 旧头文件按责任拆开后，每组只授予原来需要它的测试；替身仍使用 BEFORE。
set(MC02_TEST_BSP_BOARD_INCLUDES
    ../../framework/platform/api
    ../../framework/platform/mc02/bsp/bindings
    ../../framework/platform/mc02/bsp/startup)
set(MC02_TEST_BSP_OS_INCLUDES
    ../../framework/platform/api
    ../../framework/runtime/startup)
set(MC02_TEST_BSP_LOG_INCLUDES
    ../../framework/platform/mc02/bsp/diagnostics
    ../../framework/runtime/log)
set(MC02_TEST_BSP_USART_INCLUDES
    ../../framework/platform/api
    ../../framework/platform/mc02/bsp/usart)
set(MC02_TEST_BSP_DWT_INCLUDES
    ../../framework/platform/api
    ../../framework/platform/mc02/bsp/dwt)
set(MC02_TEST_BSP_CRASH_INCLUDES
    ../../framework/platform/mc02/bsp/crash
    ../../framework/runtime/diagnostics)
set(MC02_TEST_BSP_RESET_RECOVERY_INCLUDES
    ../../framework/platform/mc02/bsp/reset_recovery
    ../../framework/runtime/recovery)
set(MC02_TEST_BSP_USB_INCLUDES
    ../../framework/platform/api/usb
    ../../framework/platform/mc02/bsp/diagnostics
    ../../framework/platform/mc02/bsp/usb
    ../../framework/runtime/usb)
set(MC02_TEST_BSP_CAN_INCLUDES
    ../../framework/platform/api
    ../../framework/platform/mc02/bsp/can)
set(MC02_TEST_BSP_INCLUDES
    ../../framework/platform/mc02/bsp/os
    ../../framework/platform/mc02/bsp/startup)
set(MC02_TEST_BSP_SPI_INCLUDES
    ../../framework/platform/api
    ../../framework/platform/mc02/bsp/spi)

# 旧头文件按责任拆开后，每组只授予原来需要它的测试；替身仍使用 BEFORE。
set(MC02_TEST_MODULES_ALGORITHM_INCLUDES
    ../../framework/modules/algorithm
    ../../framework/common/checksum)
set(MC02_TEST_MODULES_REMOTE_INCLUDES
    ../../application/diagnostics/bench
    ../../framework/modules/remote)
set(MC02_TEST_MODULES_IMU_INCLUDES
    ../../framework/modules/imu
    ../../framework/modules/imu/ports)
set(MC02_TEST_MODULES_MOTOR_INCLUDES
    ../../framework/modules/motor
    ../../framework/runtime/tasks)
set(MC02_TEST_MODULES_REFEREE_INCLUDES
    ../../application/diagnostics/bench
    ../../framework/modules/communication/referee)
set(MC02_TEST_MODULES_CAN_COMM_INCLUDES
    ../../framework/modules/communication/can
    ../../framework/modules/communication/legacy)
set(MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES
    ../../framework/common/time
    ../../framework/runtime/messaging)
set(MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES
    ../../application/diagnostics/vision
    ../../application/vision
    ../../framework/modules/communication/vision)

# 旧头文件按责任拆开后，每组只授予原来需要它的测试；替身仍使用 BEFORE。
set(MC02_TEST_APPLICATION_CMD_INCLUDES
    ../../application/cmd
    ../../application/cmd/commissioning
    ../../application/cmd/vehicle)
set(MC02_TEST_APPLICATION_INCLUDES
    ../../application
    ../../application/topics
    ../../framework/build
    ../../framework/contracts
    ../../framework/runtime/can
    ../../framework/runtime/composition
    ../../framework/runtime/health
    ../../framework/runtime/startup
    ../../framework/runtime/supervision
    ../../framework/runtime/tasks)
set(MC02_TEST_APPLICATION_CONFIG_INCLUDES
    ../../application/gimbal
    ../../framework/build
    ../../framework/contracts
    ../../framework/runtime/composition)
set(MC02_TEST_APPLICATION_TOPICS_INCLUDES
    ../../application/diagnostics
    ../../application/topics
    ../../framework/contracts
    ../../framework/runtime/can)
set(MC02_TEST_APPLICATION_CHASSIS_INCLUDES
    ../../application/chassis
    ../../application/diagnostics
    ../../framework/modules/kinematics
    ../../framework/modules/kinematics/unsupported
    ../../framework/platform/api)
set(MC02_TEST_APPLICATION_GIMBAL_INCLUDES
    ../../application/gimbal
    ../../framework/modules/control)

# 已配置分支必须使用活动源码，不能因移动目录丢失数据而误用旧夹具。
include(../../framework/build/mc02_product.cmake)
if(MC02_PRODUCT_CONFIGURED)
    set(MC02_HOST_SENTINEL_CONFIG_DIR "${MC02_REPO_ROOT}/${MC02_VEHICLE_CONFIG_SOURCE_DIR}")
else()
    set(MC02_HOST_SENTINEL_CONFIG_DIR "${CMAKE_CURRENT_LIST_DIR}/../fixtures/sentinel_robot")
endif()
if(NOT EXISTS "${MC02_HOST_SENTINEL_CONFIG_DIR}/sentinel_chassis_config.c")
    message(FATAL_ERROR "Missing expected host configuration: ${MC02_HOST_SENTINEL_CONFIG_DIR}")
endif()
message(STATUS "Host configuration: ${MC02_HOST_SENTINEL_CONFIG_DIR}")
# 只有通用遥控输入模块读取这些标定量，不把车型目录撒到所有测试的搜索路径中。
set_source_files_properties(../../application/cmd/robot_cmd.c PROPERTIES
    INCLUDE_DIRECTORIES "${MC02_HOST_SENTINEL_CONFIG_DIR}")
include(../../framework/build/mc02_ccache.cmake)
mc02_enable_ccache()
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
include(../../framework/build/mc02_format_diagnostics.cmake)
mc02_check_format_diagnostics()
# 生产纯数值模块供独立测试和INS／BMI088／HT04调用方共同链接。
add_library(mc02_numeric STATIC ../../framework/modules/algorithm/math_utils.c
  ../../framework/modules/algorithm/vector3.c ../../framework/modules/algorithm/sample_filter.c)
target_include_directories(mc02_numeric PUBLIC ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_features(mc02_numeric PUBLIC c_std_11)
target_compile_options(mc02_numeric PRIVATE -fno-fast-math)
if(UNIX)
  target_link_libraries(mc02_numeric PUBLIC m)
endif()
include(../../framework/build/mc02_dsp.cmake)
mc02_add_dsp(mc02_dsp_host TRUE)
# 人工输入适配直接编译生产纯C实现，Release也用显式检查验证失败输出和期限。
add_executable(std_cmd_test std_cmd_test.c ../../framework/modules/input/std_cmd.c)
add_executable(std_cmd_remote_test std_cmd_remote_test.c ../../framework/modules/input/std_cmd.c
  ../../framework/modules/input/std_cmd_remote.c) # 使用人工测试配置验证遥控来源转换。
target_include_directories(std_cmd_remote_test PRIVATE . ../../framework/modules/input ${MC02_TEST_MODULES_REMOTE_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_options(std_cmd_remote_test PRIVATE -Wall -Wextra -Werror)
if(UNIX)
  target_link_libraries(std_cmd_remote_test PRIVATE m)
endif()
add_test(NAME production_std_cmd_remote_adapter COMMAND std_cmd_remote_test)
add_executable(robot_manual_motion_test robot_manual_motion_test.c ../../application/cmd/robot_manual_motion.c) # 使用生产单位转换。
target_include_directories(robot_manual_motion_test PRIVATE . ${MC02_TEST_APPLICATION_CMD_INCLUDES} ../../framework/modules/input)
target_compile_options(robot_manual_motion_test PRIVATE -Wall -Wextra -Werror)
if(UNIX)
  target_link_libraries(robot_manual_motion_test PRIVATE m)
endif()
add_test(NAME production_robot_manual_motion_units COMMAND robot_manual_motion_test)
target_include_directories(std_cmd_test PRIVATE ../../framework/modules/input)
target_compile_features(std_cmd_test PRIVATE c_std_11)
target_compile_options(std_cmd_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(std_cmd_test PRIVATE m)
add_test(NAME production_standard_cmd_manual_and_events COMMAND std_cmd_test)
set_tests_properties(production_standard_cmd_manual_and_events PROPERTIES TIMEOUT 10)
# 三模式许可直接使用生产策略函数，测试不接入任务、总线或执行器。
add_executable(robot_control_policy_test robot_control_policy_test.c ../../framework/runtime/safety/robot_control_policy.c)
target_include_directories(robot_control_policy_test PRIVATE ../../framework/runtime/safety)
target_compile_features(robot_control_policy_test PRIVATE c_std_11)
target_compile_options(robot_control_policy_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_robot_control_policy COMMAND robot_control_policy_test)
add_executable(can_recovery_test can_recovery_test.c ../../framework/runtime/safety/can_recovery.c) # 使用生产恢复计算。
target_include_directories(can_recovery_test PRIVATE ../../framework/runtime/safety) # 只依赖框架公开头。
target_compile_features(can_recovery_test PRIVATE c_std_11) # 按项目 C 接口编译。
target_compile_options(can_recovery_test PRIVATE -Wall -Wextra -Werror) # 测试也拒绝编译警告。
add_test(NAME production_can_recovery_policy COMMAND can_recovery_test) # 覆盖反馈、故障及序号回绕。
set_tests_properties(production_robot_control_policy PROPERTIES TIMEOUT 10)
# 使用 FreeRTOS 状态替身运行生产调度批次，检查重复开始和退出。
add_executable(platform_task_batch_test platform_task_batch_test.c ../../framework/platform/rtos/freertos/platform_task_batch_freertos.c)
target_include_directories(platform_task_batch_test BEFORE PRIVATE task_batch_fakes . ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(platform_task_batch_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_task_batch COMMAND platform_task_batch_test)
add_executable(platform_periodic_test platform_periodic_test.c
  ../../framework/runtime/tasks/platform_periodic.c # 生产固定周期算法。
  ../../framework/platform/rtos/freertos/platform_periodic_freertos.c) # 生产等待适配，测试替换底层 RTOS 调用。
target_include_directories(platform_periodic_test BEFORE PRIVATE task_batch_fakes . ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(platform_periodic_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_periodic_wait COMMAND platform_periodic_test)
set_tests_properties(production_platform_periodic_wait PROPERTIES TIMEOUT 10)
add_executable(platform_periodic_tim5_test platform_periodic_tim5_test.c
  ../../framework/runtime/tasks/platform_periodic.c # 使用生产拍点计算。
  ../../framework/platform/mc02/bsp/adapters/platform_periodic_tim5_stm32.c) # 使用生产硬件唤醒逻辑，替换寄存器与 RTOS。
target_include_directories(platform_periodic_tim5_test BEFORE PRIVATE periodic_tim5_fakes . ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(platform_periodic_tim5_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_periodic_tim5 COMMAND platform_periodic_tim5_test)
set_tests_properties(production_platform_periodic_tim5 PROPERTIES TIMEOUT 10)
set_tests_properties(production_platform_task_batch PROPERTIES TIMEOUT 10)

# 直接编译日志 STM32 端口，用替身核对启动批次中的静态任务创建。
add_executable(log_port_startup_test log_port_startup_test.c ../../framework/platform/mc02/bsp/log/bsp_log_port_stm32.c)
target_include_directories(log_port_startup_test BEFORE PRIVATE log_port_fakes)
target_include_directories(log_port_startup_test PRIVATE . ${MC02_TEST_BSP_LOG_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES})
target_compile_options(log_port_startup_test PRIVATE -Wall -Wextra -Werror -ffunction-sections -fdata-sections)
target_link_options(log_port_startup_test PRIVATE -Wl,--gc-sections)
foreach(context before batch critical-open critical-masked critical-runtime)
  add_test(NAME production_log_port_startup_${context} COMMAND log_port_startup_test ${context})
  set_tests_properties(production_log_port_startup_${context} PROPERTIES TIMEOUT 10)
endforeach()
# 直接执行生产启动协调器，通过独立进程注入设备、任务和放行失败。
add_executable(robot_power_test robot_power_test.c ../../framework/runtime/supervision/robot_power.c ../../framework/runtime/can/robot_can_capacity.c
  ../../framework/runtime/composition/module_plan.c ../../framework/platform/mc02/bsp/adapters/platform_power_stm32.c)
target_include_directories(robot_power_test BEFORE PRIVATE power_stage_fakes .)
target_include_directories(robot_power_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ../../framework/platform/mc02/bsp/safety ../../framework/runtime/safety)
target_compile_definitions(robot_power_test PRIVATE MC02_PROFILE_ROBOT=1)
target_compile_options(robot_power_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario IN ITEMS all-off success before-aux-failure before-core-failure readback-failure after-aux-failure after-core-failure prior-aux-failure shutdown-before-module estop fault invalid-plan preflight-rejected preflight-shared preflight-invalid before-dependent-failure)
  add_test(NAME production_robot_power_${scenario} COMMAND robot_power_test ${scenario})
endforeach()
add_executable(platform_power_bench_test platform_power_bench_test.c ../../framework/platform/mc02/bsp/adapters/platform_power_stm32.c)
add_executable(uart_irq_test uart_irq_test.c ../../framework/platform/mc02/bsp/bindings/platform_uart_irq_stm32.c)
target_include_directories(uart_irq_test BEFORE PRIVATE uart_irq_fakes . ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_options(uart_irq_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_uart_irq_lifecycle COMMAND uart_irq_test)
add_executable(uart_msp_test uart_msp_test.c ../../framework/platform/mc02/cubemx/Core/Src/usart.c)
target_include_directories(uart_msp_test BEFORE PRIVATE uart_msp_fakes . ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_options(uart_msp_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_uart_msp_failure_cleanup COMMAND uart_msp_test)
add_executable(adc_msp_test adc_msp_test.c ../../framework/platform/mc02/cubemx/Core/Src/adc.c)
target_include_directories(adc_msp_test BEFORE PRIVATE adc_msp_fakes .)
target_compile_options(adc_msp_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_adc_msp_failure_cleanup COMMAND adc_msp_test)
add_executable(adc_calibration_test adc_calibration_test.c ../../framework/platform/mc02/bsp/adc/bsp_adc_calibration.c)
target_include_directories(adc_calibration_test BEFORE PRIVATE adc_calibration_fakes . ../../framework/platform/mc02/bsp/adc)
target_compile_options(adc_calibration_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_adc_calibration_deadline COMMAND adc_calibration_test)
set_tests_properties(production_adc_calibration_deadline PROPERTIES TIMEOUT 10)
add_executable(i2c_msp_test i2c_msp_test.c ../../framework/platform/mc02/bsp/i2c/i2c2_stm32.c)
target_include_directories(i2c_msp_test BEFORE PRIVATE i2c_msp_fakes .)
target_compile_options(i2c_msp_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_i2c_msp_interrupt_lifecycle COMMAND i2c_msp_test)
set_tests_properties(production_i2c_msp_interrupt_lifecycle PROPERTIES TIMEOUT 10)
add_executable(dma_init_test dma_init_test.c ../../framework/platform/mc02/cubemx/Core/Src/dma.c)
target_include_directories(dma_init_test BEFORE PRIVATE dma_init_fakes .)
target_compile_options(dma_init_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_dma_init_without_unregistered_irqs COMMAND dma_init_test)
target_include_directories(platform_power_bench_test BEFORE PRIVATE power_stage_fakes . ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_definitions(platform_power_bench_test PRIVATE MC02_PROFILE_BENCH_SAFE=1)
target_compile_options(platform_power_bench_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_power_bench_disabled COMMAND platform_power_bench_test)
add_executable(robot_param_guard_test robot_param_guard_test.c ../../framework/runtime/supervision/robot_param_guard.c)
target_include_directories(robot_param_guard_test BEFORE PRIVATE param_guard_fakes ins_heater_degraded_fakes .)
target_include_directories(robot_param_guard_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_definitions(robot_param_guard_test PRIVATE MC02_CONFIG_GENERATED=1)
target_compile_options(robot_param_guard_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario IN ITEMS success degraded heater-refused monitor-refused deadline write-failed reentrant)
  add_test(NAME production_robot_param_guard_${scenario} COMMAND robot_param_guard_test ${scenario})
endforeach()
add_executable(robot_startup_test robot_startup_test.c ../../framework/runtime/startup/robot_startup.c)
add_test(NAME production_robot_startup_rollback_failure COMMAND robot_startup_test rollback-failure) # 验证资源回退失败时立即关断。
add_test(NAME production_robot_startup_can_diagnostic COMMAND robot_startup_test can-diagnostic) # 诊断失败产生辅助事件。
target_include_directories(robot_startup_test BEFORE PRIVATE ins_startup_fakes task_creation_fakes)
target_include_directories(robot_startup_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ../../framework/runtime/monitoring
  ${MC02_TEST_BSP_OS_INCLUDES} ../../framework/platform/mc02/bsp/watchdog)
target_compile_definitions(robot_startup_test PRIVATE MC02_CONFIG_GENERATED=1 MC02_FEATURE_IMU=1)
target_compile_options(robot_startup_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario IN ITEMS success disabled aux core application no-scheduler can-core batch-begin tasks batch-end watchdog release)
  add_test(NAME production_robot_startup_${scenario} COMMAND robot_startup_test ${scenario})
  set_tests_properties(production_robot_startup_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
# 使用生产 INS 启动步骤和温控故障分类，分别注入核心／辅助故障。
add_executable(ins_startup_test ins_startup_test.c ../../framework/runtime/startup/ins_startup.c
  ../../framework/runtime/tasks/robot_task_create.c)
target_include_directories(ins_startup_test BEFORE PRIVATE ins_startup_fakes task_creation_fakes)
target_include_directories(ins_startup_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ../../framework/runtime/monitoring
  ../../framework/runtime/monitoring ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES})
target_compile_definitions(ins_startup_test PRIVATE MC02_CONFIG_GENERATED=1 MC02_PROFILE_BENCH_SAFE=1)
target_compile_options(ins_startup_test PRIVATE -Wall -Wextra -Werror -ffunction-sections -fdata-sections)
target_link_options(ins_startup_test PRIVATE -Wl,--gc-sections)
foreach(scenario success imu-core imu-aux heater-core heater-aux heater-disabled)
  add_test(NAME production_ins_startup_${scenario} COMMAND ins_startup_test ${scenario})
  set_tests_properties(production_ins_startup_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
add_executable(robot_monitor_plan_test robot_monitor_plan_test.c ../../framework/runtime/tasks/robot_monitor_plan.c
  ../../framework/runtime/composition/module_plan.c
  ../../framework/runtime/tasks/platform_periodic.c) # 复用固件启动时的精度和容量判断。
target_include_directories(robot_monitor_plan_test BEFORE PRIVATE task_creation_fakes)
target_include_directories(robot_monitor_plan_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ../../framework/runtime/monitoring ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_definitions(robot_monitor_plan_test PRIVATE MC02_CONFIG_GENERATED=1 # 使用车型依赖图。
  MC02_PROFILE_BENCH_SAFE=1 # 使用禁热诊断配置。
  MC02_BENCH_TIM5_DIAGNOSTICS=1) # 同时检查普通 RTOS 和显式 TIM5 周期的启动选择。
target_compile_options(robot_monitor_plan_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario core transitive aux disabled missing cycle timing)
  add_test(NAME production_robot_monitor_plan_${scenario} COMMAND robot_monitor_plan_test ${scenario})
  set_tests_properties(production_robot_monitor_plan_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
# 用实际常驻入口检查放行、监控拒绝和计时故障；分别编译裸板与受限人工命令。
foreach(target IN ITEMS robot_task_cycle_test commissioning_command_cycle_test commissioning_gimbal_cycle_test commissioning_vehicle_cycle_test)
  add_executable(${target} robot_task_cycle_test.c ../../framework/runtime/tasks/robot_task.c
    ../../framework/runtime/tasks/robot_monitor_plan.c)
  target_include_directories(${target} PRIVATE task_creation_fakes . ${MC02_TEST_APPLICATION_INCLUDES}
    ../../framework/runtime/monitoring ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MOTOR_INCLUDES} ../../framework/runtime/monitoring
    ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES} ${MC02_TEST_BSP_DWT_INCLUDES} ${MC02_TEST_BSP_CRASH_INCLUDES})
  target_compile_definitions(${target} PRIVATE
    MC02_CONFIG_GENERATED=1 # 复用主机车型配置替身。
    MC02_FEATURE_UI=0 # 不编译本组无需执行的裁判界面。
    DISABLE_LOG_SYSTEM=1) # 主机只检查任务工作、进度和关断顺序。
  target_compile_options(${target} PRIVATE -Wall -Wextra -Werror -ffunction-sections -fdata-sections)
  target_link_options(${target} PRIVATE -Wl,--gc-sections)
endforeach()
target_compile_definitions(robot_task_cycle_test PRIVATE MC02_PROFILE_BENCH_SAFE=1) # 裸板诊断沿用普通固定周期。
target_compile_definitions(commissioning_command_cycle_test PRIVATE
  MC02_PROFILE_COMMISSIONING=1 # 受限调试共用常驻周期配置。
  MC02_PROFILE_COMMISSIONING_CHASSIS=1) # 人工命令的跳拍和超期立即撤销许可。
target_include_directories(commissioning_command_cycle_test PRIVATE ../../framework/runtime/safety) # 替身实现公开失能接口。
foreach(task IN ITEMS ins comm daemon robot)
  add_test(NAME production_robot_task_cycle_${task} COMMAND robot_task_cycle_test ${task})
  set_tests_properties(production_robot_task_cycle_${task} PROPERTIES TIMEOUT 10)
endforeach()
add_test(NAME production_robot_task_cycle_finish_error COMMAND robot_task_cycle_test daemon finish-error)
set_tests_properties(production_robot_task_cycle_finish_error PROPERTIES TIMEOUT 10)
add_test(NAME production_commissioning_command_wait_error COMMAND commissioning_command_cycle_test robot)
foreach(failure IN ITEMS finish-error skip-release deadline-error)
  add_test(NAME production_commissioning_command_${failure} COMMAND commissioning_command_cycle_test robot ${failure})
endforeach()
set_tests_properties(production_commissioning_command_wait_error production_commissioning_command_finish-error
  production_commissioning_command_skip-release production_commissioning_command_deadline-error PROPERTIES TIMEOUT 10)
add_test(NAME production_commissioning_command_pre_work_deadline COMMAND commissioning_command_cycle_test robot pre-work-deadline)
set_tests_properties(production_commissioning_command_pre_work_deadline PROPERTIES TIMEOUT 10)
# 在主机替身上编译正式底盘分支，分别检查监控、创建和实际任务入口。
add_executable(robot_chassis_monitor_test robot_monitor_plan_test.c ../../framework/runtime/tasks/robot_monitor_plan.c
  ../../framework/runtime/composition/module_plan.c ../../framework/runtime/tasks/platform_periodic.c)
add_executable(robot_chassis_create_test robot_task_create_test.c ../../framework/runtime/tasks/robot_task_create.c)
add_executable(robot_chassis_cycle_test robot_task_cycle_test.c ../../framework/runtime/tasks/robot_task.c)
foreach(target IN ITEMS robot_chassis_monitor_test robot_chassis_create_test robot_chassis_cycle_test)
  target_include_directories(${target} PRIVATE task_creation_fakes . ${MC02_TEST_APPLICATION_INCLUDES} ../../framework/runtime/monitoring
    ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MOTOR_INCLUDES} ../../framework/runtime/monitoring ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES} ${MC02_TEST_BSP_DWT_INCLUDES}
    ${MC02_TEST_BSP_CRASH_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES})
  target_compile_definitions(${target} PRIVATE
    MC02_CONFIG_GENERATED=1 # 用主机替身提供编译模块定义。
    MC02_PROFILE_ROBOT=1 # 运行正式底盘任务选择路径。
    MC02_FEATURE_CHASSIS=1 # 使用正式独立底盘入口。
    MC02_FEATURE_GIMBAL=1 # 使用正式独立云台入口。
    MC02_FEATURE_SHOOTER=1 # 使用正式独立发射模块入口。
    DISABLE_LOG_SYSTEM=1) # 主机检查诊断结果及调用顺序。
  target_compile_options(${target} PRIVATE -Wall -Wextra -Werror)
endforeach()
target_compile_definitions(robot_chassis_cycle_test PRIVATE
  MC02_FEATURE_UI=0 # 不编译与此测试无关的裁判界面。
  MC02_PLATFORM_TIM5_PERIODIC=1 # 用替身检查高分辨率任务入口和资源生命周期。
  MC02_FEATURE_MOTOR_CONTROL=1 # 接入正式的电机分拍任务入口。
  MC02_SELECTED_DRIVER_DJI=1) # 只选支持独立计算和发送拍点的驱动。
target_include_directories(robot_chassis_cycle_test PRIVATE
  ../../framework/runtime/safety # 生产任务读取公开的整车失能接口。
  ${MC02_TEST_MODULES_ALGORITHM_INCLUDES}) # DJI 诊断声明的 PID 与滤波类型。
target_compile_options(robot_chassis_cycle_test PRIVATE -ffunction-sections -fdata-sections)
target_link_options(robot_chassis_cycle_test PRIVATE -Wl,--gc-sections)
add_test(NAME production_chassis_task_monitor COMMAND robot_chassis_monitor_test chassis)
add_test(NAME production_control_tasks_shared_channels COMMAND robot_chassis_monitor_test shared-control) # 检查三个任务共享定时器容量。
add_test(NAME production_robot_regular_task_period_admission COMMAND robot_chassis_monitor_test timing) # 正式配置拒绝 RTOS 无法表达的常驻周期。
foreach(task IN ITEMS ins daemon robot)
  add_test(NAME production_robot_formal_cycle_${task} COMMAND robot_chassis_cycle_test ${task}) # 生产常驻任务领取原相位的 RTOS 拍点。
  set_tests_properties(production_robot_formal_cycle_${task} PROPERTIES TIMEOUT 10)
endforeach()
add_test(NAME production_gimbal_task_skip COMMAND robot_chassis_cycle_test gimbal skip-release) # 漏拍不执行机构业务。
add_test(NAME production_gimbal_task_tim5_budget COMMAND robot_chassis_cycle_test gimbal-tim5 budget-error) # 超预算先停止并释放通道。
add_test(NAME production_shooter_task_finish_deadline COMMAND robot_chassis_cycle_test shooter deadline-error) # 越过截止点不提交完成进度。
foreach(scenario IN ITEMS normal gimbal-fail shooter-fail)
  add_test(NAME production_control_tasks_create_${scenario} COMMAND robot_chassis_create_test controls-${scenario})
  set_tests_properties(production_control_tasks_create_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
set_tests_properties(production_control_tasks_shared_channels production_robot_regular_task_period_admission production_gimbal_task_skip
  production_gimbal_task_tim5_budget production_shooter_task_finish_deadline PROPERTIES TIMEOUT 10)
add_test(NAME production_chassis_task_cycle COMMAND robot_chassis_cycle_test chassis)
add_test(NAME production_chassis_task_clock_failure COMMAND robot_chassis_cycle_test chassis finish-error)
add_test(NAME production_chassis_task_tim5_cycle COMMAND robot_chassis_cycle_test tim5)
add_test(NAME production_chassis_task_tim5_budget COMMAND robot_chassis_cycle_test tim5 budget-error)
add_test(NAME production_motor_task_timing_failure COMMAND robot_chassis_cycle_test motor)
add_test(NAME production_motor_task_skip_release COMMAND robot_chassis_cycle_test motor skip-release) # 漏拍先撤销输出，当前拍不计算或发送。
add_test(NAME production_motor_task_finish_budget COMMAND robot_chassis_cycle_test motor budget-error) # 完成时超过预算立即报告，保持旧监控进度。
add_test(NAME production_motor_task_pre_send_budget COMMAND robot_chassis_cycle_test motor pre-send-budget) # 发送前耗尽预算则停止，未提交的帧保持在软件队列。
add_test(NAME production_motor_task_pre_send_deadline COMMAND robot_chassis_cycle_test motor pre-send-deadline) # 迟醒耗尽绝对期限也禁止发送。
add_test(NAME production_motor_task_mid_send_budget COMMAND robot_chassis_cycle_test motor mid-send-budget) # 多次提交共用同一预算，队列保护退出后再关断。
add_test(NAME production_chassis_task_pre_work_deadline COMMAND robot_chassis_cycle_test chassis pre-work-deadline) # 抢占耗尽只剩下的拍点时间。
add_test(NAME production_chassis_task_tim5_pre_work_clock COMMAND robot_chassis_cycle_test tim5 pre-work-clock) # 领取拍点后失去计时，不运行底盘。
add_test(NAME production_motor_task_pre_work_budget COMMAND robot_chassis_cycle_test motor pre-work-budget) # 不启动接收、计算及发送。
foreach(scenario IN ITEMS normal create missing not-started disabled)
  add_test(NAME production_chassis_task_create_${scenario} COMMAND robot_chassis_create_test chassis-${scenario})
  set_tests_properties(production_chassis_task_create_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
set_tests_properties(production_chassis_task_monitor production_chassis_task_cycle production_chassis_task_clock_failure
  production_chassis_task_tim5_cycle production_chassis_task_tim5_budget production_motor_task_timing_failure
  production_motor_task_skip_release production_motor_task_finish_budget production_motor_task_pre_send_budget production_motor_task_pre_send_deadline
  production_motor_task_mid_send_budget
  production_chassis_task_pre_work_deadline production_chassis_task_tim5_pre_work_clock production_motor_task_pre_work_budget
  PROPERTIES TIMEOUT 10)
# 直接运行生成代码中的 FDCAN MSP，模拟重复初始化和跨总线退出。
add_executable(fdcan_msp_test fdcan_msp_test.c ../../framework/platform/mc02/cubemx/Core/Src/fdcan.c)
target_include_directories(fdcan_msp_test BEFORE PRIVATE fdcan_msp_fakes .)
target_compile_options(fdcan_msp_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_fdcan_msp_shared_clock COMMAND fdcan_msp_test)
set_tests_properties(production_fdcan_msp_shared_clock PROPERTIES TIMEOUT 10)
# 使用可控周期计数检查启动前固定期限和计数停止时的退出。
add_executable(platform_clock_guard_test platform_clock_guard_test.c ../../framework/runtime/startup/platform_clock_guard.c)
target_include_directories(platform_clock_guard_test PRIVATE . ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(platform_clock_guard_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_clock_guard COMMAND platform_clock_guard_test)
set_tests_properties(production_platform_clock_guard PROPERTIES TIMEOUT 10)
# 用 HAL 和复位替身直接运行生产 H723 时钟适配器；测试缩短计数上限。
add_executable(clock_startup_test clock_startup_test.c ../../framework/platform/mc02/bsp/startup/platform_clock_startup_stm32.c
  ../../framework/runtime/startup/platform_clock_guard.c ../../framework/runtime/startup/platform_startup_wait.c)
target_include_directories(clock_startup_test BEFORE PRIVATE clock_startup_fakes .
  ${MC02_TEST_BSP_BOARD_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_RESET_RECOVERY_INCLUDES} ../../framework/platform/mc02/bsp/safety ${MC02_TEST_APPLICATION_INCLUDES})
target_compile_definitions(clock_startup_test PRIVATE CLOCK_STARTUP_TOTAL_CYCLES=50u
  CLOCK_STARTUP_TOTAL_POLLS=4u CLOCK_STARTUP_VOS_CYCLES=6u CLOCK_STARTUP_VOS_POLLS=4u
  CLOCK_STARTUP_TICK_CYCLES=6u CLOCK_STARTUP_TICK_POLLS=4u
  PERIPHERAL_STARTUP_TOTAL_CYCLES=40u PERIPHERAL_STARTUP_TOTAL_POLLS=6u)
target_compile_options(clock_startup_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario IN ITEMS success vos-timeout tick-stopped cycle-timeout raw-stopped finish-total-timeout reset expired-reset locked
    supply-failure vos-failure switch-failure hal-failure hal-before-begin invalid-failure
    peripheral-success peripheral-stopped peripheral-cycle peripheral-isr peripheral-sequence peripheral-poll-check periph-failure watchdog-failure)
  add_test(NAME production_clock_startup_${scenario} COMMAND clock_startup_test ${scenario})
  set_tests_properties(production_clock_startup_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
add_executable(platform_startup_wait_test platform_startup_wait_test.c
  ../../framework/runtime/startup/platform_startup_wait.c)
target_include_directories(platform_startup_wait_test PRIVATE . ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(platform_startup_wait_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_startup_wait COMMAND platform_startup_wait_test)
set_tests_properties(production_platform_startup_wait PROPERTIES TIMEOUT 10)
# 使用生产共享 EXTI 入口与 HAL 待处理位模型验证逐引脚派发。
add_executable(exti_group_test exti_group_test.c ../../framework/platform/mc02/bsp/adapters/platform_exti_stm32.c)
target_include_directories(exti_group_test BEFORE PRIVATE exti_fakes .)
target_compile_options(exti_group_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_exti_group_dispatch COMMAND exti_group_test)
set_tests_properties(production_exti_group_dispatch PROPERTIES TIMEOUT 10)
# 编译不同启用组合，验证真实板级入口不会调用关闭功能的初始化函数。
foreach(feature_case IN ITEMS none all adc_only imu alarm_heater)
  set(feature_alarm 0)
  set(feature_imu 0)
  set(feature_heater 0)
  set(feature_adc 0)
  if(feature_case STREQUAL "all" OR feature_case STREQUAL "alarm_heater")
    set(feature_alarm 1)
    set(feature_heater 1)
  endif()
  if(feature_case STREQUAL "all" OR feature_case STREQUAL "imu")
    set(feature_imu 1)
  endif()
  if(feature_case STREQUAL "all" OR feature_case STREQUAL "adc_only" OR feature_case STREQUAL "alarm_heater")
    set(feature_adc 1) # VIN 和温控需要 ADC；其他测试组合可以不选择。
  endif()
  add_executable(feature_startup_${feature_case}_test feature_startup_test.c
    ../../framework/platform/mc02/bsp/startup/platform_feature_startup.c)
  target_include_directories(feature_startup_${feature_case}_test BEFORE PRIVATE
    feature_startup_fakes . ${MC02_TEST_BSP_BOARD_INCLUDES})
  target_compile_definitions(feature_startup_${feature_case}_test PRIVATE
    MC02_FEATURE_ALARM=${feature_alarm}
    MC02_FEATURE_IMU=${feature_imu}
    MC02_FEATURE_HEATER=${feature_heater} MC02_FEATURE_ADC=${feature_adc})
  target_compile_options(feature_startup_${feature_case}_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME production_feature_startup_${feature_case}
    COMMAND feature_startup_${feature_case}_test)
endforeach()
# 两种固件宏都联编生产 GPIO 初始化，检查电源先关闭再配置输出。
foreach(power_profile IN ITEMS bench robot)
  add_executable(power_gpio_${power_profile}_test power_gpio_test.c ../../framework/platform/mc02/cubemx/Core/Src/gpio.c)
  target_include_directories(power_gpio_${power_profile}_test BEFORE PRIVATE power_gpio_fakes .)
  if(power_profile STREQUAL "bench")
    target_compile_definitions(power_gpio_${power_profile}_test PRIVATE MC02_PROFILE_BENCH_SAFE=1)
  else()
    target_compile_definitions(power_gpio_${power_profile}_test PRIVATE MC02_PROFILE_ROBOT=1)
  endif()
  target_compile_options(power_gpio_${power_profile}_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME production_power_gpio_${power_profile} COMMAND power_gpio_${power_profile}_test)
  set_tests_properties(production_power_gpio_${power_profile} PROPERTIES TIMEOUT 10)
endforeach()
# 使用真实板级资源绑定验证同步 SPI 注册及失败传递。
add_executable(platform_spi_registration_test platform_spi_registration_test.c
  ../../framework/platform/mc02/bsp/adapters/platform_spi_register_stm32.c ../../framework/platform/mc02/bsp/bindings/board_spi_stm32.c
  ../../framework/platform/mc02/bsp/bindings/board_gpio_stm32.c)
target_include_directories(platform_spi_registration_test BEFORE PRIVATE spi_registration_fakes ins_filter_fakes
  . ${MC02_TEST_BSP_BOARD_INCLUDES} ${MC02_TEST_BSP_DWT_INCLUDES} ../../framework/modules/sensors/bmi088)
target_compile_options(platform_spi_registration_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_spi_registration COMMAND platform_spi_registration_test)
set_tests_properties(production_platform_spi_registration PROPERTIES TIMEOUT 10)
add_executable(runtime_stats_test runtime_stats_test.c ../../framework/runtime/monitoring/runtime_stats.c)
target_include_directories(runtime_stats_test PRIVATE . ../../framework/runtime/monitoring
  ${MC02_TEST_APPLICATION_INCLUDES} ../../framework/runtime/monitoring ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES} ../../framework/platform/mc02/bsp/observation ${MC02_TEST_BSP_DWT_INCLUDES})
target_compile_options(runtime_stats_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_runtime_stats_publication COMMAND runtime_stats_test)
set_tests_properties(production_runtime_stats_publication PROPERTIES TIMEOUT 10)

# 使用可控的任务后端验证真实启动计划，失败不启动真实线程。
add_executable(robot_task_create_test robot_task_create_test.c ../../framework/runtime/tasks/robot_task_create.c)
target_include_directories(robot_task_create_test PRIVATE task_creation_fakes . ${MC02_TEST_APPLICATION_INCLUDES}
  ../../framework/runtime/monitoring ../../framework/runtime/monitoring ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES})
target_compile_definitions(robot_task_create_test PRIVATE MC02_CONFIG_GENERATED=1 MC02_PROFILE_BENCH_SAFE=1)
target_compile_options(robot_task_create_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario IN ITEMS normal core-ins aux-ins aux-ins-monitor-fail disabled-ins disabled-ins-monitor-fail core-motor core-daemon core-robot aux-ui core-ui disabled-ui
    aux-stats uart event no-event log core-log heater-core heater-aux)
  add_test(NAME production_task_creation_${scenario} COMMAND robot_task_create_test ${scenario})
  set_tests_properties(production_task_creation_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
# 使用机器人配置单独检查 HT 独立任务的创建结果如何进入整车故障。
add_executable(robot_ht_task_create_test robot_task_create_test.c ../../framework/runtime/tasks/robot_task_create.c)
target_include_directories(robot_ht_task_create_test PRIVATE task_creation_fakes . ${MC02_TEST_APPLICATION_INCLUDES}
  ../../framework/runtime/monitoring ../../framework/runtime/monitoring ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES})
target_compile_definitions(robot_ht_task_create_test PRIVATE MC02_CONFIG_GENERATED=1
  MC02_SELECTED_DRIVER_HT=1 TEST_HT_TASK=1)
target_compile_options(robot_ht_task_create_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario IN ITEMS normal ht-failure core-ins)
  add_test(NAME production_ht_task_creation_${scenario} COMMAND robot_ht_task_create_test ${scenario})
  set_tests_properties(production_ht_task_creation_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
# 每个消息中心测试都编译自己的平台适配器，使其使用该测试配置的锁和时钟替身。
set(MC02_HOST_MESSAGE_CENTER_SOURCES
  ../../framework/runtime/messaging/message_center.c # 实际话题实现。
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c) # 该目标所选的任务临界区和计时替身。
# Daemon 同样使用当前目标选择的同步后端；与消息中心同时使用时 CMake 共用同一源码。
set(MC02_HOST_DAEMON_SOURCES
  ../../framework/runtime/monitoring/daemon.c # 来源状态与期限计算。
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c) # 各测试选择自己的锁与时钟替身。
# 遥控输入测试编译生产适配器，仍由目标原有替身控制屏蔽状态和时钟。
set(MC02_HOST_REMOTE_SOURCES
  ../../framework/modules/remote/remote_control.c # 遥控输入及租约处理。
  ../../framework/platform/mc02/bsp/os/platform_irq_stm32.c # 保存并恢复测试目标的中断状态。
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c # 使用测试目标的时钟与任务锁。
  ../../framework/platform/mc02/bsp/bindings/board_uart_stm32.c # 生产 UART 绑定使用该目标的测试句柄。
  ../../framework/platform/mc02/bsp/bindings/platform_uart_stm32.c # 逻辑 UART 接收适配复用测试设备。
  remote_uart_handles.c) # 提供遥控测试未单独声明的其余 UART 句柄。
set(MC02_HOST_DJI_CONTROL_CONFIG ../../framework/modules/motor/dji/dji_motor_control_config.c) # 预检和电机测试共用驱动的来源检查。
# 电机测试按目标原有的 CAN 替身编译同一份板级绑定。
set(MC02_HOST_DJI_SOURCES
  ../../framework/modules/motor/dji/dji_motor.c # 生产电机驱动。
  ${MC02_HOST_DJI_CONTROL_CONFIG}
  ../../framework/platform/mc02/bsp/os/platform_irq_stm32.c # 电机反馈最终复核保存与恢复中断状态。
  ../../framework/platform/mc02/bsp/bindings/board_can_stm32.c # 逻辑 CAN 到测试总线的绑定。
  ../../framework/platform/mc02/bsp/can/platform_can_rx_stm32.c # 真实逻辑 CAN 接收适配。
  ../../framework/platform/mc02/bsp/adapters/platform_probe_stm32.c # 周期计数到秒的换算适配。
  ../../framework/platform/mc02/bsp/adapters/platform_time_us_stm32.c) # 沿用测试的微秒时间来源。
set(MC02_HOST_LK_SOURCES ../../framework/modules/motor/lk/LK9025.c ../../framework/platform/mc02/bsp/bindings/board_can_stm32.c) # LK 及逻辑 CAN 绑定。
set(MC02_HOST_HT_SOURCES ../../framework/modules/motor/ht/HT04.c) # HT 使用逻辑 CAN 端点替身。
set(MC02_HOST_DM_SOURCES ../../framework/platform/mc02/bsp/motor/dm/dmmotor.c ../../framework/platform/mc02/bsp/bindings/board_can_stm32.c) # DM 及逻辑 CAN 绑定。
# 裁判裸板诊断使用框架时钟和任务锁替身，验证完成通知的竞争窗口。
add_executable(referee_bench_platform_test referee_bench_platform_test.c
  ../../application/diagnostics/bench/referee_bench.c) # 使用生产诊断状态机和主机时间替身。
target_include_directories(referee_bench_platform_test PRIVATE ${MC02_TEST_MODULES_REFEREE_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES})
target_compile_definitions(referee_bench_platform_test PRIVATE MC02_BENCH_REFEREE_DIAGNOSTICS=1 MC02_PROFILE_BENCH_SAFE=1)
target_compile_options(referee_bench_platform_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_referee_bench_platform COMMAND referee_bench_platform_test)

# 使用生产平台信号适配和 CMSIS 替身检查参数及返回值。
add_executable(platform_signal_test platform_signal_test.c ../../framework/platform/rtos/freertos/platform_signal_freertos.c)
target_include_directories(platform_signal_test BEFORE PRIVATE signal_fakes ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(platform_signal_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_signal_adapter COMMAND platform_signal_test)

# 原来与源文件同目录的接口现已独立；只给对应的实现补充搜索路径。
set_property(SOURCE
  ../../framework/platform/mc02/bsp/os/platform_irq_stm32.c
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c
  ../../framework/platform/rtos/freertos/platform_os_freertos.c
  ../../framework/platform/rtos/freertos/platform_scheduler_freertos.c
  ../../framework/runtime/tasks/platform_periodic.c
  APPEND PROPERTY INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api")
set_property(SOURCE
  ../../framework/platform/mc02/bsp/motor/dm/dmmotor.c
  ../../framework/platform/mc02/bsp/can/platform_can_rx_stm32.c
  ../../framework/platform/mc02/bsp/can/platform_can_periodic_stm32.c
  APPEND PROPERTY INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/mc02/bsp/bindings")
# 消息中心单独取得平台公共头，其他主机测试不继承额外路径。
set_property(SOURCE ../../framework/runtime/messaging/message_center.c APPEND PROPERTY
  INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api")
# Daemon 只需框架同步头，不依赖厂商或 RTOS 的头路径。
set_property(SOURCE ../../framework/runtime/monitoring/daemon.c APPEND PROPERTY
  INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api")
# 裁判 UI 使用框架中断和时间接口，不再从串口头间接获取芯片声明。
set_property(SOURCE ../../framework/modules/communication/referee/referee_task.c ../../framework/modules/communication/referee/referee_UI.c ../../framework/modules/communication/referee/rm_referee.c APPEND PROPERTY
  INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api")
# 安全管理只调用框架同步接口，由每个测试目标提供对应的时钟和中断模型。
set_property(SOURCE ../../framework/runtime/safety/robot_safety.c APPEND PROPERTY
  INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api")
# 板间接收及对时服务只通过框架接口获取时间与任务临界区。
set_property(SOURCE ../../framework/modules/communication/can/can_topic_link.c ../../application/topics/robot_can_bridge.c APPEND PROPERTY
  INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api")
# 上位机通信使用框架任务锁和原有毫秒时钟。
set_property(SOURCE ../../application/vision/master_process.c APPEND PROPERTY
  INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api")
add_library(mc02_robot_safety_portable OBJECT ../../framework/runtime/safety/robot_safety.c)
target_include_directories(mc02_robot_safety_portable PRIVATE ../../framework/runtime/safety ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES}
  ${MC02_TEST_BSP_RESET_RECOVERY_INCLUDES}) # 安全模块通过公开接口保存跨复位标志。
target_compile_options(mc02_robot_safety_portable PRIVATE -Wall -Wextra -Werror)
# 双板底盘路径也不得依赖厂商头或 RTOS 头。
add_library(mc02_robot_safety_chassis_portable OBJECT ../../framework/runtime/safety/robot_safety.c)
target_include_directories(mc02_robot_safety_chassis_portable PRIVATE ../../framework/runtime/safety ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES}
  ${MC02_TEST_BSP_RESET_RECOVERY_INCLUDES}) # 双板底盘采用同一接口。
target_compile_definitions(mc02_robot_safety_chassis_portable PRIVATE CHASSIS_BOARD=1)
target_compile_options(mc02_robot_safety_chassis_portable PRIVATE -Wall -Wextra -Werror)
add_library(mc02_referee_ui_portable OBJECT ../../framework/modules/communication/referee/referee_task.c)
target_include_directories(mc02_referee_ui_portable PRIVATE ${MC02_TEST_MODULES_REFEREE_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(mc02_referee_ui_portable PRIVATE -Wall -Wextra -Werror)
# 裁判图形编码与发送事件不依赖厂商或调度器头。
add_library(mc02_referee_graphics_portable OBJECT ../../framework/modules/communication/referee/referee_UI.c)
target_include_directories(mc02_referee_graphics_portable PRIVATE ${MC02_TEST_MODULES_REFEREE_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(mc02_referee_graphics_portable PRIVATE -Wall -Wextra -Werror)
# 裁判解析器只持有逻辑 UART 和框架同步类型。
add_library(mc02_referee_parser_portable OBJECT ../../framework/modules/communication/referee/rm_referee.c)
target_include_directories(mc02_referee_parser_portable PRIVATE ${MC02_TEST_MODULES_REFEREE_INCLUDES} ../../framework/runtime/monitoring
  ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES})
target_compile_options(mc02_referee_parser_portable PRIVATE -Wall -Wextra -Werror)
# 遥控源码通过框架头访问时间和中断屏蔽；其硬件串口依赖仍单独处理。
set_property(SOURCE ../../framework/modules/remote/remote_control.c APPEND PROPERTY
  INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api")
set_property(SOURCE ../../application/diagnostics/bench/remote_bench.c APPEND PROPERTY
  INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api") # 诊断任务复用框架时钟。
# 电机驱动只在注册适配处引用板级头；现有 CAN 发送接口仍待迁移。
set_property(SOURCE ../../framework/modules/motor/dji/dji_motor.c ../../framework/modules/motor/lk/LK9025.c
  ../../framework/modules/motor/ht/HT04.c ../../framework/platform/mc02/bsp/motor/dm/dmmotor.c APPEND PROPERTY
  INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api")
add_library(mc02_daemon_portable OBJECT ../../framework/runtime/monitoring/daemon.c)
target_include_directories(mc02_daemon_portable PRIVATE ../../framework/runtime/monitoring ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(mc02_daemon_portable PRIVATE -Wall -Wextra -Werror)
# 只提供电机与算法公共头，验证配置不继承 HAL 或 RTOS 头路径。
add_library(mc02_motor_config_portable OBJECT motor_config_public_header.c)
target_include_directories(mc02_motor_config_portable PRIVATE ${MC02_TEST_MODULES_MOTOR_INCLUDES} ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_options(mc02_motor_config_portable PRIVATE -Wall -Wextra -Werror)
# CAN 帧和队列状态不需要芯片句柄或调度器头。
add_library(mc02_can_tx_header_portable OBJECT can_tx_public_header.c)
target_compile_options(mc02_can_tx_header_portable PRIVATE -Wall -Wextra -Werror)
# 板间对时计算只使用逻辑 CAN、时间映射和软件 CRC 的公共头。
add_library(mc02_can_time_sync_portable OBJECT ../../framework/modules/communication/can/can_time_sync.c)
target_include_directories(mc02_can_time_sync_portable PRIVATE ${MC02_TEST_MODULES_CAN_COMM_INCLUDES} ../../framework/modules/communication/time_sync ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_options(mc02_can_time_sync_portable PRIVATE -Wall -Wextra -Werror)
# 话题分片与消息桥接只依赖框架消息和逻辑 CAN 接口。
add_library(mc02_can_topic_portable OBJECT ../../framework/modules/communication/can/can_topic_wire.c ../../framework/modules/communication/can/can_topic_transport.c ../../framework/modules/communication/can/can_topic_bridge.c ../../framework/modules/communication/can/can_topic_link.c ../../framework/modules/communication/time_sync/time_mapping.c)
target_include_directories(mc02_can_topic_portable PRIVATE ${MC02_TEST_MODULES_CAN_COMM_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/modules/communication/time_sync ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(mc02_can_topic_portable PRIVATE -Wall -Wextra -Werror)
# 遥控公开头不需要 HAL 或 RTOS 头。
add_library(mc02_remote_header_portable OBJECT remote_public_header.c)
target_include_directories(mc02_remote_header_portable PRIVATE ${MC02_TEST_MODULES_REMOTE_INCLUDES})
target_compile_options(mc02_remote_header_portable PRIVATE -Wall -Wextra -Werror)
# 遥控解析和在线状态只依赖逻辑 UART、来源监控及框架安全接口。
add_library(mc02_remote_control_portable OBJECT ../../framework/modules/remote/remote_control.c)
target_include_directories(mc02_remote_control_portable PRIVATE ${MC02_TEST_MODULES_REMOTE_INCLUDES} ../../framework/runtime/monitoring
  ../../framework/runtime/safety ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES})
target_compile_options(mc02_remote_control_portable PRIVATE -Wall -Wextra -Werror)
# SP／V2 与 USB／UART 的四种组合均只提供框架头路径。
foreach(protocol IN ITEMS sp v2)
  foreach(transport IN ITEMS usb uart)
    set(target "mc02_vision_${protocol}_${transport}_portable")
    add_library(${target} OBJECT ../../application/vision/master_process.c)
    target_include_directories(${target} PRIVATE ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ../../framework/runtime/monitoring
      ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_MODULES_REFEREE_INCLUDES} ../../framework/modules/communication/time_sync
      ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_USB_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES})
    target_compile_options(${target} PRIVATE -Wall -Wextra -Werror)
    if(protocol STREQUAL "v2")
      target_compile_definitions(${target} PRIVATE MC02_VISION_PROTOCOL_V2=1)
    endif()
    if(transport STREQUAL "uart")
      target_compile_definitions(${target} PRIVATE VISION_USE_UART=1)
    else()
      target_compile_definitions(${target} PRIVATE VISION_USE_VCP=1)
    endif()
  endforeach()
endforeach()
# 仅提供框架头，验证消息中心本身不依赖 HAL／FreeRTOS 头路径。
add_library(mc02_message_center_portable OBJECT ../../framework/runtime/messaging/message_center.c)
target_include_directories(mc02_message_center_portable PRIVATE ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(mc02_message_center_portable PRIVATE -Wall -Wextra -Werror)
# 不继承厂商头路径，确保公共数值头可被独立业务编译。
add_library(mc02_numeric_public_headers OBJECT numeric_public_headers.c)
target_include_directories(mc02_numeric_public_headers PRIVATE ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_options(mc02_numeric_public_headers PRIVATE -Wall -Wextra -Werror)
# 每份平台公开头都单独成为一个翻译单元，不能依靠其他头提前声明类型。
set(MC02_PLATFORM_PUBLIC_HEADERS
  framework/platform/api/can_tx.h
  framework/platform/api/chassis_supercap_legacy.h
  framework/platform/api/usart_rx.h
  framework/platform/api/usart_tx.h
  framework/platform/api/usb/usb_transport_port.h
  framework/platform/api/platform_analog.h # 逻辑 PWM 和 ADC 输入。
  framework/platform/api/platform_buzzer.h # 板载蜂鸣器输出。
  framework/platform/mc02/bsp/startup/platform_clock_startup.h # 主时钟启动与失败处理。
  framework/platform/mc02/bsp/startup/platform_feature_startup.h # 当前板载功能所需外设的启动入口。
  framework/platform/api/platform_numeric_caps.h # 浮点与数学加速能力。
  framework/platform/api/platform_power.h # 板级受控电源逻辑接口。
  framework/platform/api/platform_resources.h # 各类逻辑资源编号。
  framework/platform/api/platform_rgb.h # 板载 RGB 输出。
  framework/platform/api/platform_can.h # 逻辑 CAN 收发。
  framework/platform/api/platform_probe.h # 短时耗时测量。
  framework/platform/api/platform_can_diagnostic.h # CAN 诊断入口。
  framework/runtime/startup/platform_clock_guard.h # 主时钟启动的固定期限。
  framework/platform/api/platform_dispatch.h # 接收和定时派发。
  framework/platform/api/platform_irq.h # 中断屏蔽状态保存和恢复。
  framework/platform/api/platform_maintenance.h # 存储等维护期入口。
  framework/platform/api/platform_os.h # 任务创建和等待。
  framework/platform/api/platform_periodic.h # 固定周期、时限结果和等待。
  framework/platform/api/platform_safety.h # 安全输出平台入口。
  framework/platform/api/platform_signal.h # 任务信号通知。
  framework/runtime/startup/platform_startup_wait.h # 早期启动的有界等待。
  framework/platform/api/platform_sync.h # 临界区和毫秒时钟。
  framework/platform/api/platform_task_stats.h # 任务统计副本。
  framework/platform/mc02/bsp/pwm/legacy/platform_pwm_legacy.h # 旧 PWM 设备适配。
  framework/platform/api/platform_spi_blocking.h # 逻辑 SPI 阻塞事务。
  framework/platform/api/platform_uart.h # 逻辑串口收发。
  framework/modules/algorithm/dsp_matrix.h # 公共矩阵运算。
  framework/modules/algorithm/fast_trig.h) # 公共三角函数。
# 新平台公开头必须显式登记，避免增加接口后未进入独立编译检查。
get_filename_component(MC02_PLATFORM_SOURCE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
file(GLOB_RECURSE MC02_DISCOVERED_PLATFORM_HEADERS CONFIGURE_DEPENDS
  "${MC02_PLATFORM_SOURCE_ROOT}/framework/platform/api/*.h"
  "${MC02_PLATFORM_SOURCE_ROOT}/framework/platform/mc02/bsp/platform_*.h"
  "${MC02_PLATFORM_SOURCE_ROOT}/framework/runtime/platform_*.h")
foreach(header IN LISTS MC02_DISCOVERED_PLATFORM_HEADERS)
  if(header MATCHES "(_stm32|_freertos)\\.h$")
    continue() # 芯片和 RTOS 私有后端不属于业务公开接口。
  endif()
  file(RELATIVE_PATH header_relative "${MC02_PLATFORM_SOURCE_ROOT}" "${header}")
  if(NOT header_relative IN_LIST MC02_PLATFORM_PUBLIC_HEADERS)
    message(FATAL_ERROR "Platform public header is not checked: ${header_relative}")
  endif()
endforeach()
set(MC02_PLATFORM_HEADER_PROBES)
foreach(header IN LISTS MC02_PLATFORM_PUBLIC_HEADERS)
  string(REPLACE "/" "_" probe_name "${header}") # 路径转为唯一的生成文件名。
  set(probe "${CMAKE_CURRENT_BINARY_DIR}/public-header-${probe_name}.c")
  file(WRITE "${probe}" "#include \"${CMAKE_CURRENT_SOURCE_DIR}/../../${header}\"\n")
  list(APPEND MC02_PLATFORM_HEADER_PROBES "${probe}")
endforeach()
add_library(mc02_platform_public_headers OBJECT ${MC02_PLATFORM_HEADER_PROBES})
target_include_directories(mc02_platform_public_headers PRIVATE ../../framework/runtime/usb)
set_target_properties(mc02_platform_public_headers PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED YES C_EXTENSIONS NO)
target_compile_options(mc02_platform_public_headers PRIVATE -Wall -Wextra -Werror)
add_library(mc02_kf STATIC ../../framework/modules/algorithm/kalman_filter.c)
target_include_directories(mc02_kf PUBLIC ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_link_libraries(mc02_kf PUBLIC mc02_dsp_host)
if(UNIX)
  target_link_libraries(mc02_kf PUBLIC m)
endif()

# 生产 CRC 仅依赖标准 C；协议与参数测试共同使用同一份实现。
add_library(mc02_software_crc STATIC ../../framework/common/checksum/crc.c)
target_include_directories(mc02_software_crc PUBLIC ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
add_executable(crc_test crc_test.c)
target_include_directories(crc_test PRIVATE ${MC02_TEST_BSP_CRASH_INCLUDES})
if(UNIX)
  find_package(Threads REQUIRED)
  target_link_libraries(crc_test PRIVATE Threads::Threads)
  target_compile_definitions(crc_test PRIVATE CRC_TEST_THREADS=1)
endif()


if(UNIX AND NOT APPLE)
  # 查询 H723 固定硬件和当前编译目标能力，避免把未启用的外设当作已使用。
  add_executable(platform_numeric_caps_test platform_numeric_caps_test.c
    ../../framework/platform/mc02/bsp/bindings/board_numeric_caps_mc02.c)
  target_include_directories(platform_numeric_caps_test PRIVATE ${MC02_TEST_BSP_BOARD_INCLUDES} .)
  target_compile_options(platform_numeric_caps_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME production_platform_numeric_caps COMMAND platform_numeric_caps_test)
  set_tests_properties(production_platform_numeric_caps PROPERTIES TIMEOUT 10)
  # 生产车型选择和中断后端共用可控 PRIMASK，覆盖嵌套与核心／辅助故障。
  add_executable(platform_irq_test platform_irq_test.c ../../framework/platform/mc02/bsp/os/platform_irq_stm32.c
    ../../framework/runtime/composition/vehicle_selection.c ../../framework/runtime/composition/module_plan.c)
  target_include_directories(platform_irq_test BEFORE PRIVATE platform_irq_fakes)
  target_include_directories(platform_irq_test PRIVATE ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} .)
  target_compile_definitions(platform_irq_test PRIVATE MC02_CONFIG_GENERATED=1) # 使用测试生成的车型选择。
  target_compile_options(platform_irq_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME production_platform_irq_restore_and_vehicle_failure COMMAND platform_irq_test)
  set_tests_properties(production_platform_irq_restore_and_vehicle_failure PROPERTIES TIMEOUT 10)
  # 使用生产同步后端和可嵌套主机锁，验证任务临界区配对及毫秒回绕。
  add_executable(platform_sync_test platform_sync_test.c ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c
    host_critical_model.c)
  target_include_directories(platform_sync_test BEFORE PRIVATE daemon_source_fakes)
  target_include_directories(platform_sync_test PRIVATE ${MC02_TEST_BSP_OS_INCLUDES} .)
  target_compile_options(platform_sync_test PRIVATE -Wall -Wextra -Werror)
  target_link_libraries(platform_sync_test PRIVATE Threads::Threads)
  add_test(NAME production_platform_sync_nesting_and_wrap COMMAND platform_sync_test)
  set_tests_properties(production_platform_sync_nesting_and_wrap PROPERTIES TIMEOUT 10)
  # FreeRTOS 统计只在后端转换，测试验证名称边界、数量变化和失败输出不变。
  add_executable(platform_task_stats_test platform_task_stats_test.c
    ../../framework/platform/rtos/freertos/platform_task_stats_freertos.c) # 用生产后端适配器，替身只实现 RTOS 返回数据。
  target_include_directories(platform_task_stats_test BEFORE PRIVATE platform_task_stats_fakes)
  target_include_directories(platform_task_stats_test PRIVATE ${MC02_TEST_BSP_OS_INCLUDES} .)
  target_compile_options(platform_task_stats_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME production_platform_task_stats_snapshot_and_bounds COMMAND platform_task_stats_test)
  set_tests_properties(production_platform_task_stats_snapshot_and_bounds PROPERTIES TIMEOUT 10)
  add_executable(daemon_source_monitor_test daemon_source_monitor_test.c
    ${MC02_HOST_DAEMON_SOURCES} ../../framework/runtime/monitoring/daemon_event_task.c
    ../../framework/platform/rtos/freertos/platform_os_freertos.c # 用生产适配器调用测试中的 CMSIS 替身。
    host_critical_model.c)
  target_include_directories(daemon_source_monitor_test BEFORE PRIVATE daemon_source_fakes)
  target_include_directories(daemon_source_monitor_test PRIVATE ../../framework/runtime/monitoring ../../framework/runtime/monitoring ${MC02_TEST_BSP_OS_INCLUDES} .)
  target_compile_options(daemon_source_monitor_test PRIVATE -Wall -Wextra -Werror)
  target_link_libraries(daemon_source_monitor_test PRIVATE Threads::Threads)
  foreach(scenario IN ITEMS platform-task deadlines wrap fifo-overflow policies expiration consumers-task-retry threads)
    add_test(NAME production_daemon_${scenario} COMMAND daemon_source_monitor_test ${scenario})
    set_tests_properties(production_daemon_${scenario} PROPERTIES TIMEOUT 10)
  endforeach()

  add_executable(usb_diagnostic_test usb_backend_test.c ../../framework/runtime/usb/usb_transport.c
    ../../framework/platform/mc02/bsp/usb/usb_transport_port_stm32.c ../../framework/platform/mc02/bsp/diagnostics/usb_diagnostic.c
    ../../framework/platform/mc02/cubemx/USB_DEVICE/App/usbd_cdc_if.c)
  target_include_directories(usb_diagnostic_test BEFORE PRIVATE usb_backend_fakes)
  target_include_directories(usb_diagnostic_test PRIVATE ${MC02_TEST_BSP_USB_INCLUDES} ../../framework/platform/mc02/cubemx/USB_DEVICE/App)
  target_compile_definitions(usb_diagnostic_test PRIVATE MC02_BENCH_USB_DIAGNOSTICS=1
    MC02_PROFILE_BENCH_SAFE=1 MC02_HEATER_ENABLED=0)
  target_compile_options(usb_diagnostic_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME production_usb_diagnostic_finite_recovery COMMAND usb_diagnostic_test diagnostic)
  set_tests_properties(production_usb_diagnostic_finite_recovery PROPERTIES TIMEOUT 10)

  add_executable(usb_backend_test usb_backend_test.c ../../framework/runtime/usb/usb_transport.c
    ../../framework/platform/mc02/bsp/usb/usb_transport_port_stm32.c ../../framework/platform/mc02/cubemx/USB_DEVICE/App/usbd_cdc_if.c)
  target_include_directories(usb_backend_test BEFORE PRIVATE usb_backend_fakes)
  target_include_directories(usb_backend_test PRIVATE ${MC02_TEST_BSP_USB_INCLUDES} ../../framework/platform/mc02/cubemx/USB_DEVICE/App)
  target_compile_options(usb_backend_test PRIVATE -Wall -Wextra -Werror)
  foreach(scenario completion fifo-failure stop rearm-error)
    add_test(NAME production_usb_backend_${scenario} COMMAND usb_backend_test ${scenario})
    set_tests_properties(production_usb_backend_${scenario} PROPERTIES TIMEOUT 10)
  endforeach()

  add_executable(vision_sp_stream_test vision_sp_stream_test.c
    ../../framework/modules/communication/vision/vision_protocol.c)
  target_include_directories(vision_sp_stream_test PRIVATE ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES})
  target_link_libraries(vision_sp_stream_test PRIVATE mc02_software_crc)
  add_test(NAME production_vision_sp_stream_blocks COMMAND vision_sp_stream_test)
  set_tests_properties(production_vision_sp_stream_blocks PROPERTIES TIMEOUT 10)

  add_executable(vision_protocol_v2_test vision_protocol_v2_test.c
    ../../framework/modules/communication/vision/vision_protocol_v2.c)
  target_include_directories(vision_protocol_v2_test PRIVATE
    ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
  target_link_libraries(vision_protocol_v2_test PRIVATE mc02_software_crc m)
  target_compile_options(vision_protocol_v2_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
  add_test(NAME production_vision_v2_vectors_and_streaming COMMAND vision_protocol_v2_test)
  set_tests_properties(production_vision_v2_vectors_and_streaming PROPERTIES TIMEOUT 10)

  # MasterProcess、消息中心和V2编解码共同运行；仅替换USB、Daemon与毫秒时钟。
  add_executable(vision_v2_link_test vision_v2_link_test.c
    ../../application/vision/master_process.c
    ../../framework/modules/communication/vision/vision_protocol.c
    ../../framework/modules/communication/vision/vision_protocol_v2.c
    ../../framework/modules/communication/time_sync/time_mapping.c
    ../../application/topics/robot_topics.c
    ${MC02_HOST_MESSAGE_CENTER_SOURCES})
  target_include_directories(vision_v2_link_test BEFORE PRIVATE
    vision_v2_link_fakes crc_protocol_fakes)
  target_include_directories(vision_v2_link_test PRIVATE
    ${MC02_TEST_BSP_USB_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_TOPICS_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES}
    ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_MODULES_REFEREE_INCLUDES} ../../framework/runtime/monitoring ${MC02_TEST_MODULES_ALGORITHM_INCLUDES}
    ../../framework/modules/communication/time_sync)
  target_compile_definitions(vision_v2_link_test PRIVATE VISION_USE_VCP=1
    MC02_VISION_PROTOCOL_V2=1)
  target_compile_options(vision_v2_link_test PRIVATE -Wall -Wextra -Werror
    -fno-fast-math -ffunction-sections -fdata-sections)
  target_link_options(vision_v2_link_test PRIVATE -Wl,--gc-sections)
  target_link_libraries(vision_v2_link_test PRIVATE mc02_software_crc m)
  add_test(NAME production_v2_master_receive_topics_and_reports COMMAND vision_v2_link_test)
  set_tests_properties(production_v2_master_receive_topics_and_reports PROPERTIES TIMEOUT 10)

  # USB核心直接使用生产实现；端点模型与线程只在独立测试进程中存在。
  add_executable(usb_transport_test usb_transport_test.c ../../framework/runtime/usb/usb_transport.c)
  target_include_directories(usb_transport_test PRIVATE ${MC02_TEST_BSP_USB_INCLUDES})
  target_link_libraries(usb_transport_test PRIVATE Threads::Threads)
  target_compile_options(usb_transport_test PRIVATE -Wall -Wextra -Werror)
  target_link_options(usb_transport_test PRIVATE -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=free)
  foreach(scenario arguments queue time-generation sending timeout stop-failure start-error exhaustion retry
      late-completion cancel-resume transfer-error init-failure enumeration wrap transmit-only receive-only stable-gap threads)
    add_test(NAME production_usb_transport_${scenario} COMMAND usb_transport_test ${scenario})
    set_tests_properties(production_usb_transport_${scenario} PROPERTIES TIMEOUT 10)
  endforeach()

  # 继续注入 SPI 失败，确认共享外设相互隔离，不再模拟屏幕像素。
  add_executable(spi_init_isolation_test spi_init_isolation_test.c ../../framework/platform/mc02/cubemx/Core/Src/spi.c)
  target_include_directories(spi_init_isolation_test BEFORE PRIVATE spi_init_fakes)
  target_compile_options(spi_init_isolation_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME production_spi_init_failure_isolation COMMAND spi_init_isolation_test)
  set_tests_properties(production_spi_init_failure_isolation PROPERTIES TIMEOUT 10)
  foreach(profile IN ITEMS bench_safe robot_disabled robot_enabled)
    set(target tim_profile_${profile})
    add_executable(${target} tim_profile_test.c ../../framework/platform/mc02/cubemx/Core/Src/tim.c)
    target_include_directories(${target} BEFORE PRIVATE tim_profile_fakes)
    target_compile_options(${target} PRIVATE -ffunction-sections -fdata-sections)
    target_link_options(${target} PRIVATE -Wl,--gc-sections)
    if(profile STREQUAL "robot_enabled")
      target_compile_definitions(${target} PRIVATE MC02_PROFILE_ROBOT=1 MC02_HEATER_ENABLED=1)
    elseif(profile STREQUAL "bench_safe")
      target_compile_definitions(${target} PRIVATE MC02_PROFILE_BENCH_SAFE=1 MC02_HEATER_ENABLED=0)
    else()
      target_compile_definitions(${target} PRIVATE MC02_PROFILE_ROBOT=1 MC02_HEATER_ENABLED=0)
    endif()
  endforeach()
  # 直接运行生产 TIM 初始化，在三个 HAL 步骤注入失败并检查输出引脚。
  add_executable(tim_checked_test tim_checked_test.c ../../framework/platform/mc02/cubemx/Core/Src/tim.c)
  target_include_directories(tim_checked_test BEFORE PRIVATE tim_profile_fakes .)
  target_compile_options(tim_checked_test PRIVATE -ffunction-sections -fdata-sections -Wall -Wextra -Werror)
  target_link_options(tim_checked_test PRIVATE -Wl,--gc-sections)
  add_test(NAME production_tim_checked_failures COMMAND tim_checked_test)
endif()

include(CTest)

# 验证周期维护入口各自只调用其板级后端。
add_executable(platform_maintenance_test platform_maintenance_test.c
  ../../framework/platform/mc02/bsp/adapters/platform_maintenance_stm32.c)
target_include_directories(platform_maintenance_test BEFORE PRIVATE platform_maintenance_fakes)
target_include_directories(platform_maintenance_test PRIVATE ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_definitions(platform_maintenance_test PRIVATE TEST_ADC_SELECTED=1) # 默认兼容路径继续更新 ADC。
target_compile_options(platform_maintenance_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_maintenance_dispatch COMMAND platform_maintenance_test)
set_tests_properties(production_platform_maintenance_dispatch PROPERTIES TIMEOUT 10)

# 分别编译已选和未选 ADC 的生产维护入口，验证未选资源没有周期调用。
foreach(adc_selected IN ITEMS 0 1)
  add_executable(platform_maintenance_adc_${adc_selected}_test platform_maintenance_test.c
    ../../framework/platform/mc02/bsp/adapters/platform_maintenance_stm32.c)
  target_include_directories(platform_maintenance_adc_${adc_selected}_test BEFORE PRIVATE platform_maintenance_fakes)
  target_include_directories(platform_maintenance_adc_${adc_selected}_test PRIVATE ${MC02_TEST_BSP_OS_INCLUDES})
  target_compile_definitions(platform_maintenance_adc_${adc_selected}_test PRIVATE
    MC02_CONFIG_GENERATED=1 MC02_FEATURE_ADC=${adc_selected} TEST_ADC_SELECTED=${adc_selected})
  target_compile_options(platform_maintenance_adc_${adc_selected}_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME production_platform_maintenance_adc_${adc_selected}
    COMMAND platform_maintenance_adc_${adc_selected}_test)
endforeach()


# 对生成配置的 ADC 平台适配器验证绑定与实际读取行为。
foreach(adc_selected IN ITEMS 0 1)
  add_executable(platform_adc_selection_${adc_selected}_test platform_adc_selection_test.c
    ../../framework/platform/mc02/bsp/adapters/platform_adc_stm32.c)
  target_include_directories(platform_adc_selection_${adc_selected}_test PRIVATE
    . ${MC02_TEST_BSP_BOARD_INCLUDES} ../../framework/platform/mc02/bsp/adc platform_maintenance_fakes)
  target_compile_definitions(platform_adc_selection_${adc_selected}_test PRIVATE
    MC02_CONFIG_GENERATED=1 MC02_FEATURE_ADC=${adc_selected} TEST_ADC_SELECTED=${adc_selected})
  target_compile_options(platform_adc_selection_${adc_selected}_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME production_platform_adc_selection_${adc_selected}
    COMMAND platform_adc_selection_${adc_selected}_test)
endforeach()

# 只用替身验证显式启用的回环入口，主机测试不连接 CAN 硬件。
add_executable(platform_can_diagnostic_test platform_can_diagnostic_test.c
  ../../framework/platform/mc02/bsp/can/platform_can_diagnostic_stm32.c)
target_include_directories(platform_can_diagnostic_test BEFORE PRIVATE platform_maintenance_fakes)
target_include_directories(platform_can_diagnostic_test PRIVATE ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_definitions(platform_can_diagnostic_test PRIVATE CAN_SELFTEST_LOOPBACK=1)
target_compile_options(platform_can_diagnostic_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_can_diagnostic COMMAND platform_can_diagnostic_test)
set_tests_properties(production_platform_can_diagnostic PROPERTIES TIMEOUT 10)

# 只替换 DWT 时间来源，检查诊断毫秒值经过平台后端保持不变。
add_executable(platform_timeline_ms_test platform_timeline_ms_test.c
  ../../framework/platform/mc02/bsp/adapters/platform_timeline_ms_stm32.c)
target_include_directories(platform_timeline_ms_test BEFORE PRIVATE shoot_fakes)
target_include_directories(platform_timeline_ms_test PRIVATE ${MC02_TEST_BSP_DWT_INCLUDES})
target_compile_options(platform_timeline_ms_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_timeline_ms COMMAND platform_timeline_ms_test)
set_tests_properties(production_platform_timeline_ms PROPERTIES TIMEOUT 10)

add_executable(time_mapping_test time_mapping_test.c
  ../../framework/modules/communication/time_sync/time_mapping.c)
target_include_directories(time_mapping_test PRIVATE ../../framework/modules/communication/time_sync)
target_compile_options(time_mapping_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
add_test(NAME production_time_mapping_wrap_expiry_and_recovery COMMAND time_mapping_test)
set_tests_properties(production_time_mapping_wrap_expiry_and_recovery PROPERTIES TIMEOUT 10)

# 生产 WS2812 初始化只配置 PA7，避免改写 ADC 按键的 PA5 模拟输入。
add_executable(ws2812_pin_ownership_test ws2812_pin_ownership_test.c
  ../../framework/platform/mc02/bsp/ws2812/ws2812.c ../../framework/platform/mc02/bsp/adapters/platform_rgb_mc02.c
  ../../framework/modules/alarm/led.c ../../framework/modules/alarm/robot_alarm_policy.c)
target_include_directories(ws2812_pin_ownership_test BEFORE PRIVATE ws2812_pin_fakes)
target_include_directories(ws2812_pin_ownership_test PRIVATE . ../../framework/platform/mc02/bsp/ws2812 ${MC02_TEST_BSP_BOARD_INCLUDES} ../../framework/platform/mc02/cubemx/Core/Inc ../../framework/platform/mc02/startup/include ../../framework/platform/mc02/bsp/i2c/include ../../framework/modules/alarm)
target_compile_options(ws2812_pin_ownership_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario success timeout isolation error cache dirty cache-active early early-error late false-ready start-error complete-error policy resource-busy dma-stop-error spi-stop-error)
  add_test(NAME production_ws2812_${scenario} COMMAND ws2812_pin_ownership_test ${scenario})
  set_tests_properties(production_ws2812_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
if(UNIX AND NOT APPLE)
  find_package(Threads REQUIRED)
  target_compile_definitions(ws2812_pin_ownership_test PRIVATE WS2812_TEST_THREADS=1)
  target_link_libraries(ws2812_pin_ownership_test PRIVATE Threads::Threads)
  add_test(NAME production_ws2812_threads COMMAND ws2812_pin_ownership_test threads)
  set_tests_properties(production_ws2812_threads PROPERTIES TIMEOUT 10)
endif()

# 告警策略使用生产纯逻辑，独立覆盖仲裁、节奏、静音期限和输出通道降级。
add_executable(robot_alarm_policy_test robot_alarm_policy_test.c
  ../../framework/modules/alarm/robot_alarm_policy.c)
target_include_directories(robot_alarm_policy_test PRIVATE ../../framework/modules/alarm ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_options(robot_alarm_policy_test PRIVATE -Wall -Wextra -Werror
  -fno-fast-math)
foreach(scenario priority timing mute validation outputs)
  add_test(NAME production_robot_alarm_${scenario} COMMAND robot_alarm_policy_test ${scenario})
  set_tests_properties(production_robot_alarm_${scenario} PROPERTIES TIMEOUT 10)
endforeach()

# 蜂鸣器目标链接生产音符映射；仅以记录 PWM 调用的替身代替定时器外设。
add_executable(buzzer_driver_test buzzer_driver_test.c ../../framework/modules/alarm/buzzer.c
  ../../framework/platform/mc02/bsp/adapters/platform_buzzer_mc02.c)
target_include_directories(buzzer_driver_test BEFORE PRIVATE alarm_driver_fakes)
target_include_directories(buzzer_driver_test PRIVATE ../../framework/modules/alarm ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_options(buzzer_driver_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
if(UNIX)
  target_link_libraries(buzzer_driver_test PRIVATE m)
endif()
foreach(scenario notes failure)
  add_test(NAME production_buzzer_${scenario} COMMAND buzzer_driver_test ${scenario})
  set_tests_properties(production_buzzer_${scenario} PROPERTIES TIMEOUT 10)
endforeach()

# 告警运行桥接链接生产策略和适配层；替换平台时钟、中断、安全状态及两个外设驱动。
add_executable(alarm_startup_test alarm_startup_test.c ../../framework/runtime/startup/alarm_startup.c
  ../../framework/runtime/composition/module_plan.c)
target_include_directories(alarm_startup_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES}
  ../../framework/modules/alarm ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_options(alarm_startup_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_alarm_startup_core_and_degraded COMMAND alarm_startup_test)
set_tests_properties(production_alarm_startup_core_and_degraded PROPERTIES TIMEOUT 10)

# 用生产依赖计划检查 RTT 失败时核心与辅助模块的不同结果。
add_executable(log_startup_test log_startup_test.c ../../framework/runtime/startup/log_startup.c
  ../../framework/runtime/composition/module_plan.c)
target_include_directories(log_startup_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES})
target_compile_options(log_startup_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_log_startup_core_and_degraded COMMAND log_startup_test)
set_tests_properties(production_log_startup_core_and_degraded PROPERTIES TIMEOUT 10)

# 使用生产模块依赖传播检查诊断后的 CAN 隔离。
add_executable(robot_can_guard_test robot_can_guard_test.c ../../framework/runtime/can/robot_can_guard.c
  ../../framework/runtime/composition/module_plan.c)
target_include_directories(robot_can_guard_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES}
  ${MC02_TEST_BSP_CAN_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_options(robot_can_guard_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_robot_can_guard_core_and_aux COMMAND robot_can_guard_test)
set_tests_properties(production_robot_can_guard_core_and_aux PROPERTIES TIMEOUT 10)

add_executable(robot_can_runtime_test robot_can_runtime_test.c ../../framework/runtime/can/robot_can_runtime.c
  ../../framework/runtime/composition/module_plan.c ../../framework/runtime/safety/robot_safety.c
  ../../framework/runtime/safety/can_recovery.c) # 使用生产模块依赖、安全管理和恢复计算。
target_include_directories(robot_can_runtime_test BEFORE PRIVATE robot_cmd_fakes) # 提供主机中断与日志替身。
target_include_directories(robot_can_runtime_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES}
  ../../framework/runtime/safety ${MC02_TEST_BSP_CAN_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(robot_can_runtime_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_robot_can_runtime_core_fault COMMAND robot_can_runtime_test) # 核心总线故障即时撤销许可。

# 使用生产模块依赖图检查标准／扩展过滤器和全局登记容量。
add_executable(robot_can_capacity_test robot_can_capacity_test.c ../../framework/runtime/can/robot_can_capacity.c
  ../../framework/runtime/composition/module_plan.c)
target_include_directories(robot_can_capacity_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_options(robot_can_capacity_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_robot_can_capacity_core_and_aux COMMAND robot_can_capacity_test)
set_tests_properties(production_robot_can_capacity_core_and_aux PROPERTIES TIMEOUT 10)

add_executable(robot_can_requirements_test robot_can_requirements_test.c ../../framework/runtime/can/robot_can_requirements.c
  ../../framework/runtime/can/robot_can_capacity.c ../../framework/runtime/composition/module_plan.c)
target_include_directories(robot_can_requirements_test BEFORE PRIVATE robot_def_role_fakes)
target_include_directories(robot_can_requirements_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_definitions(robot_can_requirements_test PRIVATE MC02_PROFILE_ROBOT=1 CHASSIS_BOARD=1)
target_compile_options(robot_can_requirements_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_robot_can_requirements_mapping COMMAND robot_can_requirements_test)

add_executable(robot_can_motor_recovery_test robot_can_motor_recovery_test.c
  ../../framework/runtime/can/robot_can_motor_recovery.c ../../framework/runtime/composition/module_plan.c
  ../../framework/runtime/safety/can_recovery.c) # 核对车型设备与逐台恢复反馈。
target_include_directories(robot_can_motor_recovery_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES}
  ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES} ../../framework/contracts ${MC02_TEST_MODULES_MOTOR_INCLUDES} ../../framework/modules/motor/dji
  ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ../../framework/runtime/monitoring ../../framework/runtime/safety ../../framework/modules/alarm ${MC02_TEST_MODULES_REFEREE_INCLUDES}
  ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES}
  ${MC02_TEST_BSP_BOARD_INCLUDES} ${MC02_TEST_BSP_CAN_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES})
target_compile_definitions(robot_can_motor_recovery_test PRIVATE MC02_PROFILE_ROBOT=1 ONE_BOARD=1)
target_compile_options(robot_can_motor_recovery_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_can_recovery_motor_manifest COMMAND robot_can_motor_recovery_test)

add_executable(robot_control_feedback_test robot_control_feedback_test.c ../../framework/runtime/supervision/robot_control_feedback.c) # 使用生产反馈汇总实现。
target_include_directories(robot_control_feedback_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES}
  ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES} ../../framework/contracts ${MC02_TEST_MODULES_MOTOR_INCLUDES} ../../framework/modules/motor/dji ${MC02_TEST_MODULES_ALGORITHM_INCLUDES}
  ../../framework/runtime/monitoring ../../framework/runtime/safety ../../framework/modules/alarm ${MC02_TEST_MODULES_REFEREE_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES}
  ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES} ${MC02_TEST_BSP_CAN_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES})
target_compile_options(robot_control_feedback_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_control_feedback_by_function COMMAND robot_control_feedback_test)

add_executable(robot_can_recovery_coordinator_test robot_can_recovery_coordinator_test.c
  ../../framework/runtime/can/robot_can_recovery_coordinator.c ../../framework/runtime/safety/can_recovery.c # 验证实际协调逻辑。
  ../../framework/runtime/messaging/message_center.c) # 由实际话题记录撤销和恢复后的新发布区间。
target_include_directories(robot_can_recovery_coordinator_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES}
  ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES} ../../framework/contracts ${MC02_TEST_MODULES_MOTOR_INCLUDES} ../../framework/modules/motor/dji
  ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ../../framework/runtime/monitoring ../../framework/runtime/safety ../../framework/modules/alarm ${MC02_TEST_MODULES_REFEREE_INCLUDES}
  ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_MODULES_REMOTE_INCLUDES}
  ${MC02_TEST_BSP_BOARD_INCLUDES} ${MC02_TEST_BSP_CAN_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES})
target_compile_options(robot_can_recovery_coordinator_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_can_recovery_coordinator COMMAND robot_can_recovery_coordinator_test)

add_executable(robot_can_requirements_disabled_test robot_can_requirements_disabled_test.c
  ../../framework/runtime/can/robot_can_requirements.c) # 使用关闭业务模块的生成配置检查双板需求。
target_include_directories(robot_can_requirements_disabled_test BEFORE PRIVATE motor_profile_fakes robot_def_role_fakes)
target_include_directories(robot_can_requirements_disabled_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_definitions(robot_can_requirements_disabled_test PRIVATE MC02_CONFIG_GENERATED=1 MC02_PROFILE_ROBOT=1 CHASSIS_BOARD=1)
target_compile_options(robot_can_requirements_disabled_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_robot_can_requirements_disabled COMMAND robot_can_requirements_disabled_test)

add_executable(robot_alarm_adapter_test robot_alarm_adapter_test.c
  ../../framework/modules/alarm/robot_alarm.c ../../framework/modules/alarm/robot_alarm_policy.c)
target_include_directories(robot_alarm_adapter_test BEFORE PRIVATE robot_alarm_adapter_fakes)
target_include_directories(robot_alarm_adapter_test PRIVATE ../../framework/modules/alarm ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_options(robot_alarm_adapter_test PRIVATE -Wall -Wextra -Werror
  -fno-fast-math)
foreach(scenario init-degraded partial missing-resource mute-generation mute-serial snapshot-failure unknown-state idempotent-init)
  add_test(NAME production_robot_alarm_adapter_${scenario}
    COMMAND robot_alarm_adapter_test ${scenario})
  set_tests_properties(production_robot_alarm_adapter_${scenario} PROPERTIES TIMEOUT 10)
endforeach()

function(mc02_add_vehicle_health_test suffix)
  set(target vehicle_health_${suffix}_test)
  add_executable(${target} vehicle_health_test.c ../../framework/runtime/health/vehicle_health.c
    ../../application/diagnostics/vehicle_health_diag.c ../../framework/runtime/startup/init_diagnostic.c)
  target_include_directories(${target} BEFORE PRIVATE init_diagnostic_fakes)
  target_include_directories(${target} PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
  target_compile_features(${target} PRIVATE c_std_11)
  target_compile_options(${target} PRIVATE -Wall -Wextra -Werror)
  target_compile_definitions(${target} PRIVATE ${ARGN})
  if(UNIX)
    find_package(Threads REQUIRED)
    target_link_libraries(${target} PRIVATE Threads::Threads m)
    target_compile_definitions(${target} PRIVATE VEHICLE_HEALTH_TEST_THREADS=1)
  endif()
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_link_options(${target} PRIVATE -Wl,--wrap=malloc -Wl,--wrap=calloc
      -Wl,--wrap=realloc -Wl,--wrap=free)
  endif()
  add_test(NAME production_vehicle_health_${suffix} COMMAND ${target})
  set_tests_properties(production_vehicle_health_${suffix} PROPERTIES TIMEOUT 10)
endfunction()
mc02_add_vehicle_health_test(bench MC02_PROFILE_BENCH_SAFE=1 MC02_HEATER_ENABLED=0 VISION_USE_VCP=1)
mc02_add_vehicle_health_test(single MC02_PROFILE_ROBOT=1 ONE_BOARD=1 MC02_HEATER_ENABLED=1 VISION_USE_VCP=1)
mc02_add_vehicle_health_test(chassis MC02_PROFILE_ROBOT=1 CHASSIS_BOARD=1 MC02_HEATER_ENABLED=1 VISION_USE_UART=1)
mc02_add_vehicle_health_test(gimbal MC02_PROFILE_ROBOT=1 GIMBAL_BOARD=1 MC02_HEATER_ENABLED=1 VISION_USE_VCP=1)
mc02_add_vehicle_health_test(generated MC02_CONFIG_GENERATED=1 MC02_PROFILE_BENCH_SAFE=1 VISION_USE_VCP=1)
target_include_directories(vehicle_health_generated_test BEFORE PRIVATE vehicle_health_generated_fakes)
mc02_add_vehicle_health_test(commissioning MC02_CONFIG_GENERATED=1 MC02_PROFILE_BENCH_SAFE=1 MC02_TEST_COMMISSIONING=1 VISION_USE_VCP=1) # 验证调试身份与裸板身份不同。
target_include_directories(vehicle_health_commissioning_test BEFORE PRIVATE vehicle_health_generated_fakes) # 复用可控的生成配置输入。
# 三位小数入口独立于日志硬件；Python Decimal提供不同实现的数值参考。
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_executable(
  bsp_adc_snapshot_test
  bsp_adc_snapshot_test.c
  ../../framework/platform/mc02/bsp/adc/bsp_adc.c)
target_include_directories(bsp_adc_snapshot_test BEFORE PRIVATE bsp_adc_fakes)
target_include_directories(bsp_adc_snapshot_test PRIVATE ../../framework/platform/mc02/bsp/adc)
add_test(NAME production_adc_snapshot_age_error_and_diagnostics COMMAND bsp_adc_snapshot_test)
set_tests_properties(production_adc_snapshot_age_error_and_diagnostics PROPERTIES TIMEOUT 10)

add_executable(
  bsp_adc_invalid_config_test
  bsp_adc_snapshot_test.c
  ../../framework/platform/mc02/bsp/adc/bsp_adc.c)
target_include_directories(bsp_adc_invalid_config_test BEFORE PRIVATE bsp_adc_fakes)
target_include_directories(bsp_adc_invalid_config_test PRIVATE ../../framework/platform/mc02/bsp/adc)
target_compile_definitions(bsp_adc_invalid_config_test PRIVATE
  BSP_ADC_EXPECT_INVALID_CONFIG
  BSP_ADC_VREF_MV=0u)
add_test(NAME production_adc_rejects_invalid_voltage_config COMMAND bsp_adc_invalid_config_test)
set_tests_properties(production_adc_rejects_invalid_voltage_config PROPERTIES TIMEOUT 10)

add_test(NAME production_adc_vin_measurement_tool
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_adc_vin_measurement.py)
set_tests_properties(production_adc_vin_measurement_tool PROPERTIES TIMEOUT 10)

add_executable(float_to_string_test float_to_string_test.c ../../framework/runtime/log/float_to_string.c)
target_include_directories(float_to_string_test PRIVATE ${MC02_TEST_BSP_LOG_INCLUDES})
target_compile_features(float_to_string_test PRIVATE c_std_11)
target_compile_options(float_to_string_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
if(UNIX)
  find_package(Threads REQUIRED)
  target_link_libraries(float_to_string_test PRIVATE m Threads::Threads)
  target_compile_definitions(float_to_string_test PRIVATE FLOAT2STR_TEST_THREADS=1)
endif()
foreach(scenario IN ITEMS values failures instances)
  add_test(NAME production_float_to_string_${scenario} COMMAND float_to_string_test ${scenario})
  set_tests_properties(production_float_to_string_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
add_test(NAME production_float_to_string_decimal_reference
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/float_to_string_reference.py
    $<TARGET_FILE:float_to_string_test>)
set_tests_properties(production_float_to_string_decimal_reference PROPERTIES TIMEOUT 10)

# 两个独立调用源文件共同链接生产启动实现，防止头文件再次带入函数体。
add_executable(bsp_init_link_test bsp_init_link_test.c bsp_init_caller_a.c
  bsp_init_caller_b.c ../../framework/platform/mc02/bsp/startup/bsp_init.c)
target_include_directories(bsp_init_link_test BEFORE PRIVATE bsp_init_fakes)
target_include_directories(bsp_init_link_test PRIVATE ${MC02_TEST_BSP_INCLUDES})
target_compile_features(bsp_init_link_test PRIVATE c_std_11)
target_compile_options(bsp_init_link_test PRIVATE -Wall -Wextra -Werror)
foreach(caller IN ITEMS a b watchdog-fail adc-disabled adc-board-fail adc-start-fail deadline-enter-fail deadline-leave-fail log-rtt-fail log-uart-fail log-both-fail log-query-fail)
  add_test(NAME production_bsp_init_link_${caller} COMMAND bsp_init_link_test ${caller})
  set_tests_properties(production_bsp_init_link_${caller} PROPERTIES TIMEOUT 10)
endforeach()
# 生产 LK、PID 和 Daemon 共同链接；仅替换 CAN 与硬件时基，检查资源回滚及三总线路由。
add_executable(lk_motor_registration_test lk_motor_registration_test.c
  ${MC02_HOST_LK_SOURCES} ../../framework/modules/motor/motor_feedback.c
  ../../framework/platform/mc02/bsp/adapters/platform_time_us_stm32.c # 微秒时间沿用测试的 DWT 替身。
  ../../framework/modules/motor/motor_pid.c
  ../../framework/modules/algorithm/controller.c ${MC02_HOST_DAEMON_SOURCES})
target_include_directories(lk_motor_registration_test BEFORE PRIVATE lk_motor_fakes)
target_include_directories(lk_motor_registration_test PRIVATE ../../framework/modules/motor/lk
  ${MC02_TEST_MODULES_MOTOR_INCLUDES} ../../framework/contracts ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ../../framework/runtime/monitoring)
target_compile_options(lk_motor_registration_test PRIVATE -Wall -Wextra -Werror)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(lk_motor_registration_test PRIVATE -fno-builtin-malloc -fno-builtin-free)
endif()
if(CMAKE_C_COMPILER_ID STREQUAL "GNU" OR
   (CMAKE_C_COMPILER_ID MATCHES "Clang" AND NOT APPLE))
  target_compile_definitions(lk_motor_registration_test PRIVATE LK_TEST_ALLOC_WRAP=1)
  target_link_options(lk_motor_registration_test PRIVATE
    -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=free)
endif()
foreach(scenario IN ITEMS registration can_failure sparse routing)
  add_test(NAME production_lk_motor_${scenario} COMMAND lk_motor_registration_test ${scenario})
  set_tests_properties(production_lk_motor_${scenario} PROPERTIES TIMEOUT 10)
endforeach()

# 这组回归链接生产 BSP CAN 注册与发送实现，仅替换 HAL、时间和日志。
add_executable(lk_motor_bsp_can_test lk_motor_bsp_can_test.c
  ../../framework/runtime/composition/module_plan.c # 联合依赖计划、真实消息中心与电机注册回退。
  ../../framework/runtime/can/robot_can_runtime.c # 联合车型核心依赖与实际故障通知。
  ../../framework/runtime/startup/robot_startup.c # 联合启动协调器检查核心失败不创建任务。
  ${MC02_HOST_LK_SOURCES} ../../framework/modules/motor/motor_feedback.c
  ../../framework/platform/mc02/bsp/super_cap/super_cap.c # 联合生产电容和 CAN 驱动验证启动回退。
  ../../framework/platform/mc02/bsp/can/platform_can_stm32.c # 通过生产适配复用真实 CAN 队列。
  ../../framework/platform/mc02/bsp/can/platform_can_oneshot_stm32.c # 一次性命令使用生产板级适配。
  ../../framework/platform/mc02/bsp/can/platform_can_status_stm32.c # 通过生产适配查询逻辑总线状态。
  ../../framework/platform/mc02/bsp/can/platform_can_periodic_stm32.c # 周期发送使用生产平台适配。
  ../../framework/platform/mc02/bsp/can/platform_can_rx_stm32.c # 通过生产适配注册与派发接收端点。
  ../../framework/platform/mc02/bsp/can/platform_can_start_stm32.c # 使用生产适配单独启动 CAN 总线。
  ../../framework/platform/mc02/bsp/os/platform_irq_stm32.c # 运行期故障代次使用生产中断保护适配。
  ../../framework/modules/motor/motor_pid.c
  ${MC02_HOST_DJI_SOURCES}
  ../../framework/modules/algorithm/controller.c ${MC02_HOST_DAEMON_SOURCES} ../../framework/platform/mc02/bsp/can/bsp_can.c
  ../../framework/modules/communication/can/can_topic_wire.c ../../framework/modules/communication/can/can_topic_transport.c
  ../../framework/modules/communication/can/can_topic_link.c ../../framework/modules/communication/can/can_topic_bridge.c
  ../../framework/modules/communication/can/can_time_sync.c ../../framework/modules/communication/time_sync/time_mapping.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES})
target_include_directories(lk_motor_bsp_can_test BEFORE PRIVATE ${MC02_TEST_BSP_CAN_INCLUDES} lk_motor_can_fakes
  lk_motor_fakes . ../../framework/modules/motor/lk ${MC02_TEST_MODULES_MOTOR_INCLUDES} ../../framework/contracts
  ../../framework/modules/motor/dji ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ../../framework/runtime/monitoring ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_MODULES_CAN_COMM_INCLUDES} ../../framework/modules/communication/time_sync)
target_include_directories(lk_motor_bsp_can_test PRIVATE ../../framework/platform/mc02/bsp/super_cap ${MC02_TEST_APPLICATION_CONFIG_INCLUDES}) # 引入生产电容和模块计划接口。
target_include_directories(lk_motor_bsp_can_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ../../framework/runtime/monitoring ../../framework/runtime/safety ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES} ../../framework/platform/mc02/bsp/watchdog ../../framework/platform/mc02/bsp/safety) # 协调器只使用框架接口。
target_compile_options(lk_motor_bsp_can_test PRIVATE -Wall -Wextra -Werror
  -Wno-type-limits -ffunction-sections -fdata-sections -fno-builtin-malloc -fno-builtin-free)
target_compile_definitions(lk_motor_bsp_can_test PRIVATE MC02_CAN_SELFTEST_FAKE_HOOK=1) # 可在探针间模拟回环中断。
target_link_libraries(lk_motor_bsp_can_test PRIVATE mc02_numeric mc02_software_crc)
if(CMAKE_C_COMPILER_ID STREQUAL "GNU" OR
   (CMAKE_C_COMPILER_ID MATCHES "Clang" AND NOT APPLE))
  target_compile_definitions(lk_motor_bsp_can_test PRIVATE LK_TEST_ALLOC_WRAP=1)
  target_link_options(lk_motor_bsp_can_test PRIVATE
    -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=free -Wl,--gc-sections)
endif()
add_test(NAME production_lk_motor_bsp_can_rollback COMMAND lk_motor_bsp_can_test rollback)
add_test(NAME production_module_driver_topic_aux_failure COMMAND lk_motor_bsp_can_test module-topic-aux) # 辅助失败保留其他总线设备。
add_test(NAME production_module_driver_topic_core_failure COMMAND lk_motor_bsp_can_test module-topic-core) # 核心失败停止后续模块。
add_test(NAME production_can_registration_irq_state COMMAND lk_motor_bsp_can_test registration-irq)
add_test(NAME production_can_interrupt_before_workspace COMMAND lk_motor_bsp_can_test interrupt-before-init)
add_test(NAME production_can_rx_invalid COMMAND lk_motor_bsp_can_test rx-invalid)
set_tests_properties(production_can_rx_invalid PROPERTIES TIMEOUT 10)
add_test(NAME production_can_bus_start_and_rollback_isolation COMMAND lk_motor_bsp_can_test bus-isolation)
set_tests_properties(production_can_bus_start_and_rollback_isolation PROPERTIES TIMEOUT 10)
add_test(NAME production_can_platform_filter_capacity COMMAND lk_motor_bsp_can_test filter-capacity)
set_tests_properties(production_can_platform_filter_capacity PROPERTIES TIMEOUT 10)
add_test(NAME production_can_classic_extended_rx_and_filter_reuse COMMAND lk_motor_bsp_can_test rx-extended)
set_tests_properties(production_can_classic_extended_rx_and_filter_reuse PROPERTIES TIMEOUT 10)
add_test(NAME production_can_filter_restore_failure_isolation COMMAND lk_motor_bsp_can_test filter-restore-failure)
set_tests_properties(production_can_filter_restore_failure_isolation PROPERTIES TIMEOUT 10)
add_test(NAME production_can_standard_motor_rejects_extended_id COMMAND lk_motor_bsp_can_test motor-id-type)
set_tests_properties(production_can_standard_motor_rejects_extended_id PROPERTIES TIMEOUT 10)
add_test(NAME production_lk_motor_logical_receive COMMAND lk_motor_bsp_can_test lk-logical-receive)
add_test(NAME production_platform_can_queue COMMAND lk_motor_bsp_can_test platform-can)
add_test(NAME production_platform_can_status COMMAND lk_motor_bsp_can_test platform-can-status)
add_test(NAME production_can_busoff_cancels_queued COMMAND lk_motor_bsp_can_test busoff-cancel-queued) # 只撤销故障总线的软件旧帧。
add_test(NAME production_can_busoff_runtime_notification COMMAND lk_motor_bsp_can_test busoff-runtime) # 车型核心依赖接收实际总线故障通知。
add_test(NAME production_can_status_interrupted COMMAND lk_motor_bsp_can_test platform-can-status-interrupted) # 短故障、停止和隔离不能报告正常。
add_test(NAME production_can_status_failure_runtime_notification COMMAND lk_motor_bsp_can_test status-runtime-failure) # 状态不可读时核心总线保持隔离。
add_test(NAME production_can_busoff_rx_generation COMMAND lk_motor_bsp_can_test busoff-rx-generation) # 丢弃故障前入队的本总线反馈。
add_test(NAME production_can_busoff_rx_active COMMAND lk_motor_bsp_can_test busoff-rx-active) # 回调未结束时不得重启故障总线。
add_test(NAME production_can_busoff_rx_hardware COMMAND lk_motor_bsp_can_test busoff-rx-hardware) # 两个硬件 FIFO 均需清空。
add_test(NAME production_can_busoff_rx_read_fails COMMAND lk_motor_bsp_can_test busoff-rx-read-fails) # 读取失败保持隔离。
add_test(NAME production_can_busoff_rx_fifo1_fails COMMAND lk_motor_bsp_can_test busoff-rx-fifo1-fails) # 第二个 FIFO 失败也保持隔离。
add_test(NAME production_can_busoff_stop_fails COMMAND lk_motor_bsp_can_test busoff-stop-fails) # 停止失败不得恢复。
add_test(NAME production_can_busoff_start_fails COMMAND lk_motor_bsp_can_test busoff-start-fails) # 启动失败不得恢复。
add_test(NAME production_can_busoff_without_init COMMAND lk_motor_bsp_can_test busoff-without-init) # 接收未停止时不能认定 FIFO 已清空。
add_test(NAME production_can_busoff_fifo_stuck COMMAND lk_motor_bsp_can_test busoff-fifo-stuck) # FIFO 不下降时有界退出。
add_test(NAME production_can_busoff_inflight_quarantine COMMAND lk_motor_bsp_can_test busoff-inflight) # 硬件帧未确认不能重启。
add_test(NAME production_can_busoff_unknown_slot COMMAND lk_motor_bsp_can_test busoff-unknown-slot) # 槽位不明也要保持隔离。
add_test(NAME production_can_tx_slot_collision COMMAND lk_motor_bsp_can_test tx-slot-collision) # 槽位冲突立即隔离。
add_test(NAME production_platform_can_receive COMMAND lk_motor_bsp_can_test platform-can-rx)
add_test(NAME production_dji_receive_registration_rollback COMMAND lk_motor_bsp_can_test dji-rx-rollback)
add_test(NAME production_dji_startup_rollback COMMAND lk_motor_bsp_can_test dji-startup-rollback)
add_test(NAME production_dji_startup_rollback_after_daemon COMMAND lk_motor_bsp_can_test dji-startup-rollback-late)
add_test(NAME production_dji_startup_rollback_keeps_group COMMAND lk_motor_bsp_can_test dji-startup-rollback-group)
add_test(NAME production_super_cap_can_startup_rollback COMMAND lk_motor_bsp_can_test supercap-startup-rollback) # 检查真实 CAN 端点和队列回退。
add_test(NAME production_can_device_filter_close_failure COMMAND lk_motor_bsp_can_test device-filter-close-failure) # 设备回退时向上报告硬件过滤器错误。
add_test(NAME production_can_selftest_global_full COMMAND lk_motor_bsp_can_test selftest-global-full) # 全局注册表无临时端点。
add_test(NAME production_can_selftest_filter_full COMMAND lk_motor_bsp_can_test selftest-filter-full) # 硬件过滤器无空槽。
add_test(NAME production_can_selftest_id_conflict COMMAND lk_motor_bsp_can_test selftest-id-conflict) # 回环 ID 已被业务使用。
add_test(NAME production_can_selftest_stopped_clock COMMAND lk_motor_bsp_can_test selftest-stopped-clock) # 固定时基不能导致无限等待。
add_test(NAME production_can_selftest_loopback_complete COMMAND lk_motor_bsp_can_test selftest-loopback-complete) # 接收及硬件完成均确认后恢复。
add_test(NAME production_can_selftest_stopped_clock_queued COMMAND lk_motor_bsp_can_test selftest-stopped-clock-queued) # 撤销未进入硬件的测试帧。
set_tests_properties(production_can_selftest_stopped_clock PROPERTIES TIMEOUT 10) # 回归失败时避免长时间挂住测试。
add_test(NAME production_dji_logical_send_groups COMMAND lk_motor_bsp_can_test dji-send-groups)
add_test(NAME production_dji_feedback_gate COMMAND lk_motor_bsp_can_test dji-feedback-gate) # 本组收到反馈前不得发命令帧。
add_test(NAME production_lk_motor_bsp_can_routing COMMAND lk_motor_bsp_can_test routing)
add_test(NAME production_lk_motor_bsp_can_closed_loops COMMAND lk_motor_bsp_can_test closed_loops)
add_test(NAME production_lk_motor_bsp_can_feedforward COMMAND lk_motor_bsp_can_test feedforward)
add_test(NAME production_lk_motor_bsp_can_feedback_failure COMMAND lk_motor_bsp_can_test feedback_failure)
add_test(NAME production_lk_motor_bsp_can_feedforward_overflow COMMAND lk_motor_bsp_can_test feedforward_overflow)
foreach(direction_case IN ITEMS angle speed current open invalid)
  add_test(NAME production_lk_motor_bsp_can_direction_${direction_case}
    COMMAND lk_motor_bsp_can_test direction-${direction_case})
  set_tests_properties(production_lk_motor_bsp_can_direction_${direction_case} PROPERTIES TIMEOUT 10)
endforeach()
set_tests_properties(production_lk_motor_bsp_can_rollback production_lk_motor_bsp_can_routing
  production_lk_motor_bsp_can_closed_loops production_lk_motor_bsp_can_feedforward
  production_lk_motor_bsp_can_feedback_failure production_lk_motor_bsp_can_feedforward_overflow
  PROPERTIES TIMEOUT 10)
add_test(NAME production_can_full_queue_burst COMMAND lk_motor_bsp_can_test rx-burst)
set_tests_properties(production_can_full_queue_burst PROPERTIES TIMEOUT 10)
add_test(NAME production_dji_parser_full_queue_burst COMMAND lk_motor_bsp_can_test dji-rx-burst)
set_tests_properties(production_dji_parser_full_queue_burst PROPERTIES TIMEOUT 10)
foreach(can_tx_scenario IN ITEMS arguments-copy queue-batch-buses dispatch-deadline topic-group topic-interrupt topic-contention topic-shared topic-drain topic-sync-budget topic-absolute-deadline topic-pending topic-cancel topic-rx periodic-budget periodic-guarded-revoke expiry-cancel-wrap
    retry-abort budget-large-arithmetic retry-priority)
  string(REPLACE "-" "_" can_tx_test_suffix "${can_tx_scenario}")
  add_test(NAME production_can_tx_${can_tx_test_suffix}
    COMMAND lk_motor_bsp_can_test tx-${can_tx_scenario})
  set_tests_properties(production_can_tx_${can_tx_test_suffix} PROPERTIES TIMEOUT 10)
endforeach()

# DM 测试链接生产电机、FDCAN 注册和 Daemon；测试仅替换 HAL、RTOS、时间与日志。
add_executable(dm_motor_test dm_motor_test.c ${MC02_HOST_DM_SOURCES}
  ../../framework/platform/mc02/bsp/can/bsp_can.c ${MC02_HOST_DAEMON_SOURCES})
target_include_directories(dm_motor_test BEFORE PRIVATE dm_motor_fakes lk_motor_can_fakes .)
target_include_directories(dm_motor_test PRIVATE ../../framework/modules/motor/dm ${MC02_TEST_MODULES_MOTOR_INCLUDES}
  ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ../../framework/runtime/monitoring ../../framework/modules/alarm ${MC02_TEST_BSP_CAN_INCLUDES}
  ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/contracts)
# 生产 CAN 中已有一个无符号值与0比较的告警；只在此集成目标内屏蔽该既有告警。
target_compile_options(dm_motor_test PRIVATE -Wall -Wextra -Werror -Wno-type-limits
  -ffunction-sections -fdata-sections -fno-builtin-malloc -fno-builtin-free)
target_link_options(dm_motor_test PRIVATE -Wl,--gc-sections)
if(CMAKE_C_COMPILER_ID STREQUAL "GNU" OR
   (CMAKE_C_COMPILER_ID MATCHES "Clang" AND NOT APPLE))
  target_compile_definitions(dm_motor_test PRIVATE DM_TEST_ALLOC_WRAP=1)
  target_link_options(dm_motor_test PRIVATE -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=free)
endif()
if(UNIX)
  find_package(Threads REQUIRED)
  target_compile_definitions(dm_motor_test PRIVATE DM_TEST_THREADS=1)
  target_link_libraries(dm_motor_test PRIVATE Threads::Threads)
endif()
foreach(scenario IN ITEMS init config rollback frames reverse edges commands instances quarantine submit-stop resources disable mode-completion enable-feedback)
  add_test(NAME production_dm_motor_${scenario} COMMAND dm_motor_test ${scenario})
  set_tests_properties(production_dm_motor_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
if(UNIX)
  add_test(NAME production_dm_motor_threads COMMAND dm_motor_test threads)
  set_tests_properties(production_dm_motor_threads PROPERTIES TIMEOUT 10)
endif()

# 复用 DM 的 HAL/RTOS 替身，实际链接受限云台的 CAN 平台发送入口。
add_executable(dm_gimbal_dispatch_test dm_motor_test.c ${MC02_HOST_DM_SOURCES}
  ../../framework/platform/mc02/bsp/can/bsp_can.c ../../framework/platform/mc02/bsp/adapters/platform_dispatch_stm32.c ${MC02_HOST_DAEMON_SOURCES})
get_target_property(dm_dispatch_includes dm_motor_test INCLUDE_DIRECTORIES)
target_include_directories(dm_gimbal_dispatch_test PRIVATE ${dm_dispatch_includes})
target_compile_definitions(dm_gimbal_dispatch_test PRIVATE DM_TEST_GIMBAL_DISPATCH=1
  MC02_PROFILE_COMMISSIONING_GIMBAL=1)
target_compile_options(dm_gimbal_dispatch_test PRIVATE -Wall -Wextra -Werror -Wno-type-limits
  -ffunction-sections -fdata-sections)
target_link_options(dm_gimbal_dispatch_test PRIVATE -Wl,--gc-sections)
add_test(NAME production_dm_gimbal_shared_bus COMMAND dm_gimbal_dispatch_test shared-bus)
set_tests_properties(production_dm_gimbal_shared_bus PROPERTIES TIMEOUT 10)

# PID 本身只依赖标准 C；Linux 用真实线程检查不同实例同时计算。
add_executable(pid_test pid_test.c ../../framework/modules/algorithm/controller.c ../../framework/modules/motor/motor_pid.c)
target_include_directories(pid_test PRIVATE ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ${MC02_TEST_MODULES_MOTOR_INCLUDES})
if(UNIX)
  target_link_libraries(pid_test PRIVATE m)
  find_package(Threads REQUIRED)
  target_link_libraries(pid_test PRIVATE Threads::Threads)
  target_compile_definitions(pid_test PRIVATE PID_TEST_THREADS=1)
endif()
foreach(scenario IN ITEMS numeric improvements failures blocked instances timing)
  add_test(NAME production_pid_${scenario} COMMAND pid_test ${scenario})
  set_tests_properties(production_pid_${scenario} PROPERTIES TIMEOUT 15)
endforeach()

# 标量、向量、平均和多历史分别报告，全部在Release运行且限制执行时间。
add_executable(math_utils_test math_utils_test.c)
target_link_libraries(math_utils_test PRIVATE mc02_numeric)
target_compile_options(math_utils_test PRIVATE -Wall -Wextra -Werror)
if(UNIX)
  find_package(Threads REQUIRED)
  target_link_libraries(math_utils_test PRIVATE Threads::Threads)
  target_compile_definitions(math_utils_test PRIVATE MATH_TEST_THREADS=1)
endif()
if(UNIX AND NOT APPLE)
  target_compile_definitions(math_utils_test PRIVATE MATH_TEST_ALLOC_WRAP=1)
  target_link_options(math_utils_test PRIVATE -Wl,--wrap=malloc -Wl,--wrap=calloc
    -Wl,--wrap=realloc -Wl,--wrap=free)
endif()
foreach(scenario IN ITEMS scalars vectors average instances)
  add_test(NAME production_numeric_${scenario} COMMAND math_utils_test ${scenario})
  set_tests_properties(production_numeric_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
# 四类生产滤波共享公开入口；参考、失败、并发及频率响应分别报告。
add_executable(sample_filter_test sample_filter_test.c)
target_link_libraries(sample_filter_test PRIVATE mc02_numeric)
target_compile_options(sample_filter_test PRIVATE -Wall -Wextra -Werror)
if(UNIX)
  target_link_libraries(sample_filter_test PRIVATE Threads::Threads)
  target_compile_definitions(sample_filter_test PRIVATE FILTER_TEST_THREADS=1)
endif()
if(UNIX AND NOT APPLE)
  target_compile_definitions(sample_filter_test PRIVATE FILTER_TEST_ALLOC_WRAP=1)
  target_link_options(sample_filter_test PRIVATE -Wl,--wrap=malloc -Wl,--wrap=calloc
    -Wl,--wrap=realloc -Wl,--wrap=free)
endif()
foreach(scenario IN ITEMS reference failures instances response)
  add_test(NAME production_sample_filter_${scenario} COMMAND sample_filter_test ${scenario})
  set_tests_properties(production_sample_filter_${scenario} PROPERTIES TIMEOUT 15)
endforeach()
add_executable(motor_pid_integration_test motor_pid_integration_test.c
  ${MC02_HOST_DJI_SOURCES} ../../framework/modules/motor/motor_feedback.c
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c # 映射到此目标的临界区和毫秒时钟替身。
  ../../framework/platform/mc02/bsp/can/platform_can_periodic_stm32.c # 周期发送适配到测试队列。
  dji_can_unregister_fake.c # 此目标使用静态 CAN 测试实例。
  ../../framework/modules/motor/motor_pid.c
  ../../framework/modules/algorithm/controller.c)
target_include_directories(motor_pid_integration_test BEFORE PRIVATE motor_pid_fakes)
target_include_directories(motor_pid_integration_test PRIVATE ${MC02_TEST_MODULES_MOTOR_INCLUDES}
  ../../framework/modules/motor/dji ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ../../framework/runtime/monitoring)
if(UNIX)
  target_link_libraries(motor_pid_integration_test PRIVATE m)
endif()
target_link_libraries(motor_pid_integration_test PRIVATE mc02_numeric)
add_test(NAME production_motor_pid_cascade_and_failure COMMAND motor_pid_integration_test)
# 使用公开头编译生产 DJI 普通控制路径，禁止继承芯片和 RTOS 头目录。
add_library(dji_portable_compile OBJECT ../../framework/modules/motor/dji/dji_motor.c
  ${MC02_HOST_DJI_CONTROL_CONFIG}) # 配置检查也须在无厂商头路径时编译。
target_include_directories(dji_portable_compile PRIVATE
  ../../framework/contracts # 通用单位换算定义。
  ${MC02_TEST_MODULES_MOTOR_INCLUDES} # 电机公共定义与 PID 接口。
  ../../framework/modules/motor/dji # DJI 公共接口。
  ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} # PID 和滤波接口。
  ../../framework/runtime/monitoring # 来源监控接口。
  ../../framework/runtime/safety # 底盘许可接口。
  ${MC02_TEST_BSP_LOG_INCLUDES} # 固定事件日志接口。
  ${MC02_TEST_BSP_OS_INCLUDES} # 平台时间与临界区接口。
  ${MC02_TEST_BSP_CAN_INCLUDES}) # 逻辑 CAN 接口。
target_compile_definitions(dji_portable_compile PRIVATE CHASSIS_BOARD=1) # 同时编译底盘许可路径。
target_compile_options(dji_portable_compile PRIVATE -Wall -Wextra -Werror) # 把接口遗漏作为构建失败。
add_executable(motor_feedback_filter_test motor_feedback_filter_test.c
  ${MC02_HOST_DJI_SOURCES} ../../framework/modules/motor/motor_pid.c
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c # 映射到此目标的临界区和毫秒时钟替身。
  ../../framework/platform/mc02/bsp/can/platform_can_periodic_stm32.c # 周期发送适配到测试队列。
  dji_can_unregister_fake.c # 此目标使用静态 CAN 测试实例。
  ../../framework/modules/motor/motor_feedback.c
  ../../framework/modules/algorithm/controller.c ../../framework/modules/algorithm/sample_filter.c
  ../../framework/modules/algorithm/math_utils.c)
target_include_directories(motor_feedback_filter_test BEFORE PRIVATE motor_pid_fakes)
target_include_directories(motor_feedback_filter_test PRIVATE ${MC02_TEST_MODULES_MOTOR_INCLUDES}
  ../../framework/modules/motor/dji ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ../../framework/runtime/monitoring)
if(UNIX)
  target_link_libraries(motor_feedback_filter_test PRIVATE m)
endif()
foreach(mode IN ITEMS legacy time-constant bypass gap missing multi-instance bounds channels config)
  add_test(NAME production_dji_feedback_filter_${mode}
    COMMAND motor_feedback_filter_test ${mode})
  set_tests_properties(production_dji_feedback_filter_${mode} PROPERTIES TIMEOUT 10)
endforeach()
add_test(NAME production_dji_control_expired_feedback
  COMMAND motor_feedback_filter_test control-expired) # 离线监测仍在线时检查真实反馈期限。
add_test(NAME production_dji_single_turn_angle
  COMMAND motor_feedback_filter_test single-turn-angle) # 单圈角度和时间来自同一反馈帧。
add_executable(motor_chassis_safety_test motor_feedback_filter_test.c
  ${MC02_HOST_DJI_SOURCES} ../../framework/modules/motor/motor_pid.c
  ../../framework/platform/mc02/bsp/can/platform_can_periodic_stm32.c # 周期发送适配到测试队列。
  dji_can_unregister_fake.c # 此目标使用静态 CAN 测试实例。
  ../../framework/modules/motor/motor_feedback.c ../../framework/modules/algorithm/controller.c
  ../../framework/modules/algorithm/sample_filter.c ../../framework/modules/algorithm/math_utils.c
  ../../framework/runtime/safety/robot_safety.c)
target_include_directories(motor_chassis_safety_test BEFORE PRIVATE motor_safety_fakes motor_pid_fakes bsp_recovery_fakes)
target_include_directories(motor_chassis_safety_test PRIVATE ${MC02_TEST_MODULES_MOTOR_INCLUDES}
  ../../framework/modules/motor/dji ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ../../framework/runtime/monitoring ../../framework/runtime/safety
  ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES})
target_compile_definitions(motor_chassis_safety_test PRIVATE CHASSIS_BOARD=1)
if(MSVC)
  target_compile_options(motor_chassis_safety_test PRIVATE /FIstm32h7xx_hal.h)
else()
  target_compile_options(motor_chassis_safety_test PRIVATE -include stm32h7xx_hal.h)
endif()
if(UNIX)
  target_link_libraries(motor_chassis_safety_test PRIVATE m)
endif()
target_link_libraries(motor_chassis_safety_test PRIVATE mc02_numeric)
add_test(NAME production_dji_chassis_safety_output_gate
  COMMAND motor_chassis_safety_test chassis-safety-output)
add_executable(motor_single_safety_test motor_feedback_filter_test.c
  ${MC02_HOST_DJI_SOURCES} ../../framework/modules/motor/motor_pid.c
  ../../framework/runtime/can/robot_can_recovery_coordinator.c # 联合真实安全管理和电机反馈验证恢复协调。
  ../../framework/runtime/supervision/robot_control_feedback.c # 联合真实反馈和安全管理验证功能期限。
  ../../framework/runtime/supervision/robot_control_feedback_runtime.c # 复用固件周期提交入口，无需由测试复制反馈数据。
  ../../framework/runtime/can/robot_can_motor_recovery.c ../../framework/runtime/composition/module_plan.c # 使用真实车型映射处理生产驱动反馈。
  ../../framework/runtime/can/robot_can_runtime.c # 将电机、总线与真实安全管理共同用于恢复测试。
  ../../framework/platform/mc02/bsp/can/platform_can_periodic_stm32.c dji_can_unregister_fake.c
  ../../framework/modules/motor/motor_feedback.c ../../framework/modules/algorithm/controller.c
  ../../framework/modules/algorithm/sample_filter.c ../../framework/modules/algorithm/math_utils.c
  ../../framework/runtime/safety/robot_safety.c ../../framework/runtime/safety/can_recovery.c
  ../../framework/runtime/messaging/message_center.c) # 使用实际方向发布、撤销和队列发送前检查。
target_include_directories(motor_single_safety_test BEFORE PRIVATE motor_safety_fakes motor_pid_fakes bsp_recovery_fakes)
target_include_directories(motor_single_safety_test PRIVATE ${MC02_TEST_MODULES_MOTOR_INCLUDES}
  ../../framework/modules/motor/dji ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ../../framework/runtime/monitoring ../../framework/runtime/safety
  ${MC02_TEST_MODULES_REMOTE_INCLUDES} # 协调器的人工来源定义。
  ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ../../framework/modules/alarm ${MC02_TEST_MODULES_REFEREE_INCLUDES}
  ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES}
  ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES} ${MC02_TEST_BSP_CAN_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_definitions(motor_single_safety_test PRIVATE ONE_BOARD=1) # 选择单板发送路径。
if(MSVC)
  target_compile_options(motor_single_safety_test PRIVATE /FIstm32h7xx_hal.h)
else()
  target_compile_options(motor_single_safety_test PRIVATE -include stm32h7xx_hal.h)
endif()
target_link_libraries(motor_single_safety_test PRIVATE mc02_numeric)
if(UNIX)
  target_link_libraries(motor_single_safety_test PRIVATE m) # 主机数值函数由系统数学库提供。
endif()
add_test(NAME production_dji_single_safety_output_gate COMMAND motor_single_safety_test single-safety-output)
add_test(NAME production_dji_single_open_gimbal_feedback_gap COMMAND motor_single_safety_test single-open-gimbal-feedback-gap) # 滑模电流同样受反馈间断约束。
add_test(NAME production_dji_single_queued_feedback_expiry COMMAND motor_single_safety_test single-queued-feedback-expiry) # 排队目标不能借新反馈续期。
add_test(NAME production_dji_single_chassis_reference_expiry COMMAND motor_single_safety_test single-chassis-reference-expiry) # 底盘命令跨回绕后仍按原截止点失效。
add_test(NAME production_dji_single_chassis_queued_direction COMMAND motor_single_safety_test single-chassis-queued-direction) # 队列按原方向复核，不能被恢复后的新方向延用。
add_test(NAME production_dji_single_chassis_output_limit COMMAND motor_single_safety_test single-chassis-output-limit) # 两个安装方向的最终报文都受车型上限限制。
add_test(NAME production_dji_single_chassis_queued_stop COMMAND motor_single_safety_test single-chassis-queued-stop) # 轮位停止后再启用也不能发出旧目标。
add_test(NAME production_dji_single_chassis_reference_interleaving COMMAND motor_single_safety_test single-chassis-reference-interleaving) # 电机逐轮读取期间整组替换参考。
add_test(NAME production_dji_single_queued_feedback_gap COMMAND motor_single_safety_test single-queued-feedback-gap) # 单电机反馈间断后只撤销旧槽位。
add_test(NAME production_dji_single_queued_external_expiry COMMAND motor_single_safety_test single-queued-external-expiry) # 排队目标沿用反馈和前馈最早到期时刻。
add_test(NAME production_dji_single_loader_fire_permit COMMAND motor_single_safety_test single-loader-fire-permit) # 拨弹独立检查击发许可。
add_test(NAME production_dji_single_motion_reference_generation COMMAND motor_single_safety_test single-motion-reference-generation) # 故障后底盘和云台旧参考不能重放。
add_test(NAME production_dji_recovery_real_feedback COMMAND motor_single_safety_test recovery-real-feedback) # 用真实电机反馈推进恢复条件。
add_test(NAME production_dji_recovery_coordinator_real_motors COMMAND motor_single_safety_test recovery-coordinator-real-motors) # 协调器与真实电机及安全管理联测。
add_test(NAME production_dji_control_feedback_to_safety COMMAND motor_single_safety_test control-feedback-safety) # 分功能反馈及恢复后新来源。
add_test(NAME production_dji_chassis_feedback_timestamp_order COMMAND motor_single_safety_test chassis-feedback-timestamp-order) # 拒绝迟到旧轮速，保留正常回绕和断流判断。
add_test(NAME production_dji_chassis_feedback_dispatch_age COMMAND motor_single_safety_test chassis-feedback-dispatch-age) # 派发时丢弃过期积压，保留实际间断。
add_test(NAME production_dji_single_chassis_gap_revokes_group COMMAND motor_single_safety_test single-chassis-gap-revokes-group) # 短断流撤销跨 CAN 分组的底盘旧目标。
add_test(NAME production_dji_single_shared_frame_permissions COMMAND motor_single_safety_test single-shared-frame) # 同帧不同机构分开授权。
add_test(NAME production_dji_single_feedback_roles COMMAND motor_single_safety_test single-feedback-roles) # 同机构逐台检查反馈。
add_test(NAME production_dji_single_feedback_roles_wrap COMMAND motor_single_safety_test single-feedback-roles-wrap) # 反馈时间跨回绕仍选择最早样本。
add_test(NAME production_dji_single_feedback_roles_to_safety COMMAND motor_single_safety_test single-feedback-roles-to-safety) # 用真实汇总时间检查安全许可。
add_test(NAME production_dji_single_feedback_expired_frame COMMAND motor_single_safety_test single-feedback-expired-frame) # 排队期间反馈过期撤销旧帧。
add_test(NAME production_dji_single_unassigned_motor COMMAND motor_single_safety_test single-unassigned) # 未声明机构不能借用其他机构许可。
set_tests_properties(production_dji_single_safety_output_gate PROPERTIES TIMEOUT 10)
set_tests_properties(production_dji_chassis_safety_output_gate PROPERTIES TIMEOUT 10)
add_test(NAME production_dji_feedback_after_observed_tick
  COMMAND motor_chassis_safety_test feedback-after-observed-tick)
set_tests_properties(production_dji_feedback_after_observed_tick PROPERTIES TIMEOUT 10)
add_executable(motor_feedback_test motor_feedback_test.c ../../framework/modules/motor/motor_feedback.c)
target_include_directories(motor_feedback_test PRIVATE ${MC02_TEST_MODULES_MOTOR_INCLUDES})
target_include_directories(motor_feedback_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_options(motor_feedback_test PRIVATE -Wall -Wextra -Werror)
if(UNIX)
  target_link_libraries(motor_feedback_test PRIVATE m)
endif()
foreach(scenario IN ITEMS conversion capabilities signal)
  add_test(NAME production_motor_feedback_${scenario} COMMAND motor_feedback_test ${scenario})
  set_tests_properties(production_motor_feedback_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
add_executable(host_test_check_test test_check_test.c)
target_include_directories(host_test_check_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME host_test_check_positive_control COMMAND host_test_check_test)
add_test(NAME host_test_check_negative_control
  COMMAND ${CMAKE_COMMAND}
    -DTEST_PROGRAM=$<TARGET_FILE:host_test_check_test>
    -P ${CMAKE_CURRENT_SOURCE_DIR}/expect_check_failure.cmake)

add_executable(quaternion_ekf_inv_sqrt_test quaternion_ekf_inv_sqrt_test.c
  ../../framework/modules/algorithm/QuaternionEKF.c
  )
target_link_libraries(quaternion_ekf_inv_sqrt_test PRIVATE mc02_kf)
target_include_directories(quaternion_ekf_inv_sqrt_test PRIVATE ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
if(UNIX)
  target_compile_options(quaternion_ekf_inv_sqrt_test PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(quaternion_ekf_inv_sqrt_test PRIVATE -Wl,--gc-sections)
  target_link_libraries(quaternion_ekf_inv_sqrt_test PRIVATE m)
endif()
add_test(NAME production_quaternion_inverse_sqrt_accuracy COMMAND quaternion_ekf_inv_sqrt_test)

add_executable(attitude_filter_test attitude_filter_test.c
  ../../framework/modules/algorithm/attitude_filter.c
  ../../framework/modules/algorithm/QuaternionEKF.c
  ../../framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion/FusionAhrs.c)
target_include_directories(attitude_filter_test PRIVATE
  ${MC02_TEST_MODULES_ALGORITHM_INCLUDES}
  ../../framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion)
target_compile_definitions(attitude_filter_test PRIVATE
  MC02_ATTITUDE_FILTER_ENABLE_BOTH_BACKENDS=1 MC02_PROFILE_COMMISSIONING_GIMBAL=1)
target_link_libraries(attitude_filter_test PRIVATE mc02_kf m)
target_compile_options(attitude_filter_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
add_test(NAME production_attitude_backends_quality_prediction_and_isolation COMMAND attitude_filter_test)
set_tests_properties(production_attitude_backends_quality_prediction_and_isolation PROPERTIES TIMEOUT 10)

add_executable(message_freshness_test message_freshness_test.c ${MC02_HOST_MESSAGE_CENTER_SOURCES})
target_include_directories(message_freshness_test BEFORE PRIVATE init_resource_fakes)
target_include_directories(message_freshness_test PRIVATE ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES})
add_test(NAME message_freshness_age_and_snapshot_consistency COMMAND message_freshness_test)
set_tests_properties(message_freshness_age_and_snapshot_consistency PROPERTIES TIMEOUT 10)
add_executable(message_center_capacity_test message_center_capacity_test.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES})
target_include_directories(message_center_capacity_test BEFORE PRIVATE init_resource_fakes)
target_include_directories(message_center_capacity_test PRIVATE ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES})
add_test(NAME production_message_center_payload_storage_capacity COMMAND message_center_capacity_test)
set_tests_properties(production_message_center_payload_storage_capacity PROPERTIES TIMEOUT 10)
add_executable(message_center_pair_test message_center_pair_test.c ${MC02_HOST_MESSAGE_CENTER_SOURCES}) # 使用生产消息中心测试成对登记。
add_executable(message_center_source_deadline_test message_center_source_deadline_test.c ${MC02_HOST_MESSAGE_CENTER_SOURCES}) # 来源和发布期限各自检查。
target_include_directories(message_center_source_deadline_test BEFORE PRIVATE init_resource_fakes) # 复用主机锁替身。
target_include_directories(message_center_source_deadline_test PRIVATE . ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES}) # 引入断言和消息接口。
add_test(NAME production_message_center_source_deadline COMMAND message_center_source_deadline_test) # 检查重复发布、边界和回绕。
target_include_directories(message_center_pair_test BEFORE PRIVATE init_resource_fakes) # 复用主机锁替身。
target_include_directories(message_center_pair_test PRIVATE . ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES}) # 引入测试断言和公共接口。
add_test(NAME production_message_center_pair_payload_capacity COMMAND message_center_pair_test payload) # 订阅负载不足。
add_test(NAME production_message_center_pair_publisher_capacity COMMAND message_center_pair_test publishers) # 发布槽不足。
if(UNIX AND NOT APPLE)
  find_package(Threads REQUIRED)
  add_executable(message_center_thread_test message_center_thread_test.c
    ${MC02_HOST_MESSAGE_CENTER_SOURCES})
  target_include_directories(message_center_thread_test BEFORE PRIVATE message_center_thread_fakes)
  target_include_directories(message_center_thread_test PRIVATE ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES})
  target_link_libraries(message_center_thread_test PRIVATE Threads::Threads)
  target_compile_options(message_center_thread_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME production_message_center_cross_thread_snapshot COMMAND message_center_thread_test)
  set_tests_properties(production_message_center_cross_thread_snapshot PROPERTIES TIMEOUT 10)

  # 对比生产复制读写与只读租约视图模型；模型只用于评估，不进入固件。
  add_executable(message_center_pointer_eval_test message_center_pointer_eval_test.c
    ../../application/topics/robot_topics.c ${MC02_HOST_MESSAGE_CENTER_SOURCES})
  target_include_directories(message_center_pointer_eval_test BEFORE PRIVATE
    message_center_thread_fakes robot_cmd_fakes)
  target_include_directories(message_center_pointer_eval_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES}
    ${MC02_TEST_APPLICATION_TOPICS_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ../../framework/contracts ${MC02_TEST_MODULES_IMU_INCLUDES}
    ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_MODULES_ALGORITHM_INCLUDES}
    ${MC02_TEST_BSP_USART_INCLUDES})
  target_compile_definitions(message_center_pointer_eval_test PRIVATE ONE_BOARD=1)
  target_compile_options(message_center_pointer_eval_test PRIVATE -Wall -Wextra -Werror
    -fno-builtin-memcpy -include ${CMAKE_CURRENT_SOURCE_DIR}/robot_cmd_fakes/main.h)
  target_link_options(message_center_pointer_eval_test PRIVATE -Wl,--wrap=memcpy)
  target_link_libraries(message_center_pointer_eval_test PRIVATE Threads::Threads m)
  add_test(NAME production_message_center_pointer_interface_evaluation
    COMMAND message_center_pointer_eval_test)
  set_tests_properties(production_message_center_pointer_interface_evaluation
    PROPERTIES TIMEOUT 10)

  add_executable(dwt_timeline_thread_test dwt_timeline_thread_test.c
    ../../framework/platform/mc02/bsp/dwt/bsp_dwt.c host_critical_model.c)
  target_include_directories(dwt_timeline_thread_test BEFORE PRIVATE dwt_thread_fakes)
  target_include_directories(dwt_timeline_thread_test PRIVATE ${MC02_TEST_BSP_DWT_INCLUDES})
  target_link_libraries(dwt_timeline_thread_test PRIVATE Threads::Threads m)
  target_compile_options(dwt_timeline_thread_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
  add_test(NAME production_dwt_timeline_atomic_snapshot COMMAND dwt_timeline_thread_test)
  set_tests_properties(production_dwt_timeline_atomic_snapshot PROPERTIES TIMEOUT 10)
endif()
add_executable(can_comm_freshness_test can_comm_freshness_test.c ../../framework/modules/communication/legacy/can_comm.c)
target_include_directories(can_comm_freshness_test BEFORE PRIVATE can_comm_fakes)
target_include_directories(can_comm_freshness_test PRIVATE ${MC02_TEST_MODULES_CAN_COMM_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES})
if(UNIX)
  target_compile_options(can_comm_freshness_test PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(can_comm_freshness_test PRIVATE -Wl,--gc-sections)
endif()
add_test(NAME can_comm_crc_and_snapshot_expiry COMMAND can_comm_freshness_test)
add_executable(can_topic_wire_test can_topic_wire_test.c ../../framework/modules/communication/can/can_topic_wire.c)
target_include_directories(can_topic_wire_test PRIVATE ${MC02_TEST_MODULES_CAN_COMM_INCLUDES})
target_link_libraries(can_topic_wire_test PRIVATE mc02_software_crc)
target_compile_options(can_topic_wire_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
add_test(NAME production_can_topic_wire COMMAND can_topic_wire_test)
set_tests_properties(production_can_topic_wire PROPERTIES TIMEOUT 10)
add_executable(can_time_sync_test can_time_sync_test.c
  ../../framework/modules/communication/can/can_time_sync.c ../../framework/modules/communication/time_sync/time_mapping.c platform_can_request_fake.c)
target_include_directories(can_time_sync_test BEFORE PRIVATE can_comm_fakes)
target_include_directories(can_time_sync_test PRIVATE ${MC02_TEST_MODULES_CAN_COMM_INCLUDES} ../../framework/modules/communication/time_sync)
target_link_libraries(can_time_sync_test PRIVATE mc02_software_crc)
target_compile_options(can_time_sync_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
add_test(NAME production_can_time_sync COMMAND can_time_sync_test)
set_tests_properties(production_can_time_sync PROPERTIES TIMEOUT 10)
add_executable(can_topic_transport_test can_topic_transport_test.c
  ../../framework/modules/communication/can/can_topic_transport.c ../../framework/modules/communication/can/can_topic_wire.c)
target_include_directories(can_topic_transport_test BEFORE PRIVATE can_comm_fakes)
target_include_directories(can_topic_transport_test PRIVATE ${MC02_TEST_MODULES_CAN_COMM_INCLUDES})
target_link_libraries(can_topic_transport_test PRIVATE mc02_software_crc)
target_compile_options(can_topic_transport_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
add_test(NAME production_can_topic_transport COMMAND can_topic_transport_test)
set_tests_properties(production_can_topic_transport PROPERTIES TIMEOUT 10)
add_executable(can_topic_bridge_test can_topic_bridge_test.c ../../framework/modules/communication/can/can_topic_bridge.c
  ../../framework/modules/communication/can/can_topic_transport.c ../../framework/modules/communication/can/can_topic_wire.c
  ../../framework/modules/communication/can/can_topic_link.c ../../framework/modules/communication/can/can_time_sync.c ../../framework/modules/communication/time_sync/time_mapping.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES} ../../application/topics/chassis_topic_codec.c platform_can_request_fake.c
  platform_can_rx_fake.c ../../framework/platform/mc02/bsp/can/platform_can_rx_stm32.c)
target_include_directories(can_topic_bridge_test BEFORE PRIVATE can_comm_fakes init_resource_fakes chassis_fakes)
target_include_directories(can_topic_bridge_test PRIVATE ${MC02_TEST_MODULES_CAN_COMM_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/modules/communication/time_sync ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_TOPICS_INCLUDES})
target_link_libraries(can_topic_bridge_test PRIVATE mc02_software_crc)
target_compile_options(can_topic_bridge_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
add_test(NAME production_can_topic_bridge COMMAND can_topic_bridge_test)
set_tests_properties(production_can_topic_bridge PROPERTIES TIMEOUT 10)
foreach(role IN ITEMS CHASSIS_BOARD GIMBAL_BOARD)
  string(TOLOWER ${role} role_name)
  set(robot_can_bridge_test_sources robot_can_bridge_test.c
    ../../application/topics/robot_can_bridge.c ../../application/topics/robot_topics.c
    ../../framework/platform/mc02/bsp/bindings/board_can_stm32.c # 用生产板级绑定验证逻辑总线到测试句柄。
    ../../framework/platform/mc02/bsp/can/platform_can_stm32.c # 使用生产逻辑总线发送适配。
    ../../framework/platform/mc02/bsp/can/platform_can_rx_stm32.c # 使用生产接收端点适配。
    ../../application/topics/chassis_topic_codec.c ${MC02_HOST_MESSAGE_CENTER_SOURCES}
    ../../framework/modules/communication/can/can_topic_link.c ../../framework/modules/communication/can/can_topic_bridge.c
    ../../framework/modules/communication/can/can_topic_transport.c ../../framework/modules/communication/can/can_topic_wire.c
    ../../framework/modules/communication/can/can_time_sync.c ../../framework/modules/communication/time_sync/time_mapping.c)
  if(role STREQUAL "CHASSIS_BOARD")
    list(APPEND robot_can_bridge_test_sources ../../framework/runtime/safety/robot_safety.c)
  endif()
  add_executable(robot_can_bridge_${role_name}_test ${robot_can_bridge_test_sources})
  target_include_directories(robot_can_bridge_${role_name}_test BEFORE PRIVATE
    can_bridge_fakes can_comm_fakes init_resource_fakes chassis_fakes bsp_recovery_fakes)
  target_include_directories(robot_can_bridge_${role_name}_test PRIVATE
    ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_TOPICS_INCLUDES} ${MC02_TEST_MODULES_CAN_COMM_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES}
    ../../framework/modules/communication/time_sync ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ../../framework/runtime/safety ${MC02_TEST_BSP_BOARD_INCLUDES})
  target_compile_definitions(robot_can_bridge_${role_name}_test PRIVATE ${role}=1 MC02_PROFILE_ROBOT=1
    MC02_CAN_BRIDGE_BOARD_TEST=1) # 板级绑定使用测试中的三条 CAN 句柄。
  target_link_libraries(robot_can_bridge_${role_name}_test PRIVATE mc02_software_crc)
  target_compile_options(robot_can_bridge_${role_name}_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
  add_test(NAME production_robot_can_bridge_${role_name} COMMAND robot_can_bridge_${role_name}_test)
  if(UNIX AND NOT APPLE)
    target_compile_definitions(robot_can_bridge_${role_name}_test PRIVATE MC02_TEST_WRAP_TIME_SYNC=1) # 对时失败注入只用于主机验证。
    target_link_options(robot_can_bridge_${role_name}_test PRIVATE -Wl,--wrap=CanTimeSyncInit) # 保留正常路径的生产对时实现。
    add_test(NAME production_robot_can_bridge_${role_name}_rollback_ok COMMAND robot_can_bridge_${role_name}_test close-success) # 普通失败正确撤销。
    add_test(NAME production_robot_can_bridge_${role_name}_rollback_fault COMMAND robot_can_bridge_${role_name}_test close-failure) # 硬件关闭失败必须上报。
    add_test(NAME production_robot_can_bridge_${role_name}_stop_ok COMMAND robot_can_bridge_${role_name}_test stop-success) # 降级后撤销端点。
    add_test(NAME production_robot_can_bridge_${role_name}_stop_fault COMMAND robot_can_bridge_${role_name}_test stop-failure) # 硬件失败也撤销软件回调。
  endif()
  set_tests_properties(production_robot_can_bridge_${role_name} PROPERTIES TIMEOUT 10)
endforeach()
add_executable(chassis_topic_codec_test chassis_topic_codec_test.c ../../application/topics/chassis_topic_codec.c)
target_include_directories(chassis_topic_codec_test BEFORE PRIVATE chassis_fakes)
target_include_directories(chassis_topic_codec_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_TOPICS_INCLUDES})
target_compile_options(chassis_topic_codec_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
add_test(NAME production_chassis_topic_codec COMMAND chassis_topic_codec_test)
set_tests_properties(production_chassis_topic_codec PROPERTIES TIMEOUT 10)
add_executable(init_resource_test init_resource_test.c
  ${MC02_HOST_DAEMON_SOURCES} ${MC02_HOST_MESSAGE_CENTER_SOURCES})
target_include_directories(init_resource_test BEFORE PRIVATE init_resource_fakes)
target_include_directories(init_resource_test PRIVATE ${MC02_TEST_BSP_DWT_INCLUDES} ../../framework/runtime/monitoring
  ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/modules/alarm)
if(UNIX AND NOT APPLE)
  target_compile_options(init_resource_test PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(init_resource_test PRIVATE -Wl,--gc-sections
    -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=free)
endif()
add_test(NAME production_init_resource_failures COMMAND init_resource_test)
add_executable(iic_registration_test iic_registration_test.c
  ../../framework/platform/mc02/bsp/i2c/bsp_iic.c ../../framework/modules/sensors/tfmini_plus/tfminiplus.c
  ../../framework/modules/sensors/ist8310/ist8310.c)
target_include_directories(iic_registration_test BEFORE PRIVATE iic_registration_fakes)
target_include_directories(iic_registration_test PRIVATE ../../framework/platform/mc02/bsp/i2c ${MC02_TEST_BSP_DWT_INCLUDES}
  ../../framework/modules/sensors/tfmini_plus ../../framework/modules/sensors/ist8310)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(iic_registration_test PRIVATE -ffunction-sections -fdata-sections
    -fno-builtin-malloc -fno-builtin-calloc -fno-builtin-free)
endif()
if(CMAKE_C_COMPILER_ID STREQUAL "GNU" OR
   (CMAKE_C_COMPILER_ID MATCHES "Clang" AND NOT APPLE))
  target_link_options(iic_registration_test PRIVATE -Wl,--gc-sections
    -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=free)
endif()
add_test(NAME production_iic_registration_contract COMMAND iic_registration_test register)
add_test(NAME production_iic_registration_ten_bit COMMAND iic_registration_test ten-bit)
add_test(NAME production_iic_registration_capacity COMMAND iic_registration_test capacity)
add_test(NAME production_iic_callers_handle_registration_failure COMMAND iic_registration_test callers)
add_test(NAME production_tfmini_fixed_frame_bounds COMMAND iic_registration_test tfmini-frame)
set_tests_properties(production_iic_registration_contract production_iic_registration_ten_bit
  production_iic_registration_capacity
  production_iic_callers_handle_registration_failure production_tfmini_fixed_frame_bounds
  PROPERTIES TIMEOUT 10)
add_executable(init_diagnostic_test init_diagnostic_test.c ../../framework/runtime/startup/init_diagnostic.c)
target_include_directories(init_diagnostic_test BEFORE PRIVATE init_diagnostic_fakes)
target_include_directories(init_diagnostic_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
add_test(NAME production_init_diagnostic_preserves_first_failure COMMAND init_diagnostic_test first-failure)
add_test(NAME production_init_diagnostic_event_ring COMMAND init_diagnostic_test history)
set_tests_properties(production_init_diagnostic_preserves_first_failure
  production_init_diagnostic_event_ring PROPERTIES TIMEOUT 10)
# 旧分配器测试替换为调用者工作区、无分配及失败原值测试。
add_executable(kalman_filter_init_test kalman_filter_init_test.c)
target_link_libraries(kalman_filter_init_test PRIVATE mc02_kf)
add_test(NAME production_kalman_workspace_and_results COMMAND kalman_filter_init_test)
# 单个用例超过 10 秒就判失败，与上面各条保持一致；不写这条会落到默认的 1500 秒，
# 用例卡住时整轮 ctest 要白等 25 分钟才报错。
set_tests_properties(production_kalman_workspace_and_results PROPERTIES TIMEOUT 10)
add_executable(dsp_numeric_test dsp_numeric_test.c)
target_link_libraries(dsp_numeric_test PRIVATE mc02_kf)
add_test(NAME production_dsp_matrix_and_trigonometry COMMAND dsp_numeric_test)
set_tests_properties(production_dsp_matrix_and_trigonometry PROPERTIES TIMEOUT 10)
# 姿态任务只接触样本、时间、同步和数值公共头，不继承硬件替身目录。
add_library(mc02_ins_portable OBJECT ../../framework/modules/imu/ins_task.c)
target_include_directories(mc02_ins_portable PRIVATE ${MC02_TEST_MODULES_IMU_INCLUDES} ../../framework/modules/sensors/bmi088 ${MC02_TEST_MODULES_ALGORITHM_INCLUDES}
  ../../framework/runtime/monitoring ../../framework/runtime/safety ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_DWT_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES})
target_compile_options(mc02_ins_portable PRIVATE -Wall -Wextra -Werror)
# 两种温控编译配置都只提供框架和算法头，不提供芯片或 RTOS 头。
foreach(heater_enabled IN ITEMS 0 1)
  add_library(mc02_heater_portable_${heater_enabled} OBJECT ../../framework/modules/imu/imu_heater.c)
  target_include_directories(mc02_heater_portable_${heater_enabled} PRIVATE ${MC02_TEST_MODULES_IMU_INCLUDES} ../../framework/modules/sensors/bmi088
    ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES})
  target_compile_definitions(mc02_heater_portable_${heater_enabled} PRIVATE MC02_HEATER_ENABLED=${heater_enabled})
  target_compile_options(mc02_heater_portable_${heater_enabled} PRIVATE -Wall -Wextra -Werror)
endforeach()
add_executable(ins_filter_test ins_filter_test.c ../../framework/modules/imu/ins_task.c
  ../../application/vision/ins_telemetry.c ${MC02_HOST_SENTINEL_CONFIG_DIR}/imu_mount.c
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c # 使用测试的任务锁和模拟毫秒时钟。
  ../../framework/platform/mc02/bsp/bindings/ins_sensor_mc02.c # 用板级适配器连接传感器替身。
  ../../framework/platform/mc02/bsp/bindings/board_spi_stm32.c ../../framework/platform/mc02/bsp/bindings/board_gpio_stm32.c # 使用真实资源映射。
  ../../framework/platform/mc02/bsp/adapters/platform_probe_stm32.c # 用同一短时探针后端连接测试时钟。
  ../../framework/modules/algorithm/attitude_filter.c ../../framework/modules/algorithm/QuaternionEKF.c
  ../../framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion/FusionAhrs.c)
target_include_directories(ins_filter_test BEFORE PRIVATE ins_filter_fakes)
target_include_directories(ins_filter_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ../../framework/modules/sensors/bmi088
  ../../framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_DWT_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_definitions(ins_filter_test PRIVATE MC02_VISION_PROTOCOL_V2=1
  MC02_ATTITUDE_FILTER_ENABLE_BOTH_BACKENDS=1 MC02_IMU_BACKEND_FUSION=0)
target_link_libraries(ins_filter_test PRIVATE mc02_kf mc02_numeric)
# 使用同一生产姿态路径，模拟车型计划中辅助温控已失败。
get_target_property(ins_filter_sources ins_filter_test SOURCES)
add_executable(ins_heater_degraded_test ${ins_filter_sources})
target_include_directories(ins_heater_degraded_test BEFORE PRIVATE ins_heater_degraded_fakes ins_filter_fakes)
target_include_directories(ins_heater_degraded_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ../../framework/modules/sensors/bmi088
  ../../framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_DWT_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_definitions(ins_heater_degraded_test PRIVATE MC02_CONFIG_GENERATED=1 INS_TEST_HEATER_DEGRADED=1
  MC02_VISION_PROTOCOL_V2=1 MC02_ATTITUDE_FILTER_ENABLE_BOTH_BACKENDS=1 MC02_IMU_BACKEND_FUSION=0)
target_link_libraries(ins_heater_degraded_test PRIVATE mc02_kf mc02_numeric)
add_test(NAME production_ins_auxiliary_heater_degraded COMMAND ins_heater_degraded_test)
set_tests_properties(production_ins_auxiliary_heater_degraded PROPERTIES TIMEOUT 10)
add_test(NAME production_ins_filter_validity_and_recovery COMMAND ins_filter_test)
add_test(NAME production_ins_bmi088_registration_failure COMMAND ins_filter_test --bmi-registration-failure)
add_test(NAME production_ins_unconfigured_sensor COMMAND ins_filter_test --unconfigured)
add_test(NAME production_ins_numeric_init_failure COMMAND ins_filter_test --math-failure)
foreach(direction IN ITEMS tilt inverted zero short)
  add_test(NAME production_ins_numeric_initial_${direction} COMMAND ins_filter_test --initial-${direction})
  set_tests_properties(production_ins_numeric_initial_${direction} PROPERTIES TIMEOUT 10)
endforeach()
set_tests_properties(production_ins_numeric_init_failure PROPERTIES TIMEOUT 10)
add_executable(ins_filter_fusion_test ins_filter_test.c ../../framework/modules/imu/ins_task.c
  ../../application/vision/ins_telemetry.c ${MC02_HOST_SENTINEL_CONFIG_DIR}/imu_mount.c
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c # 与 EKF 测试使用相同的平台同步入口。
  ../../framework/platform/mc02/bsp/bindings/ins_sensor_mc02.c # 同时验证板级传感器适配。
  ../../framework/platform/mc02/bsp/bindings/board_spi_stm32.c ../../framework/platform/mc02/bsp/bindings/board_gpio_stm32.c # 验证相同板级绑定。
  ../../framework/platform/mc02/bsp/adapters/platform_probe_stm32.c # 保留测试原有的耗时探针替身。
  ../../framework/modules/algorithm/attitude_filter.c ../../framework/modules/algorithm/QuaternionEKF.c
  ../../framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion/FusionAhrs.c)
target_include_directories(ins_filter_fusion_test BEFORE PRIVATE ins_filter_fakes)
target_include_directories(ins_filter_fusion_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ../../framework/modules/sensors/bmi088
  ../../framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_DWT_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_definitions(ins_filter_fusion_test PRIVATE MC02_VISION_PROTOCOL_V2=1
  MC02_ATTITUDE_FILTER_ENABLE_BOTH_BACKENDS=1 MC02_IMU_BACKEND_FUSION=1)
target_link_libraries(ins_filter_fusion_test PRIVATE mc02_kf mc02_numeric)
add_test(NAME production_ins_fusion_backend_validity_and_recovery COMMAND ins_filter_fusion_test)
add_test(NAME production_ins_fusion_backend_bmi088_registration_failure
  COMMAND ins_filter_fusion_test --bmi-registration-failure)
add_test(NAME production_ins_fusion_unconfigured_sensor COMMAND ins_filter_fusion_test --unconfigured)
add_test(NAME production_ins_fusion_backend_numeric_init_failure COMMAND ins_filter_fusion_test --math-failure)
foreach(direction IN ITEMS tilt inverted zero short)
  add_test(NAME production_ins_fusion_backend_initial_${direction} COMMAND ins_filter_fusion_test --initial-${direction})
  set_tests_properties(production_ins_fusion_backend_initial_${direction} PROPERTIES TIMEOUT 10)
endforeach()
set_tests_properties(production_ins_fusion_backend_validity_and_recovery
  production_ins_fusion_backend_numeric_init_failure PROPERTIES TIMEOUT 10)
if(UNIX AND NOT APPLE)
  find_package(Threads REQUIRED)
  target_compile_definitions(ins_filter_test PRIVATE INS_TEST_INIT_WRAP=1 INS_TEST_RESOURCE_WRAP=1)
  target_link_options(ins_filter_test PRIVATE -Wl,--wrap=AttitudeFilterInit
    -Wl,--wrap=BoardSpiResolve -Wl,--wrap=BoardGpioResolve)
  foreach(resource IN ITEMS spi gyro accel)
    add_test(NAME production_ins_missing_${resource} COMMAND ins_filter_test --missing-${resource})
    set_tests_properties(production_ins_missing_${resource} PROPERTIES TIMEOUT 10)
  endforeach()
  add_test(NAME production_ins_filter_init_failure COMMAND ins_filter_test --init-failure)
  target_compile_definitions(ins_filter_fusion_test PRIVATE INS_TEST_INIT_WRAP=1)
  target_link_options(ins_filter_fusion_test PRIVATE -Wl,--wrap=AttitudeFilterInit)
  add_test(NAME production_ins_fusion_backend_init_failure COMMAND ins_filter_fusion_test --init-failure)
  add_executable(kf_matrix_failure_test kf_matrix_failure_test.c)
  target_link_libraries(kf_matrix_failure_test PRIVATE mc02_kf)
  # 故障注入测试直接包装 CMSIS 符号；仅该测试显式使用后端头文件与可移植宏。
  target_include_directories(kf_matrix_failure_test PRIVATE ${MC02_DSP_ROOT}/Include)
  target_compile_definitions(kf_matrix_failure_test PRIVATE __GNUC_PYTHON__)
  target_link_options(kf_matrix_failure_test PRIVATE -Wl,--wrap=arm_mat_mult_f32
    -Wl,--wrap=arm_mat_add_f32 -Wl,--wrap=arm_mat_sub_f32
    -Wl,--wrap=arm_mat_trans_f32 -Wl,--wrap=arm_mat_inverse_f32)
  add_test(NAME production_kf_matrix_failure_atomicity COMMAND kf_matrix_failure_test)
  target_link_libraries(kalman_filter_init_test PRIVATE Threads::Threads)
  target_compile_definitions(kalman_filter_init_test PRIVATE KF_TEST_THREADS=1 KF_TEST_ALLOC_WRAP=1)
  target_link_options(kalman_filter_init_test PRIVATE -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=free)
endif()
add_executable(robot_safety_test robot_safety_test.c ../../framework/runtime/safety/robot_safety.c)
add_executable(robot_safety_control_test robot_safety_control_test.c ../../framework/runtime/safety/robot_safety.c)
target_include_directories(robot_safety_control_test BEFORE PRIVATE robot_cmd_fakes)
target_include_directories(robot_safety_control_test PRIVATE ../../framework/runtime/safety)
target_compile_options(robot_safety_control_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_safety_control_manager COMMAND robot_safety_control_test)
set_tests_properties(production_safety_control_manager PROPERTIES TIMEOUT 10)
target_include_directories(robot_safety_test BEFORE PRIVATE robot_cmd_fakes)
target_include_directories(robot_safety_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES}
  ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ../../framework/runtime/safety ${MC02_TEST_BSP_USART_INCLUDES})
add_test(NAME production_safety_reported_faults COMMAND robot_safety_test)
add_test(NAME production_safety_immediate_inhibit COMMAND robot_safety_test immediate)
add_test(NAME production_safety_fault_recovery_priority COMMAND robot_safety_test recovery)
add_test(NAME production_safety_init_failure_sticky COMMAND robot_safety_test init-failure)
add_test(NAME production_safety_reset_recovery_lockout COMMAND robot_safety_test reset-lockout)
add_executable(robot_safety_chassis_test robot_safety_chassis_test.c ../../framework/runtime/safety/robot_safety.c)
target_include_directories(robot_safety_chassis_test BEFORE PRIVATE robot_cmd_fakes)
target_include_directories(robot_safety_chassis_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES}
  ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ../../framework/runtime/safety ${MC02_TEST_BSP_USART_INCLUDES})
target_compile_definitions(robot_safety_chassis_test PRIVATE CHASSIS_BOARD=1)
add_test(NAME production_safety_chassis_remote_permit COMMAND robot_safety_chassis_test)
if(UNIX AND NOT APPLE)
  find_package(Threads REQUIRED)
  add_executable(robot_safety_thread_test robot_safety_test.c
    ../../framework/runtime/safety/robot_safety.c host_critical_model.c)
  target_include_directories(robot_safety_thread_test BEFORE PRIVATE remote_fakes robot_cmd_fakes)
  target_include_directories(robot_safety_thread_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES}
    ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ../../framework/runtime/safety ${MC02_TEST_BSP_USART_INCLUDES})
  target_compile_definitions(robot_safety_thread_test PRIVATE MC02_THREAD_CRITICAL=1 MC02_THREAD_TEST=1)
  target_link_libraries(robot_safety_thread_test PRIVATE Threads::Threads)
  add_test(NAME production_safety_concurrent_snapshot COMMAND robot_safety_thread_test threads)
  add_test(NAME production_safety_irq_restore COMMAND robot_safety_thread_test irq-restore)
  set_tests_properties(production_safety_concurrent_snapshot PROPERTIES TIMEOUT 10)
endif()
add_executable(remote_control_test remote_control_test.c ../../framework/platform/mc02/bsp/usart/bsp_usart.c
  ../../framework/modules/remote/remote_safety.c
  ../../framework/modules/input/std_cmd.c ../../framework/modules/input/std_cmd_remote.c # 联合真实遥控接收与人工转换。
  ../../framework/runtime/safety/can_recovery.c # 联合真实遥控来源验证恢复屏障。
  ${MC02_HOST_REMOTE_SOURCES} ${MC02_HOST_DAEMON_SOURCES} ../../framework/runtime/safety/robot_safety.c)
target_include_directories(remote_control_test BEFORE PRIVATE remote_fakes robot_cmd_fakes)
target_include_directories(remote_control_test PRIVATE ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_MODULES_REMOTE_INCLUDES} ../../framework/modules/input
  ../../framework/runtime/monitoring ../../framework/runtime/safety ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_APPLICATION_INCLUDES})
target_compile_definitions(remote_control_test PRIVATE MC02_STD_CMD_ADAPTER_TEST=1) # 启用真实来源与转换联测。
target_compile_definitions(remote_control_test PRIVATE MC02_REMOTE_CAPTURE_RESET_ESTOP=1) # 记录安全模块提交的跨复位标志。
add_test(NAME production_remote_startup_offline COMMAND remote_control_test)
add_test(NAME production_remote_snapshot_source_metadata COMMAND remote_control_test snapshot-metadata) # 验证数据和原始时间一致交付。
add_test(NAME production_remote_source_selection_generation COMMAND remote_control_test source-epoch) # 短暂切换和重连必须留下代次。
add_test(NAME production_remote_revokes_manual_permit COMMAND remote_control_test manual-permit-revoke) # 不运行命令任务也能撤销切档和键鼠失效前的人工目标。
add_test(NAME production_remote_formal_autonomous_offline COMMAND remote_control_test formal-autonomous-offline) # 真实离线回调不能绕过模式规则。
add_test(NAME production_remote_formal_autonomous_gap COMMAND remote_control_test formal-autonomous-gap) # 延迟派发时仍区分正式自主资格。
set_tests_properties(production_remote_snapshot_source_metadata PROPERTIES TIMEOUT 10)
set_tests_properties(production_remote_formal_autonomous_offline PROPERTIES TIMEOUT 10)
add_test(NAME production_remote_complete_frame COMMAND remote_control_test length)
add_test(NAME production_remote_fields_and_lease COMMAND remote_control_test fields)
add_test(NAME production_remote_queue_and_key_history COMMAND remote_control_test queue-keys)
add_test(NAME production_remote_shared_gestures COMMAND remote_control_test gestures)
add_test(NAME production_remote_gesture_right_switch_edge COMMAND remote_control_test gesture-right-edge) # 右开关短暂移开要重置保持时间。
set_tests_properties(production_remote_gesture_right_switch_edge PROPERTIES TIMEOUT 10)
add_test(NAME production_remote_estop_dial_overrides_gesture COMMAND remote_control_test estop-dial-priority) # 持续触发急停时禁止开始解除手势。
set_tests_properties(production_remote_estop_dial_overrides_gesture PROPERTIES TIMEOUT 10)
add_test(NAME production_remote_estop_single_frame COMMAND remote_control_test estop-single-frame) # 未经命令任务读取的一帧急停仍须锁存。
set_tests_properties(production_remote_estop_single_frame PROPERTIES TIMEOUT 10)
add_test(NAME production_remote_keyboard_ad_mapping COMMAND remote_control_test keyboard-map)
add_test(NAME production_remote_mouse_z_wire_bits COMMAND remote_control_test mouse-z)
add_test(NAME production_pc_zero_heartbeat_denied COMMAND remote_control_test pc-startup)
add_test(NAME production_pc_released_handshake COMMAND remote_control_test pc-handshake)
add_test(NAME production_pc_lease_age_zero COMMAND remote_control_test pc-age-zero)
add_test(NAME production_pc_lease_age_tick_wrap COMMAND remote_control_test pc-age-wrap)
set_tests_properties(production_pc_lease_age_zero production_pc_lease_age_tick_wrap
  PROPERTIES TIMEOUT 10)
add_test(NAME production_pc_sequence_and_invalid_frames COMMAND remote_control_test pc-boundaries)
if(UNIX AND NOT APPLE)
  add_executable(remote_control_thread_test remote_control_test.c ../../framework/platform/mc02/bsp/usart/bsp_usart.c
    ../../framework/modules/remote/remote_safety.c ${MC02_HOST_REMOTE_SOURCES}
    ${MC02_HOST_DAEMON_SOURCES} ../../framework/runtime/safety/robot_safety.c
    ../../framework/runtime/safety/can_recovery.c host_critical_model.c)
  target_include_directories(remote_control_thread_test BEFORE PRIVATE remote_fakes robot_cmd_fakes)
  target_include_directories(remote_control_thread_test PRIVATE ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_MODULES_REMOTE_INCLUDES}
    ../../framework/runtime/monitoring ../../framework/runtime/safety ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES}
    ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_APPLICATION_INCLUDES})
  target_compile_definitions(remote_control_thread_test PRIVATE
    MC02_THREAD_CRITICAL=1 MC02_REMOTE_THREAD_TEST=1)
  target_link_libraries(remote_control_thread_test PRIVATE Threads::Threads)
  add_test(NAME production_remote_concurrent_snapshot COMMAND remote_control_thread_test threads)
  set_tests_properties(production_remote_concurrent_snapshot PROPERTIES TIMEOUT 10)
endif()
add_executable(usart_snapshot_test usart_snapshot_test.c ../../framework/platform/mc02/bsp/usart/bsp_usart.c)
target_compile_definitions(usart_snapshot_test PRIVATE MC02_UART_IRQ_TEST=1)
target_include_directories(usart_snapshot_test BEFORE PRIVATE remote_fakes)
target_include_directories(usart_snapshot_test PRIVATE ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES})
if(UNIX AND NOT APPLE)
  target_link_options(usart_snapshot_test PRIVATE -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=free)
endif()
add_test(NAME production_uart_immutable_dispatch COMMAND usart_snapshot_test)
add_test(NAME production_uart_registration_irq_state COMMAND usart_snapshot_test registration-irq)
add_test(NAME production_uart_start_retry COMMAND usart_snapshot_test start-retry) # 遗留接收忙时停止一次后重试成功。
set_tests_properties(production_uart_immutable_dispatch PROPERTIES TIMEOUT 10)
add_executable(remote_bench_test remote_control_test.c ../../framework/platform/mc02/bsp/usart/bsp_usart.c
  ${MC02_HOST_REMOTE_SOURCES} ../../framework/modules/remote/remote_safety.c
  ../../application/diagnostics/bench/remote_bench.c ${MC02_HOST_DAEMON_SOURCES} ../../framework/runtime/safety/robot_safety.c
  ../../framework/runtime/safety/can_recovery.c)
target_include_directories(remote_bench_test BEFORE PRIVATE remote_fakes robot_cmd_fakes)
target_include_directories(remote_bench_test PRIVATE ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_MODULES_REMOTE_INCLUDES}
  ../../framework/runtime/monitoring ../../framework/runtime/safety ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_APPLICATION_INCLUDES})
target_compile_definitions(remote_bench_test PRIVATE MC02_PROFILE_BENCH_SAFE=1 MC02_BENCH_RC_DIAGNOSTICS=1)
add_test(NAME production_remote_bench_never_ready COMMAND remote_bench_test)
add_executable(remote_command_integration_test remote_command_integration_test.c
  ../../framework/platform/mc02/bsp/usart/bsp_usart.c ${MC02_HOST_REMOTE_SOURCES} ../../framework/modules/remote/remote_safety.c
  ${MC02_HOST_DAEMON_SOURCES} ../../framework/runtime/safety/robot_safety.c ../../application/cmd/robot_cmd.c
  ../../application/topics/robot_topics.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES} ../../application/vision/vision_control.c)
target_include_directories(remote_command_integration_test BEFORE PRIVATE remote_fakes robot_cmd_fakes)
target_include_directories(remote_command_integration_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CMD_INCLUDES}
  ../../framework/contracts
  ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ${MC02_TEST_MODULES_REMOTE_INCLUDES} ../../framework/runtime/monitoring ../../framework/runtime/safety ${MC02_TEST_BSP_USART_INCLUDES}
  ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES})
if(UNIX)
  target_link_libraries(remote_command_integration_test PRIVATE m)
endif()
add_test(NAME production_remote_to_command_safety COMMAND remote_command_integration_test)
add_test(NAME production_pc_command_expiry_and_remote_handoff COMMAND remote_command_integration_test pc-command)
add_test(NAME production_pc_mouse_burst_and_overflow COMMAND remote_command_integration_test pc-mouse-burst) # 多帧位移有界交付与溢出处理。
add_test(NAME production_pc_mouse_event_boundaries COMMAND remote_command_integration_test pc-mouse-boundary) # 快照交错、过期与切档清理。
add_test(NAME production_pc_mouse_publish_expiry COMMAND remote_command_integration_test pc-mouse-publish-expiry) # 发布前过期不得在下一周期复用。
add_executable(pc_vision_integration_test remote_command_integration_test.c
  ../../framework/platform/mc02/bsp/usart/bsp_usart.c ${MC02_HOST_REMOTE_SOURCES} ../../framework/modules/remote/remote_safety.c
  ${MC02_HOST_DAEMON_SOURCES} ../../framework/runtime/safety/robot_safety.c ../../application/cmd/robot_cmd.c
  ../../application/topics/robot_topics.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES} ../../application/vision/vision_control.c)
target_include_directories(pc_vision_integration_test BEFORE PRIVATE remote_fakes robot_cmd_fakes)
target_include_directories(pc_vision_integration_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CMD_INCLUDES}
  ../../framework/contracts ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ${MC02_TEST_MODULES_REMOTE_INCLUDES} ../../framework/runtime/monitoring ../../framework/runtime/safety
  ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES})
target_compile_definitions(pc_vision_integration_test PRIVATE VISION_LIMITS_CONFIGURED=1
  VISION_YAW_CONSTRAINT=VISION_YAW_BOUNDED VISION_YAW_MIN_DEG=-180.0f VISION_YAW_MAX_DEG=180.0f
  PITCH_MIN_ANGLE=-20.0f PITCH_MAX_ANGLE=30.0f VISION_PITCH_ZERO_OFFSET_DEG=5.0f)
if(UNIX)
  target_link_libraries(pc_vision_integration_test PRIVATE m)
endif()
add_test(NAME production_pc_expiry_preserves_vision COMMAND pc_vision_integration_test pc-vision)
add_executable(vision_limits_test vision_limits_test.c ../../application/vision/vision_control.c)
target_include_directories(vision_limits_test PRIVATE ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES})
if(UNIX)
  target_link_libraries(vision_limits_test PRIVATE m)
endif()
add_test(NAME vision_mechanical_limits_and_conversion COMMAND vision_limits_test)
add_executable(chassis_motion_test chassis_motion_test.c ../../application/chassis/chassis_motion.c
    ../../framework/modules/kinematics/chassis_kinematics.c ../../framework/modules/kinematics/mecanum.c ../../framework/modules/kinematics/omni.c)
target_include_directories(chassis_motion_test BEFORE PRIVATE chassis_fakes)
target_include_directories(chassis_motion_test PRIVATE ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES})
target_link_libraries(chassis_motion_test PRIVATE mc02_dsp_host)
if(UNIX)
  target_link_libraries(chassis_motion_test PRIVATE m)
endif()
add_test(NAME production_chassis_motion_limits COMMAND chassis_motion_test)
foreach(chassis_limits_profile IN ITEMS configured unconfigured)
  set(target chassis_task_${chassis_limits_profile}_test)
  add_executable(${target} chassis_task_test.c
    ../../application/chassis/chassis.c ../../framework/platform/mc02/bsp/adapters/chassis_supercap_legacy.c ../../application/chassis/chassis_motion.c
    ../../framework/modules/kinematics/chassis_kinematics.c ../../framework/modules/kinematics/mecanum.c ../../framework/modules/kinematics/omni.c
    ../../application/topics/robot_topics.c
    ${MC02_HOST_MESSAGE_CENTER_SOURCES})
  target_include_directories(${target} BEFORE PRIVATE chassis_fakes)
  target_include_directories(${target} PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES}
    ../../framework/contracts ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
  target_link_libraries(${target} PRIVATE mc02_dsp_host)
  if(UNIX)
    target_link_libraries(${target} PRIVATE m)
  endif()
  if(chassis_limits_profile STREQUAL "configured")
    target_include_directories(${target} PRIVATE
      ${MC02_TEST_MODULES_REFEREE_INCLUDES} # 使用生产裁判读口声明测试 V2 底盘。
      ${MC02_TEST_BSP_USART_INCLUDES}) # 裁判公共声明引用 UART 发送状态。
    target_compile_definitions(${target} PRIVATE CHASSIS_TASK_EXPECT_CONFIGURED=1
      CHASSIS_TEST_TRACK_CRITICAL=1 # 记录派发任务是否可能在轮组操作期间插入。
      MC02_VISION_PROTOCOL_V2=1 # 同一目标回归方向和裁判两种依赖。
      CHASSIS_MOTION_LIMITS_CONFIGURED=1 CHASSIS_MAX_WZ_DEG_S=10.0f
      CHASSIS_ROTATE_WZ_DEG_S=8.0f CHASSIS_MAX_MOTOR_SPEED_DEG_S=10000.0f)
  else()
    target_compile_definitions(${target} PRIVATE CHASSIS_TASK_EXPECT_CONFIGURED=0)
  endif()
  target_compile_options(${target} PRIVATE -ffunction-sections -fdata-sections)
  if(UNIX)
    target_link_options(${target} PRIVATE -Wl,--gc-sections)
  endif()
  add_test(NAME production_chassis_task_${chassis_limits_profile} COMMAND ${target})
endforeach()
add_test(NAME production_chassis_direction_revocation COMMAND chassis_task_configured_test direction-revocation) # 旧方向撤销后不能通过新反馈恢复运动命令。
add_test(NAME production_chassis_single_wheel_group_commit COMMAND chassis_task_configured_test wheel-group-commit) # 提交和撤销都不能暴露部分轮速。
add_test(NAME production_chassis_power_revocation COMMAND chassis_task_configured_test power-revocation) # 新供电区间不能恢复旧导航目标。
add_test(NAME production_chassis_mecanum_velocity_feedback COMMAND chassis_task_configured_test mecanum-velocity) # 用各方向的已知轮速校验旧轮序和正负号。
add_test(NAME production_chassis_omni_velocity_feedback COMMAND chassis_task_configured_test velocity)
# 验证轮速里程计按新样本积分，断流后开始新的本地坐标段。
add_test(NAME production_chassis_omni_odometry COMMAND chassis_task_configured_test odometry)
add_test(NAME production_chassis_omni_odometry_batch COMMAND chassis_task_configured_test odometry-batch) # 分别注入四轮异步更新。
add_executable(chassis_dual_topic_test chassis_task_test.c
  ../../application/chassis/chassis.c ../../framework/platform/mc02/bsp/adapters/chassis_supercap_legacy.c ../../application/chassis/chassis_motion.c
    ../../framework/modules/kinematics/chassis_kinematics.c ../../framework/modules/kinematics/mecanum.c ../../framework/modules/kinematics/omni.c
  ../../application/topics/robot_topics.c ${MC02_HOST_MESSAGE_CENTER_SOURCES}
  ../../framework/runtime/safety/robot_safety.c)
target_include_directories(chassis_dual_topic_test BEFORE PRIVATE chassis_fakes bsp_recovery_fakes)
target_include_directories(chassis_dual_topic_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES}
  ../../framework/contracts ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES}
  ../../framework/runtime/safety ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_definitions(chassis_dual_topic_test PRIVATE CHASSIS_BOARD=1 CHASSIS_TASK_EXPECT_CONFIGURED=1
  CHASSIS_MOTION_LIMITS_CONFIGURED=1 CHASSIS_MAX_WZ_DEG_S=10.0f
  CHASSIS_ROTATE_WZ_DEG_S=8.0f CHASSIS_MAX_MOTOR_SPEED_DEG_S=10000.0f)
target_link_libraries(chassis_dual_topic_test PRIVATE mc02_dsp_host m)
add_test(NAME production_chassis_dual_topic_invalidation COMMAND chassis_dual_topic_test)
set_tests_properties(production_chassis_dual_topic_invalidation PROPERTIES TIMEOUT 10)
add_executable(chassis_bridge_integration_test chassis_task_test.c
  ../../application/chassis/chassis.c ../../framework/platform/mc02/bsp/adapters/chassis_supercap_legacy.c ../../application/chassis/chassis_motion.c
    ../../framework/modules/kinematics/chassis_kinematics.c ../../framework/modules/kinematics/mecanum.c ../../framework/modules/kinematics/omni.c
  ../../application/topics/robot_topics.c ../../application/topics/chassis_topic_codec.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES} ../../framework/modules/communication/can/can_topic_link.c
  ../../framework/modules/communication/can/can_topic_bridge.c ../../framework/modules/communication/can/can_topic_transport.c
  ../../framework/modules/communication/can/can_topic_wire.c ../../framework/modules/communication/can/can_time_sync.c
  ../../framework/modules/communication/time_sync/time_mapping.c ../../framework/runtime/safety/robot_safety.c platform_can_request_fake.c
  platform_can_rx_fake.c ../../framework/platform/mc02/bsp/can/platform_can_rx_stm32.c)
target_include_directories(chassis_bridge_integration_test BEFORE PRIVATE chassis_fakes can_comm_fakes bsp_recovery_fakes)
target_include_directories(chassis_bridge_integration_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES}
  ${MC02_TEST_APPLICATION_TOPICS_INCLUDES} ../../framework/contracts ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES}
  ${MC02_TEST_MODULES_CAN_COMM_INCLUDES} ../../framework/modules/communication/time_sync ../../framework/runtime/safety ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_definitions(chassis_bridge_integration_test PRIVATE CHASSIS_BOARD=1 CHASSIS_BRIDGE_INTEGRATION=1
  CHASSIS_TASK_EXPECT_CONFIGURED=1 CHASSIS_MOTION_LIMITS_CONFIGURED=1 CHASSIS_MAX_WZ_DEG_S=10.0f
  CHASSIS_ROTATE_WZ_DEG_S=8.0f CHASSIS_MAX_MOTOR_SPEED_DEG_S=10000.0f)
target_link_libraries(chassis_bridge_integration_test PRIVATE mc02_software_crc mc02_dsp_host)
if(UNIX)
  target_link_libraries(chassis_bridge_integration_test PRIVATE m)
endif()
add_test(NAME production_chassis_bridge_expiry_recovery COMMAND chassis_bridge_integration_test)
set_tests_properties(production_chassis_bridge_expiry_recovery PROPERTIES TIMEOUT 10)
foreach(scenario cap-failure motor-failure)
  add_test(NAME production_chassis_init_${scenario} COMMAND chassis_task_configured_test ${scenario})
  set_tests_properties(production_chassis_init_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
# 普通供电功率限制尚未完成，正式配置保留电容失效时的底盘启动检查。
add_executable(chassis_generated_cap_test chassis_task_test.c
  ../../application/chassis/chassis.c ../../framework/platform/mc02/bsp/adapters/chassis_supercap_legacy.c ../../application/chassis/chassis_motion.c
  ../../framework/modules/kinematics/chassis_kinematics.c ../../framework/modules/kinematics/mecanum.c
  ../../framework/modules/kinematics/omni.c ../../application/topics/robot_topics.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES})
target_include_directories(chassis_generated_cap_test BEFORE PRIVATE chassis_fakes chassis_generated_fakes)
target_include_directories(chassis_generated_cap_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES}
  ../../framework/contracts ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_definitions(chassis_generated_cap_test PRIVATE MC02_CONFIG_GENERATED=1 ONE_BOARD=1
  CHASSIS_TASK_EXPECT_CONFIGURED=1 CHASSIS_MOTION_LIMITS_CONFIGURED=1
  CHASSIS_MAX_WZ_DEG_S=10.0f CHASSIS_ROTATE_WZ_DEG_S=8.0f CHASSIS_MAX_MOTOR_SPEED_DEG_S=10000.0f)
target_link_libraries(chassis_generated_cap_test PRIVATE mc02_dsp_host m)
add_test(NAME production_chassis_cap_missing_fail_closed COMMAND chassis_generated_cap_test cap-failure)
foreach(index IN ITEMS 1 2 3 4)
  add_test(NAME production_chassis_startup_motor_failure_${index} COMMAND chassis_generated_cap_test motor-at-${index}) # 逐轮注入注册失败。
endforeach()
add_test(NAME production_chassis_startup_rollback_failure COMMAND chassis_generated_cap_test rollback-failure) # 检查回退故障上报。
if(UNIX AND NOT APPLE)
  target_compile_definitions(chassis_generated_cap_test PRIVATE MC02_TEST_WRAP_CHASSIS_PAIR=1) # 允许注入话题申请错误。
  target_link_options(chassis_generated_cap_test PRIVATE -Wl,--wrap=MessageEndpointPairRegister) # 正常调用仍使用生产消息中心。
  add_test(NAME production_chassis_startup_topic_failure COMMAND chassis_generated_cap_test topic-failure) # 检查电机和电容整体回退。
  add_test(NAME production_chassis_startup_cap_rollback_failure COMMAND chassis_generated_cap_test cap-rollback-failure) # 回退失败时仍尽力撤销轮电机。
endif()
set_tests_properties(production_chassis_cap_missing_fail_closed PROPERTIES TIMEOUT 10)
add_executable(robot_cmd_task_test robot_cmd_task_test.c ../../application/cmd/robot_cmd.c
  ../../framework/modules/remote/remote_safety.c
  ../../application/topics/robot_topics.c
  ../../framework/runtime/safety/robot_safety.c ${MC02_HOST_MESSAGE_CENTER_SOURCES}
  ../../application/vision/vision_control.c)
add_executable(robot_cmd_generated_manual_test robot_cmd_task_test.c ../../application/cmd/robot_cmd.c
  ../../application/cmd/robot_manual_motion.c ../../framework/modules/input/std_cmd.c
  ../../framework/modules/input/std_cmd_remote.c ../../framework/modules/remote/remote_safety.c
  ../../application/topics/robot_topics.c ../../framework/runtime/safety/robot_safety.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES} ../../application/vision/vision_control.c) # 使用生产命令与适配实现检查生成配置。
target_include_directories(robot_cmd_generated_manual_test BEFORE PRIVATE robot_cmd_generated_fakes robot_cmd_fakes)
target_include_directories(robot_cmd_generated_manual_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CMD_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES}
  ../../framework/contracts ../../framework/modules/input ${MC02_TEST_MODULES_REMOTE_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES}
  ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/runtime/safety ../../framework/runtime/monitoring ${MC02_TEST_BSP_USART_INCLUDES})
target_compile_definitions(robot_cmd_generated_manual_test PRIVATE MC02_CONFIG_GENERATED=1 MC02_MANUAL_GENERATED_TEST=1 ONE_BOARD=1
  VISION_LIMITS_CONFIGURED=1 VISION_YAW_CONSTRAINT=VISION_YAW_BOUNDED
  VISION_YAW_MIN_DEG=-180.0f VISION_YAW_MAX_DEG=180.0f) # 视觉辅助只用于验证失败时不能重新接管。
if(UNIX)
  target_link_libraries(robot_cmd_generated_manual_test PRIVATE m)
endif()
add_test(NAME production_command_generated_manual_mapping COMMAND robot_cmd_generated_manual_test manual-mapping)
add_test(NAME production_command_generated_manual_drive_modes COMMAND robot_cmd_generated_manual_test manual-drive-modes) # 核对摇杆与键鼠切换时的底盘模式。
add_test(NAME production_command_generated_manual_unconfigured COMMAND robot_cmd_generated_manual_test manual-unconfigured)
add_test(NAME production_command_generated_manual_invalid_dt COMMAND robot_cmd_generated_manual_test manual-invalid-dt)
add_test(NAME production_command_generated_manual_unsupported_frame COMMAND robot_cmd_generated_manual_test manual-unsupported-frame)
# 验证大 yaw 参照的平移按编码器来源时间失效，并响应同轮的反馈撤销。
add_test(NAME production_command_generated_manual_frame_feedback COMMAND robot_cmd_generated_manual_test manual-frame-feedback)
add_executable(commissioning_chassis_cmd_test commissioning_chassis_cmd_test.c
  ../../framework/runtime/config/vehicle_validation.c # 车型选择通过实际预检，确认启动前拒绝非法输入参数。
  ${MC02_HOST_DJI_CONTROL_CONFIG} ../../framework/modules/motor/motor_feedback.c # 使用与驱动相同的反馈及前馈声明检查。
  ../../framework/modules/algorithm/controller.c # 预检使用正式 PID 参数校验。
  ../../application/chassis/chassis_input_validation.c # 车型选择和命令登记共用这套检查。
  ../../framework/modules/kinematics/chassis_kinematics.c ../../framework/modules/kinematics/omni.c # 使用真实的全向轮几何预检。
  ../../application/cmd/commissioning/commissioning_chassis_cmd.c # 测试受限调试实际命令入口。
  ../../application/cmd/robot_manual_motion.c # 沿用实际的本体速度换算。
  ../../application/topics/robot_topics.c # 只建立底盘话题。
  ../../framework/runtime/messaging/message_center.c # 读取实际发布的命令和来源时间。
  ../../framework/modules/remote/remote_safety.c # 使用真实的人工使能手势。
  ../../framework/runtime/safety/robot_safety.c # 执行真实许可修改与故障撤销。
  ../../framework/modules/input/std_cmd.c ../../framework/modules/input/std_cmd_remote.c) # 复用人工来源适配。
target_include_directories(commissioning_chassis_cmd_test BEFORE PRIVATE commissioning_chassis_fakes motor_pid_fakes)
target_include_directories(commissioning_chassis_cmd_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CMD_INCLUDES}
  ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ${MC02_HOST_SENTINEL_CONFIG_DIR} ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES} ../../framework/contracts ../../framework/modules/input ${MC02_TEST_MODULES_REMOTE_INCLUDES}
  ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ${MC02_TEST_MODULES_MOTOR_INCLUDES} ../../framework/modules/motor/dji ../../framework/runtime/monitoring
  ../../framework/modules/alarm ${MC02_TEST_MODULES_REFEREE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/runtime/safety ${MC02_TEST_BSP_OS_INCLUDES}
  ${MC02_TEST_BSP_CAN_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES} ${MC02_TEST_BSP_RESET_RECOVERY_INCLUDES} ${MC02_TEST_BSP_CRASH_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES})
target_compile_definitions(commissioning_chassis_cmd_test PRIVATE
  ONE_BOARD=1 # 只检查当前哨兵的单板选择。
  MC02_CONFIG_GENERATED=1 # 读取主机联测的机构选择。
  MC02_PROFILE_COMMISSIONING_CHASSIS=1) # 测试编入受限话题目录和人工参数预检。
if(UNIX)
  target_link_libraries(commissioning_chassis_cmd_test PRIVATE m) # 主机数值换算需要系统数学库。
endif()
add_test(NAME production_commissioning_manual_chassis COMMAND commissioning_chassis_cmd_test)
add_executable(commissioning_vehicle_cmd_test commissioning_vehicle_cmd_test.c
    ../../application/cmd/vehicle/commissioning_vehicle_cmd.c ../../application/cmd/vehicle/commissioning_vehicle_plan.c
    ../../application/gimbal/gimbal_input_validation.c
    ${MC02_HOST_SENTINEL_CONFIG_DIR}/gimbal_input.c ../../application/gimbal/gimbal_follow.c
    ../../framework/modules/input/std_cmd.c ../../framework/modules/input/std_cmd_remote.c)
get_target_property(vehicle_command_includes commissioning_chassis_cmd_test INCLUDE_DIRECTORIES)
target_include_directories(commissioning_vehicle_cmd_test PRIVATE ${vehicle_command_includes} ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES})
target_compile_definitions(commissioning_vehicle_cmd_test PRIVATE ONE_BOARD=1 MC02_CONFIG_GENERATED=1
    MC02_PROFILE_COMMISSIONING_VEHICLE=1 MC02_PROFILE_COMMISSIONING_GIMBAL=1 MC02_PROFILE_COMMISSIONING_CHASSIS=1)
target_compile_options(commissioning_vehicle_cmd_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(commissioning_vehicle_cmd_test PRIVATE m)
add_test(NAME production_commissioning_vehicle_paired_publication COMMAND commissioning_vehicle_cmd_test)
# 整车必须用实际话题目录登记两组命令，避免替身隐藏单机构条件编译遗漏。
add_executable(commissioning_vehicle_topics_test commissioning_vehicle_topics_test.c
    ../../application/topics/robot_topics.c ../../framework/runtime/messaging/message_center.c)
target_include_directories(commissioning_vehicle_topics_test PRIVATE ${vehicle_command_includes})
target_compile_definitions(commissioning_vehicle_topics_test PRIVATE ONE_BOARD=1 MC02_CONFIG_GENERATED=1
    MC02_PROFILE_COMMISSIONING_VEHICLE=1 MC02_PROFILE_COMMISSIONING_GIMBAL=1 MC02_PROFILE_COMMISSIONING_CHASSIS=1)
target_compile_options(commissioning_vehicle_topics_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_commissioning_vehicle_real_topics COMMAND commissioning_vehicle_topics_test)


add_test(NAME production_commissioning_chassis_rate_wrap COMMAND commissioning_chassis_cmd_test wrap) # 速度步长不受毫秒回绕影响。
# 实测底盘配置：核对几何、限值与人工映射的取值，并要求未确认方向时拒绝准备几何。
add_executable(sentinel_chassis_config_test sentinel_chassis_config_test.c
  ${MC02_HOST_SENTINEL_CONFIG_DIR}/sentinel_chassis_config.c # 活动车型或明确隔离的历史测试材料。
  ../../application/chassis/chassis_motion.c # 质量模型的纯函数实现。
  ../../framework/modules/kinematics/chassis_kinematics.c ../../framework/modules/kinematics/omni.c # 使用真实的全向轮准备。
  ../../framework/modules/kinematics/mecanum.c # 运动层同时引用麦轮准备接口。
  ../../framework/modules/input/std_cmd.c ../../framework/modules/input/std_cmd_remote.c) # 复用人工来源适配检查。
target_include_directories(sentinel_chassis_config_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES}
  ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ${MC02_HOST_SENTINEL_CONFIG_DIR} ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES}
  ../../framework/contracts ../../framework/modules/input ${MC02_TEST_MODULES_REMOTE_INCLUDES} ${MC02_TEST_MODULES_MOTOR_INCLUDES}
  ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_options(sentinel_chassis_config_test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(sentinel_chassis_config_test PRIVATE mc02_dsp_host m)
add_test(NAME production_sentinel_chassis_config COMMAND sentinel_chassis_config_test) # 方向未确认时几何必须拒绝。
target_include_directories(robot_cmd_task_test BEFORE PRIVATE robot_cmd_fakes)
target_include_directories(robot_cmd_task_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CMD_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES}
  ../../framework/contracts ${MC02_TEST_MODULES_REMOTE_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES}
  ../../framework/runtime/safety ${MC02_TEST_BSP_USART_INCLUDES})
if(UNIX)
  target_link_libraries(robot_cmd_task_test PRIVATE m)
endif()
add_test(NAME production_command_task_source_revocation COMMAND robot_cmd_task_test)
add_test(NAME production_command_mouse_sequence_wrap COMMAND robot_cmd_task_test mouse-sequence) # 鼠标样本回绕不重放旧位移。
add_test(NAME production_command_task_fault_revocation COMMAND robot_cmd_task_test faults)
add_test(NAME production_shoot_manual_source_switches COMMAND robot_cmd_task_test shoot-switches)
add_test(NAME production_remote_gesture_tick_zero COMMAND robot_cmd_task_test gesture-zero)
add_executable(robot_cmd_vision_test robot_cmd_task_test.c ../../application/cmd/robot_cmd.c
  ../../framework/modules/remote/remote_safety.c
  ../../application/topics/robot_topics.c
  ../../framework/runtime/safety/robot_safety.c ${MC02_HOST_MESSAGE_CENTER_SOURCES}
  ../../application/vision/vision_control.c)
target_include_directories(robot_cmd_vision_test BEFORE PRIVATE robot_cmd_fakes)
target_include_directories(robot_cmd_vision_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CMD_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES}
  ../../framework/contracts ${MC02_TEST_MODULES_REMOTE_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES}
  ../../framework/runtime/safety ${MC02_TEST_BSP_USART_INCLUDES})
# These mechanical values belong to this simulation executable only.
target_compile_definitions(robot_cmd_vision_test PRIVATE VISION_LIMITS_CONFIGURED=1
  VISION_YAW_CONSTRAINT=VISION_YAW_BOUNDED VISION_YAW_MIN_DEG=-180.0f VISION_YAW_MAX_DEG=180.0f
  PITCH_MIN_ANGLE=-20.0f PITCH_MAX_ANGLE=30.0f VISION_PITCH_ZERO_OFFSET_DEG=5.0f)
if(UNIX)
  target_link_libraries(robot_cmd_vision_test PRIVATE m)
endif()
add_test(NAME production_command_task_vision_handoff COMMAND robot_cmd_vision_test)
add_test(NAME production_command_task_vision_fault_recovery COMMAND robot_cmd_vision_test faults)
add_test(NAME production_shoot_vision_source_switches COMMAND robot_cmd_vision_test shoot-switches)
add_test(NAME production_shoot_manual_authority COMMAND robot_cmd_vision_test shoot-manual-authority) # 人工击发不能被视觉帧覆盖。
add_test(NAME production_shoot_formal_authority COMMAND robot_cmd_vision_test shoot-formal-authority) # 正式自主击发必须获得安全许可。
add_test(NAME production_shoot_local_permission COMMAND robot_cmd_vision_test shoot-local-permission) # 发射局部禁止不依赖整车是否 READY。
add_test(NAME production_shoot_command_short_fault COMMAND robot_cmd_vision_test shoot-short-fault) # 命令计算期间的短故障不能借恢复放行。
add_executable(robot_cmd_v2_test robot_cmd_v2_test.c ../../application/cmd/robot_cmd.c
  ../../framework/modules/remote/remote_safety.c ../../application/topics/robot_topics.c
  ../../framework/runtime/safety/robot_safety.c ${MC02_HOST_MESSAGE_CENTER_SOURCES}
  ../../application/vision/vision_control.c)
target_include_directories(robot_cmd_v2_test BEFORE PRIVATE robot_cmd_fakes init_resource_fakes)
target_include_directories(robot_cmd_v2_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CMD_INCLUDES}
  ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ../../framework/contracts ${MC02_TEST_MODULES_REMOTE_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES}
  ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_MODULES_REFEREE_INCLUDES}
  ../../framework/runtime/safety ${MC02_TEST_BSP_USART_INCLUDES})
target_compile_definitions(robot_cmd_v2_test PRIVATE MC02_VISION_PROTOCOL_V2=1
  VISION_LIMITS_CONFIGURED=1 VISION_YAW_CONSTRAINT=VISION_YAW_BOUNDED
  VISION_YAW_MIN_DEG=-180.0f VISION_YAW_MAX_DEG=180.0f
  PITCH_MIN_ANGLE=-30.0f PITCH_MAX_ANGLE=30.0f VISION_PITCH_ZERO_OFFSET_DEG=0.0f
  CHASSIS_MOTION_LIMITS_CONFIGURED=1 CHASSIS_MAX_WZ_DEG_S=360.0f)
target_compile_options(robot_cmd_v2_test PRIVATE -Wall -Wextra -Werror)
if(UNIX)
  target_link_libraries(robot_cmd_v2_test PRIVATE m)
endif()
add_test(NAME production_command_task_v2_independent_topics COMMAND robot_cmd_v2_test)
set_tests_properties(production_command_task_v2_independent_topics PROPERTIES TIMEOUT 10)
# 直接编译生产云台任务；仅将 INS、消息中心和电机操作接到固定的主机替身。
add_executable(gimbal_mode_test gimbal_mode_test.c ../../application/gimbal/gimbal.c
  ../../application/gimbal/gimbal_pitch.c ../../application/gimbal/gimbal_follow.c ../../framework/modules/control/gimbal_smc.c ../../framework/modules/algorithm/controller.c)
target_include_directories(gimbal_mode_test BEFORE PRIVATE gimbal_mode_fakes)
target_include_directories(gimbal_mode_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES}
  ${MC02_TEST_APPLICATION_TOPICS_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MOTOR_INCLUDES}
  ../../framework/modules/motor/dji ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ../../framework/runtime/monitoring
  ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/contracts ${MC02_TEST_BSP_CAN_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_definitions(gimbal_mode_test PRIVATE MC02_PROFILE_BENCH_SAFE=1 MC02_HOST_TEST=1)
target_compile_options(gimbal_mode_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(gimbal_mode_test PRIVATE m)
add_test(NAME production_gimbal_mode_state_transitions COMMAND gimbal_mode_test)
add_executable(gimbal_single_mode_test gimbal_mode_test.c ../../application/gimbal/gimbal.c
  ../../application/gimbal/gimbal_pitch.c ../../application/gimbal/gimbal_follow.c ../../framework/modules/control/gimbal_smc.c ../../framework/modules/algorithm/controller.c)
target_include_directories(gimbal_single_mode_test BEFORE PRIVATE gimbal_mode_fakes)
target_include_directories(gimbal_single_mode_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES}
  ${MC02_TEST_APPLICATION_TOPICS_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MOTOR_INCLUDES}
  ../../framework/modules/motor/dji ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ../../framework/runtime/monitoring
  ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/contracts ${MC02_TEST_BSP_CAN_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_definitions(gimbal_single_mode_test PRIVATE MC02_PROFILE_BENCH_SAFE=1 ONE_BOARD=1 MC02_HOST_TEST=1) # 单板路径检查命令代际。
target_compile_options(gimbal_single_mode_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(gimbal_single_mode_test PRIVATE m)
add_test(NAME production_gimbal_single_generation COMMAND gimbal_single_mode_test)
# 三轴构型：登记小 yaw、按配置限位钳位 pitch；不连接电机。
add_executable(gimbal_three_axis_test gimbal_three_axis_test.c ../../application/gimbal/gimbal.c
  ../../application/gimbal/gimbal_pitch.c ../../application/gimbal/gimbal_follow.c ../../framework/modules/control/gimbal_smc.c ../../framework/modules/algorithm/controller.c)
target_include_directories(gimbal_three_axis_test BEFORE PRIVATE gimbal_mode_fakes)
target_include_directories(gimbal_three_axis_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES}
  ${MC02_TEST_APPLICATION_TOPICS_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MOTOR_INCLUDES}
  ../../framework/modules/motor/dji ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ../../framework/runtime/monitoring
  ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/contracts ${MC02_TEST_BSP_CAN_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_definitions(gimbal_three_axis_test PRIVATE MC02_PROFILE_BENCH_SAFE=1 ONE_BOARD=1 MC02_HOST_TEST=1) # 与单板云台路径一致。
target_compile_options(gimbal_three_axis_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(gimbal_three_axis_test PRIVATE m)
# pitch 外部 IMU 闭环：目标钳位、输出方向、限幅与失效停止。
add_executable(gimbal_pitch_test gimbal_pitch_test.c
  ../../application/gimbal/gimbal_pitch.c ../../application/gimbal/gimbal_follow.c ../../framework/modules/control/gimbal_smc.c ../../framework/modules/algorithm/controller.c)
target_include_directories(gimbal_pitch_test PRIVATE . ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES} ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_options(gimbal_pitch_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(gimbal_pitch_test PRIVATE m)
add_test(NAME production_gimbal_pitch_loop COMMAND gimbal_pitch_test)
# 整车调试版额外保存控制拍；主机只验证记录完整性，不推断机械稳定性。
add_executable(gimbal_pitch_trace_test gimbal_pitch_trace_test.c
  ../../application/gimbal/gimbal_pitch.c ../../framework/modules/control/gimbal_smc.c ../../framework/modules/algorithm/controller.c)
target_include_directories(gimbal_pitch_trace_test PRIVATE . ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES} ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_definitions(gimbal_pitch_trace_test PRIVATE MC02_PROFILE_COMMISSIONING_INTEGRATED=1)
target_compile_options(gimbal_pitch_trace_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(gimbal_pitch_trace_test PRIVATE m)
add_test(NAME commissioning_gimbal_pitch_trace COMMAND gimbal_pitch_trace_test)
add_executable(gimbal_follow_test gimbal_follow_test.c ../../application/gimbal/gimbal_follow.c)
target_include_directories(gimbal_follow_test PRIVATE . ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES})
target_compile_options(gimbal_follow_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(gimbal_follow_test PRIVATE m)
add_test(NAME production_gimbal_follow COMMAND gimbal_follow_test)
add_executable(commissioning_vehicle_plan_test commissioning_vehicle_plan_test.c
    ../../application/cmd/vehicle/commissioning_vehicle_plan.c ../../application/gimbal/gimbal_follow.c)
target_include_directories(commissioning_vehicle_plan_test PRIVATE ${MC02_TEST_APPLICATION_CMD_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES})
target_compile_options(commissioning_vehicle_plan_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(commissioning_vehicle_plan_test PRIVATE m)
add_test(NAME production_commissioning_vehicle_plan COMMAND commissioning_vehicle_plan_test)

add_test(NAME production_gimbal_three_axis COMMAND gimbal_three_axis_test)
foreach(scenario IN ITEMS 1 2 3 4)
  add_test(NAME production_gimbal_three_axis_startup_${scenario} COMMAND gimbal_three_axis_test ${scenario}) # 注入登记失败和非法限位。
endforeach()
set_tests_properties(production_gimbal_three_axis PROPERTIES TIMEOUT 10)
foreach(release_result IN ITEMS success failure)
  add_test(NAME production_gimbal_release_${release_result} COMMAND gimbal_mode_test release-${release_result}) # 成功注册后再撤销。
  add_test(NAME production_chassis_release_${release_result} COMMAND chassis_task_configured_test release-${release_result}) # 保留其他模块的登记。
  add_test(NAME production_shoot_release_${release_result} COMMAND shoot_freshness_test release-${release_result}) # 发射电机全部撤销或上报失败。
endforeach()
foreach(scenario IN ITEMS 1 2 3 4 5)
  add_test(NAME production_gimbal_startup_failure_${scenario} COMMAND gimbal_mode_test ${scenario}) # 注入电机、话题、回退及姿态存储失败。
endforeach()
set_tests_properties(production_gimbal_mode_state_transitions PROPERTIES TIMEOUT 10)
# Linux 基准使用 CPU 亲和设置和 GNU ld 包装；输入为生产 RobotCMD 路径，分别统计复制量和线程 CPU 时间。
# 两项目标隔离计数插桩；构建或 CTest 失败时由对应命令返回非零状态。
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  set(ROBOT_CMD_PERF_SOURCES robot_cmd_perf_test.c ../../application/cmd/robot_cmd.c
    ../../framework/modules/remote/remote_safety.c ../../application/topics/robot_topics.c
    ../../framework/runtime/safety/robot_safety.c ${MC02_HOST_MESSAGE_CENTER_SOURCES}
    ../../application/vision/vision_control.c ${MC02_HOST_DAEMON_SOURCES})
  function(add_robot_cmd_perf_target target)
    add_executable(${target} ${ROBOT_CMD_PERF_SOURCES})
    target_include_directories(${target} BEFORE PRIVATE robot_cmd_fakes)
    target_include_directories(${target} PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CMD_INCLUDES}
      ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ../../framework/contracts ${MC02_TEST_MODULES_REMOTE_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES}
      ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/runtime/safety
      ../../framework/runtime/monitoring ${MC02_TEST_BSP_USART_INCLUDES})
    target_compile_definitions(${target} PRIVATE ONE_BOARD=1)
    target_compile_options(${target} PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(${target} PRIVATE m)
  endfunction()
  add_robot_cmd_perf_target(robot_cmd_perf_test)
  target_compile_definitions(robot_cmd_perf_test PRIVATE ROBOT_CMD_COUNT_COPY_BYTES=1)
  target_compile_options(robot_cmd_perf_test PRIVATE -fno-builtin-memcpy)
  target_link_options(robot_cmd_perf_test PRIVATE -Wl,--wrap=memcpy)
  add_test(NAME production_robot_cmd_performance_measurement COMMAND robot_cmd_perf_test)
  set_tests_properties(production_robot_cmd_performance_measurement PROPERTIES TIMEOUT 10)
  add_robot_cmd_perf_target(robot_cmd_time_test)
  add_test(NAME production_robot_cmd_cpu_time COMMAND robot_cmd_time_test)
  set_tests_properties(production_robot_cmd_cpu_time PROPERTIES TIMEOUT 10)
endif()
add_executable(robot_cmd_dual_test robot_cmd_task_test.c ../../application/cmd/robot_cmd.c
  ../../framework/modules/remote/remote_safety.c ../../framework/runtime/safety/robot_safety.c
  ../../application/topics/robot_topics.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES} ../../application/vision/vision_control.c)
target_include_directories(robot_cmd_dual_test BEFORE PRIVATE robot_cmd_fakes)
target_include_directories(robot_cmd_dual_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CMD_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES}
  ../../framework/contracts ${MC02_TEST_MODULES_REMOTE_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES}
  ../../framework/runtime/safety ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_MODULES_CAN_COMM_INCLUDES})
target_compile_definitions(robot_cmd_dual_test PRIVATE GIMBAL_BOARD=1)
if(UNIX)
  target_link_libraries(robot_cmd_dual_test PRIVATE m)
endif()
add_test(NAME production_dual_board_command_skips_unused_feedback_read COMMAND robot_cmd_dual_test dual-board)
add_test(NAME production_dual_board_command_source_deadline COMMAND robot_cmd_dual_test dual-freshness) # 双板固定期限不能被重复发布延长。
foreach(target IN ITEMS robot_cmd_task_test robot_cmd_generated_manual_test robot_cmd_vision_test robot_cmd_v2_test robot_cmd_dual_test)
  target_sources(${target} PRIVATE ${MC02_HOST_DAEMON_SOURCES})
  target_include_directories(${target} PRIVATE ../../framework/runtime/monitoring)
endforeach()
add_executable(shoot_freshness_test shoot_freshness_test.c
  ../../application/shoot/shoot.c ../../application/topics/robot_topics.c
  ../../framework/runtime/safety/robot_safety.c # 使用真实安全管理验证发射任务的跨周期检查。
  ${MC02_HOST_MESSAGE_CENTER_SOURCES})
target_include_directories(shoot_freshness_test BEFORE PRIVATE shoot_fakes init_resource_fakes bsp_recovery_fakes)
target_include_directories(shoot_freshness_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ../../application/shoot
  ../../framework/contracts ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ../../framework/runtime/safety
  ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ../../framework/modules/sensors/bmi088
  ../../framework/platform/mc02/cubemx/Middlewares/Third_Party/CMSIS-DSP-1.7.0/Include ../../framework/platform/mc02/cubemx/Drivers/CMSIS/Include
  ../../framework/platform/mc02/cubemx/Drivers/CMSIS/Device/ST/STM32H7xx/Include ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_DWT_INCLUDES})
add_test(NAME production_shoot_init_and_expired_command_rearm COMMAND shoot_freshness_test)
add_test(NAME production_shoot_generation_revalidation COMMAND shoot_freshness_test safety-generation) # 故障恢复不复用排队旧命令。
add_test(NAME production_shoot_fire_revalidation COMMAND shoot_freshness_test safety-fire) # 击发撤销后连续供弹等待新来源。
foreach(failure IN ITEMS 1 2 3 4 5 6 7 8 9)
  add_test(NAME production_shoot_startup_motor_failure_${failure} COMMAND shoot_freshness_test ${failure}) # 分别注入电机或回退失败。
endforeach()
if(UNIX AND NOT APPLE)
  target_compile_definitions(shoot_freshness_test PRIVATE MC02_TEST_WRAP_SUBSCRIBER=1) # 支持注入最后一步话题登记错误。
  target_link_options(shoot_freshness_test PRIVATE -Wl,--wrap=MessageSubscriberRegister) # 保留正常场景使用生产话题实现。
  add_test(NAME production_shoot_startup_subscriber_failure COMMAND shoot_freshness_test 10) # 核对话题失败时全部电机回退。
endif()
if(UNIX AND NOT APPLE)
  foreach(profile IN ITEMS bench_safe robot robot_chassis robot_chassis_generated)
    set(target motor_profile_${profile})
    add_executable(${target} motor_profile_test.c ../../framework/runtime/tasks/motor_task.c
      ../../framework/platform/mc02/bsp/adapters/platform_dispatch_stm32.c # 使用真实派发适配器及测试队列。
      ../../framework/runtime/tasks/platform_periodic.c) # 使用生产周期计算验证分开的拍点。
    target_include_directories(${target} BEFORE PRIVATE motor_profile_fakes)
    target_include_directories(${target} PRIVATE ${MC02_TEST_MODULES_MOTOR_INCLUDES} ../../framework/runtime/monitoring ${MC02_TEST_BSP_USB_INCLUDES})
    if(profile STREQUAL "bench_safe")
      target_compile_definitions(${target} PRIVATE MC02_PROFILE_BENCH_SAFE=1)
    else()
      target_compile_definitions(${target} PRIVATE MC02_PROFILE_ROBOT=1)
      if(profile MATCHES "^robot_chassis")
        target_compile_definitions(${target} PRIVATE CHASSIS_BOARD=1) # 检查桥接服务的插入位置。
      endif()
      if(profile STREQUAL "robot_chassis_generated")
        target_compile_definitions(${target} PRIVATE MC02_CONFIG_GENERATED=1) # 验证车型启动状态的运行期约束。
      endif()
    endif()
    add_test(NAME production_motor_task_profile_${profile} COMMAND ${target})
  endforeach()
endif()
add_library(motor_task_portable_compile OBJECT ../../framework/runtime/tasks/motor_task.c)
target_include_directories(motor_task_portable_compile PRIVATE
  ${MC02_TEST_MODULES_MOTOR_INCLUDES} # 轻量电机周期入口。
  ../../framework/runtime/monitoring # 离线事件处理接口。
  ${MC02_TEST_BSP_USB_INCLUDES}) # USB 任务派发接口。
target_compile_definitions(motor_task_portable_compile PRIVATE MC02_PROFILE_ROBOT=1 CHASSIS_BOARD=1) # 同时检查双板桥接路径。
target_compile_options(motor_task_portable_compile PRIVATE -Wall -Wextra -Werror) # 不依赖厂商头路径。
if(UNIX AND NOT APPLE)
  foreach(profile IN ITEMS bench_safe robot_disabled robot_enabled)
    add_test(NAME production_tim_pin_profile_${profile} COMMAND tim_profile_${profile})
  endforeach()
endif()
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_executable(
  vision_protocol_test
  vision_protocol_test.c
  ../../framework/modules/communication/vision/vision_protocol.c
  ../../application/vision/vision_control.c)
target_include_directories(vision_protocol_test PRIVATE ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES})
if(UNIX)
  target_link_libraries(vision_protocol_test PRIVATE m)
endif()
add_test(NAME vision_protocol_and_control_safety COMMAND vision_protocol_test)

add_executable(
  bsp_safety_test
  bsp_safety_test.c
  ../../framework/platform/mc02/bsp/safety/bsp_safety.c)
target_include_directories(bsp_safety_test BEFORE PRIVATE fakes)
target_include_directories(bsp_safety_test PRIVATE ../../framework/platform/mc02/bsp/safety)
target_compile_definitions(bsp_safety_test PRIVATE MC02_SAFETY_TRACE_TEST)
add_test(NAME production_emergency_output_shutdown COMMAND bsp_safety_test)

add_executable(
  fatal_error_entry_test
  fatal_error_entry_test.c
  ../../framework/platform/mc02/bsp/safety/bsp_safety.c
  ../../framework/platform/mc02/bsp/safety/bsp_safety_error.c)
target_include_directories(fatal_error_entry_test BEFORE PRIVATE fakes)
target_include_directories(fatal_error_entry_test PRIVATE ../../framework/platform/mc02/bsp/safety)
target_compile_definitions(fatal_error_entry_test PRIVATE MC02_HOST_TEST)
add_test(NAME production_fatal_error_entry_shutdown COMMAND fatal_error_entry_test)

# 使用生产致命错误入口模拟提前失败与恢复额度耗尽；不会触发真实复位。
add_executable(fatal_startup_test fatal_startup_test.c ../../framework/platform/mc02/bsp/safety/bsp_safety_error.c)
target_include_directories(fatal_startup_test BEFORE PRIVATE fatal_startup_fakes .
  ../../framework/platform/mc02/bsp/safety ${MC02_TEST_BSP_RESET_RECOVERY_INCLUDES})
target_compile_options(fatal_startup_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario IN ITEMS reset locked)
  add_test(NAME production_fatal_startup_${scenario} COMMAND fatal_startup_test ${scenario})
  set_tests_properties(production_fatal_startup_${scenario} PROPERTIES TIMEOUT 10)
endforeach()

add_executable(
  bsp_crash_frame_test
  bsp_crash_frame_test.c
  ../../framework/platform/mc02/bsp/crash/bsp_crash_frame.c)
target_include_directories(bsp_crash_frame_test PRIVATE ${MC02_TEST_BSP_CRASH_INCLUDES})
add_test(NAME crash_frame_range_and_stacking_errors COMMAND bsp_crash_frame_test)
set_tests_properties(crash_frame_range_and_stacking_errors PROPERTIES TIMEOUT 10)

add_executable(
  bsp_crash_record_test
  bsp_crash_record_test.c
  ../../framework/runtime/diagnostics/bsp_crash_record.c)
target_include_directories(bsp_crash_record_test PRIVATE ${MC02_TEST_BSP_CRASH_INCLUDES})
add_test(NAME crash_record_layout_crc_and_legacy_detection COMMAND bsp_crash_record_test)
set_tests_properties(crash_record_layout_crc_and_legacy_detection PROPERTIES TIMEOUT 10)

# 同时验证纯策略边界和使用生产 NOLOAD 存储适配的跨启动行为。
add_executable(reset_recovery_policy_test reset_recovery_policy_test.c
  ../../framework/runtime/recovery/reset_recovery_policy.c)
target_include_directories(reset_recovery_policy_test PRIVATE ${MC02_TEST_BSP_RESET_RECOVERY_INCLUDES})
target_compile_options(reset_recovery_policy_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME reset_recovery_policy_bounds COMMAND reset_recovery_policy_test)
set_tests_properties(reset_recovery_policy_bounds PROPERTIES TIMEOUT 10)

add_executable(reset_recovery_test reset_recovery_test.c
  ../../framework/platform/mc02/bsp/reset_recovery/bsp_reset_recovery.c
  ../../framework/runtime/recovery/reset_recovery_policy.c)
target_include_directories(reset_recovery_test BEFORE PRIVATE reset_recovery_fakes)
target_include_directories(reset_recovery_test PRIVATE ${MC02_TEST_BSP_RESET_RECOVERY_INCLUDES} ${MC02_TEST_BSP_CRASH_INCLUDES})
target_compile_options(reset_recovery_test PRIVATE -Wall -Wextra -Werror)
target_compile_definitions(reset_recovery_test PRIVATE MC02_RESET_RECOVERY_TESTING=1)
add_test(NAME production_reset_recovery_persistence_and_lockout COMMAND reset_recovery_test)
set_tests_properties(production_reset_recovery_persistence_and_lockout PROPERTIES TIMEOUT 10)

add_executable(
  crash_guard_test
  crash_guard_test.c
  ../../framework/platform/mc02/bsp/crash/bsp_crash_guard.c)
target_include_directories(crash_guard_test BEFORE PRIVATE fakes)
target_include_directories(crash_guard_test PRIVATE ${MC02_TEST_BSP_CRASH_INCLUDES})
add_test(NAME crash_reentry_immediate_reset COMMAND crash_guard_test)

add_executable(
  task_monitor_shutdown_test
  task_monitor_shutdown_test.c
  ../../framework/runtime/monitoring/task_monitor.c
  ../../framework/platform/mc02/bsp/adapters/platform_safety_stm32.c # 通过生产平台适配保留关断顺序。
  task_monitor_delay_fake.c # 任务等待映射到可控时钟。
  ../../framework/platform/rtos/freertos/platform_scheduler_freertos.c # 使用生产调度器状态适配。
  ../../framework/platform/mc02/bsp/adapters/platform_startup_delay_stm32.c # 使用生产启动前等待适配。
  ../../framework/platform/mc02/bsp/adapters/platform_context_stm32.c # 使用可控异常编号验证上下文检查。
  ../../framework/platform/mc02/bsp/os/platform_irq_stm32.c # 验证生产中断状态保存与恢复。
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c # 验证生产毫秒时钟适配。
  ../../framework/platform/mc02/bsp/safety/bsp_safety.c)
target_include_directories(task_monitor_shutdown_test BEFORE PRIVATE task_monitor_fakes fakes)
target_include_directories(task_monitor_shutdown_test PRIVATE ../../framework/runtime/monitoring ../../framework/platform/mc02/bsp/safety)
add_test(NAME task_monitor_fault_shutdown_order COMMAND task_monitor_shutdown_test)
set_tests_properties(task_monitor_fault_shutdown_order PROPERTIES TIMEOUT 10)

add_executable(
  task_monitor_progress_test
  task_monitor_progress_test.c
  ../../framework/runtime/monitoring/task_monitor.c
  ../../framework/platform/mc02/bsp/adapters/platform_safety_stm32.c # 通过生产平台适配保留看门狗行为。
  task_monitor_delay_fake.c # 任务等待映射到可控时钟。
  ../../framework/platform/rtos/freertos/platform_scheduler_freertos.c # 使用生产调度器状态适配。
  ../../framework/platform/mc02/bsp/adapters/platform_startup_delay_stm32.c # 使用生产启动前等待适配。
  ../../framework/platform/mc02/bsp/adapters/platform_context_stm32.c # 使用可控异常编号验证上下文检查。
  ../../framework/platform/mc02/bsp/os/platform_irq_stm32.c # 复用生产中断屏蔽适配。
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c # 复用生产毫秒时钟适配。
  ../../framework/platform/mc02/bsp/safety/bsp_safety.c)
target_include_directories(task_monitor_progress_test BEFORE PRIVATE task_monitor_fakes fakes)
target_include_directories(task_monitor_progress_test PRIVATE ../../framework/runtime/monitoring ../../framework/platform/mc02/bsp/safety)
target_compile_definitions(task_monitor_progress_test PRIVATE MC02_MONITOR_CONFIGURED_CAPACITY=8) # 用固件容量检查高编号仍可使用。
add_test(NAME task_monitor_progress_deadlines_and_auxiliary_degrade COMMAND task_monitor_progress_test)
set_tests_properties(task_monitor_progress_deadlines_and_auxiliary_degrade PROPERTIES TIMEOUT 10)

# 生产任务监控应只依赖框架接口，不继承芯片或 RTOS 头目录。
add_library(task_monitor_portable_compile OBJECT ../../framework/runtime/monitoring/task_monitor.c)
target_include_directories(task_monitor_portable_compile PRIVATE
  ../../framework/runtime/monitoring # 任务期限和状态接口。
  ../../framework/runtime/safety # 整车安全状态接口。
  ${MC02_TEST_BSP_LOG_INCLUDES}) # 有界日志事件接口。
target_compile_options(task_monitor_portable_compile PRIVATE -Wall -Wextra -Werror)

add_executable(
  watchdog_debug_safety_test
  watchdog_debug_safety_test.c
  ../../framework/platform/mc02/bsp/watchdog/bsp_watchdog.c
  ../../framework/runtime/startup/platform_startup_wait.c) # 与固件相同的固定期限和计数停止兜底。
target_include_directories(watchdog_debug_safety_test BEFORE PRIVATE watchdog_fakes fakes)
target_include_directories(watchdog_debug_safety_test PRIVATE ../../framework/platform/mc02/bsp/watchdog ${MC02_TEST_BSP_DWT_INCLUDES})
add_test(NAME watchdog_debug_freeze_and_bounded_wait COMMAND watchdog_debug_safety_test)
set_tests_properties(watchdog_debug_freeze_and_bounded_wait PROPERTIES TIMEOUT 2)

add_executable(bmi088_temperature_test bmi088_temperature_test.c)
target_include_directories(bmi088_temperature_test PRIVATE ../../framework/modules/sensors/bmi088)
add_test(NAME bmi088_temperature_signed_decode COMMAND bmi088_temperature_test)

# 同一生产源码分别验证 Windows 顺序交错和 WSL 真实线程；分配器只在该目标重命名。
add_library(bsp_spi_host_model STATIC ../../framework/platform/mc02/bsp/spi/bsp_spi.c)
target_include_directories(bsp_spi_host_model BEFORE PRIVATE bsp_spi_fakes)
target_include_directories(bsp_spi_host_model PRIVATE ${MC02_TEST_BSP_SPI_INCLUDES})
target_compile_definitions(bsp_spi_host_model PRIVATE malloc=mc02_spi_malloc free=mc02_spi_free)
add_executable(bsp_spi_status_test bsp_spi_status_test.c)
target_include_directories(bsp_spi_status_test BEFORE PRIVATE bsp_spi_fakes)
target_include_directories(bsp_spi_status_test PRIVATE ${MC02_TEST_BSP_SPI_INCLUDES})
target_link_libraries(bsp_spi_status_test PRIVATE bsp_spi_host_model)
foreach(spi_case IN ITEMS registration operations invalid ownership wait timeout wrap error isolation false-ready early dirty-start late ws2812-dispatch)
  add_test(NAME production_spi_${spi_case} COMMAND bsp_spi_status_test ${spi_case})
  set_tests_properties(production_spi_${spi_case} PROPERTIES TIMEOUT 10)
endforeach()
if(UNIX AND NOT APPLE)
  find_package(Threads REQUIRED)
  target_compile_definitions(bsp_spi_status_test PRIVATE SPI_TEST_THREADS=1)
  target_link_libraries(bsp_spi_status_test PRIVATE Threads::Threads)
  add_test(NAME production_spi_threads COMMAND bsp_spi_status_test threads)
  set_tests_properties(production_spi_threads PROPERTIES TIMEOUT 10)
endif()

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang" AND UNIX AND NOT APPLE)
  find_package(Threads REQUIRED)
  add_executable(
    hal_tick_suspend_test
    hal_tick_suspend_test.c
    ../../framework/platform/mc02/cubemx/Core/Src/stm32h7xx_hal_timebase_tim.c)
  target_include_directories(hal_tick_suspend_test BEFORE PRIVATE hal_timebase_fakes)
  target_include_directories(hal_tick_suspend_test PRIVATE ../../framework/platform/mc02/cubemx/Core/Inc ../../framework/platform/mc02/startup/include ../../framework/platform/mc02/bsp/i2c/include)
  target_compile_options(hal_tick_suspend_test PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(hal_tick_suspend_test PRIVATE -Wl,--gc-sections)
  add_test(NAME production_hal_tick_suspend_and_spi_wait_lease COMMAND hal_tick_suspend_test)

  add_executable(
    imu_heater_sample_test
    imu_heater_sample_test.c
    ../../framework/modules/imu/imu_heater.c ../../framework/modules/algorithm/controller.c)
  target_include_directories(imu_heater_sample_test BEFORE PRIVATE imu_heater_fakes)
  target_include_directories(imu_heater_sample_test PRIVATE ${MC02_TEST_MODULES_IMU_INCLUDES} ../../framework/modules/sensors/bmi088)
  target_compile_definitions(imu_heater_sample_test PRIVATE MC02_HEATER_ENABLED=1)
  target_link_libraries(imu_heater_sample_test PRIVATE m)
  add_test(NAME production_heater_rejects_stale_imu_sample COMMAND imu_heater_sample_test)

  foreach(heater_profile IN ITEMS enabled disabled)
    set(heater_recovery_target imu_heater_fault_recovery_${heater_profile})
    add_executable(
      ${heater_recovery_target}
      imu_heater_fault_recovery_test.c
      ../../framework/modules/imu/imu_heater.c
      ../../framework/modules/algorithm/controller.c)
    target_include_directories(${heater_recovery_target} BEFORE PRIVATE imu_heater_recovery_fakes)
    target_include_directories(
      ${heater_recovery_target}
      PRIVATE ${MC02_TEST_MODULES_IMU_INCLUDES} ../../framework/modules/sensors/bmi088 ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
    if(heater_profile STREQUAL "enabled")
      target_compile_definitions(${heater_recovery_target} PRIVATE MC02_HEATER_ENABLED=1)
    else()
      target_compile_definitions(${heater_recovery_target} PRIVATE MC02_HEATER_ENABLED=0)
    endif()
    target_link_libraries(${heater_recovery_target} PRIVATE m)
    foreach(recovery_scenario IN ITEMS
        analog-resources unconfigured pid-timing recovery invalid-temperature imu-age-5 imu-age-6 sequence adc-invalid adc-age-21
        sensor-timeout sensor-timeout-wrap heat-timeout heat-timeout-wrap heat-timeout-at-target
        heat-timeout-restarts-after-zero force-off-reinit long-operation post-operation-sample
        initialized-state)
      add_test(
        NAME production_heater_${heater_profile}_${recovery_scenario}
        COMMAND ${heater_recovery_target} ${recovery_scenario})
    endforeach()
    if(heater_profile STREQUAL "enabled")
      add_test(NAME production_heater_enabled_pwm_start_failure
        COMMAND ${heater_recovery_target} pwm-start-failure)
    endif()
  endforeach()

  # 注入 PID 初始化拒绝，检查失败发生在 PWM 启动之前。
  add_executable(imu_heater_pid_init_failure_test imu_heater_pid_init_failure_test.c
    ../../framework/modules/imu/imu_heater.c ../../framework/modules/algorithm/controller.c)
  target_include_directories(imu_heater_pid_init_failure_test BEFORE PRIVATE imu_heater_recovery_fakes)
  target_include_directories(imu_heater_pid_init_failure_test PRIVATE
    ${MC02_TEST_MODULES_IMU_INCLUDES} ../../framework/modules/sensors/bmi088 ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
  target_compile_definitions(imu_heater_pid_init_failure_test PRIVATE MC02_HEATER_ENABLED=1)
  target_link_libraries(imu_heater_pid_init_failure_test PRIVATE m)
  target_link_options(imu_heater_pid_init_failure_test PRIVATE -Wl,--wrap=PIDInit)
  add_test(NAME production_heater_pid_init_failure COMMAND imu_heater_pid_init_failure_test)

  # 温控回归使用实际板级 PWM／ADC、时钟和中断适配；硬件仍由各自测试替身提供。
  foreach(target IN ITEMS imu_heater_sample_test imu_heater_fault_recovery_enabled
      imu_heater_fault_recovery_disabled imu_heater_pid_init_failure_test)
    target_sources(${target} PRIVATE ../../framework/platform/mc02/bsp/adapters/platform_pwm_stm32.c ../../framework/platform/mc02/bsp/adapters/platform_adc_stm32.c
      ../../framework/platform/mc02/bsp/os/platform_irq_stm32.c ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c)
    target_include_directories(${target} PRIVATE imu_heater_os_fakes ${MC02_TEST_BSP_BOARD_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
  endforeach()

  add_executable(
    param_operation_test
    param_operation_test.c
    ../../framework/platform/mc02/bsp/flash/bsp_flash.c
    ../../framework/platform/mc02/bsp/param/bsp_param.c)
  target_include_directories(param_operation_test BEFORE PRIVATE param_operation_fakes)
  target_include_directories(param_operation_test PRIVATE ../../framework/platform/mc02/bsp/flash ../../framework/platform/mc02/bsp/param)
  target_compile_options(param_operation_test PRIVATE -fno-pie)
  target_link_options(param_operation_test PRIVATE -no-pie
    -Wl,--defsym=__mc02_flash_start__=0x08000000
    -Wl,--defsym=__mc02_flash_end__=0x080C0000
    -Wl,--defsym=__mc02_param_a_start__=0x080C0000
    -Wl,--defsym=__mc02_param_a_end__=0x080E0000
    -Wl,--defsym=__mc02_param_b_start__=0x080E0000
    -Wl,--defsym=__mc02_param_b_end__=0x08100000)
  add_test(NAME production_parameter_flash_is_guarded COMMAND param_operation_test)
  add_test(NAME production_parameter_flash_reads_legacy_record COMMAND param_operation_test legacy)
  add_test(NAME production_parameter_flash_crc_failure COMMAND param_operation_test read-failure)
  add_test(NAME production_parameter_group_transaction COMMAND param_operation_test group)
  add_test(NAME production_parameter_group_requires_initialization COMMAND param_operation_test group-uninitialized)
  add_test(NAME production_parameter_group_v1_compatibility COMMAND param_operation_test legacy-bmi)
  # 验证车型专属参数段拒绝通用读写，另存参数时保留旧记录字节。
  add_test(NAME production_parameter_vehicle_reserved_ranges COMMAND param_operation_test vehicle-reserved-ranges)
  add_test(NAME production_parameter_group_semantic_ab_fallback COMMAND param_operation_test semantic-fallback)
  add_test(NAME production_parameter_group_capacity_failure COMMAND param_operation_test group-capacity)
  add_test(NAME production_parameter_group_flash_failure_preserves_old COMMAND param_operation_test group-commit-failure)
  set_tests_properties(
    production_parameter_flash_is_guarded
    production_parameter_flash_reads_legacy_record
    production_parameter_flash_crc_failure
    production_parameter_group_transaction
    production_parameter_group_requires_initialization
    production_parameter_group_v1_compatibility
    production_parameter_group_semantic_ab_fallback
    production_parameter_group_capacity_failure
    production_parameter_group_flash_failure_preserves_old
    PROPERTIES TIMEOUT 10)

  # 错误链接边界必须在运行时拒绝，且不能触碰 HAL 擦写入口。
  add_executable(bsp_flash_invalid_layout_test bsp_flash_invalid_layout_test.c
    ../../framework/platform/mc02/bsp/flash/bsp_flash.c)
  target_include_directories(bsp_flash_invalid_layout_test BEFORE PRIVATE param_operation_fakes)
  target_include_directories(bsp_flash_invalid_layout_test PRIVATE ../../framework/platform/mc02/bsp/flash)
  target_compile_options(bsp_flash_invalid_layout_test PRIVATE -Wall -Wextra -Werror)
  target_link_options(bsp_flash_invalid_layout_test PRIVATE -no-pie
    -Wl,--defsym=__mc02_flash_start__=0x08000000
    -Wl,--defsym=__mc02_flash_end__=0x080C0000
    -Wl,--defsym=__mc02_param_a_start__=0x080C0000
    -Wl,--defsym=__mc02_param_a_end__=0x080E0000
    -Wl,--defsym=__mc02_param_b_start__=0x080E0000
    -Wl,--defsym=__mc02_param_b_end__=0x080FE000)
  add_test(NAME production_parameter_flash_rejects_invalid_link_layout
    COMMAND bsp_flash_invalid_layout_test)
  set_tests_properties(production_parameter_flash_rejects_invalid_link_layout PROPERTIES TIMEOUT 10)

  add_executable(
    bmi088_calibration_temperature_test
    bmi088_calibration_temperature_test.c
    bmi088_host_fixture.c
    ../../framework/modules/sensors/bmi088/bmi088.c
    ../../framework/platform/mc02/bsp/adapters/platform_spi_blocking_stm32.c
    ../../framework/platform/mc02/bsp/adapters/platform_pwm_legacy_stm32.c) # 复用生产 SPI 和旧 PWM 适配。
  target_include_directories(
    bmi088_calibration_temperature_test
    BEFORE PRIVATE bmi088_fakes)
  target_include_directories(
    bmi088_calibration_temperature_test
    PRIVATE ../../framework/modules/sensors/bmi088)
  target_compile_options(bmi088_calibration_temperature_test PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(bmi088_calibration_temperature_test PRIVATE -Wl,--gc-sections)
  target_link_libraries(bmi088_calibration_temperature_test PRIVATE m)
  add_test(NAME bmi088_calibration_preserves_celsius COMMAND bmi088_calibration_temperature_test)

  # 使用生产 BMI088 标定和同一传感器替身，检查温控降级后的长操作。
  add_executable(bmi088_heater_degraded_test bmi088_heater_degraded_test.c bmi088_host_fixture.c
    ../../framework/modules/sensors/bmi088/bmi088.c ../../framework/platform/mc02/bsp/adapters/platform_spi_blocking_stm32.c
    ../../framework/platform/mc02/bsp/adapters/platform_pwm_legacy_stm32.c)
  target_include_directories(bmi088_heater_degraded_test BEFORE PRIVATE ins_heater_degraded_fakes bmi088_fakes .)
  target_include_directories(bmi088_heater_degraded_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ../../framework/modules/sensors/bmi088)
  target_compile_definitions(bmi088_heater_degraded_test PRIVATE MC02_CONFIG_GENERATED=1)
  target_compile_options(bmi088_heater_degraded_test PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(bmi088_heater_degraded_test PRIVATE -Wl,--gc-sections)
  target_link_libraries(bmi088_heater_degraded_test PRIVATE m)
  add_test(NAME production_bmi088_calibration_heater_degraded COMMAND bmi088_heater_degraded_test)
  add_test(NAME production_bmi088_calibration_heater_lost_during_operation
    COMMAND bmi088_heater_degraded_test --lost-during-operation)

  add_executable(
    bmi088_init_failure_test
    bmi088_init_failure_test.c
    bmi088_host_fixture.c
    ../../framework/modules/sensors/bmi088/bmi088.c
    ../../framework/platform/mc02/bsp/adapters/platform_spi_blocking_stm32.c
    ../../framework/platform/mc02/bsp/adapters/platform_pwm_legacy_stm32.c) # 复用生产 SPI 和旧 PWM 适配。
  target_include_directories(bmi088_init_failure_test BEFORE PRIVATE bmi088_fakes)
  target_include_directories(bmi088_init_failure_test PRIVATE . ../../framework/modules/sensors/bmi088)
  target_compile_options(bmi088_init_failure_test PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(bmi088_init_failure_test PRIVATE -Wl,--gc-sections)
  target_link_libraries(bmi088_init_failure_test PRIVATE m)
  add_test(NAME bmi088_startup_failure_diagnostics COMMAND bmi088_init_failure_test)

  add_executable(
    bmi088_post_reset_dummy_read_test
    bmi088_post_reset_dummy_read_test.c
    bmi088_host_fixture.c
    ../../framework/modules/sensors/bmi088/bmi088.c
    ../../framework/platform/mc02/bsp/adapters/platform_spi_blocking_stm32.c
    ../../framework/platform/mc02/bsp/adapters/platform_pwm_legacy_stm32.c) # 复用生产 SPI 和旧 PWM 适配。
  target_include_directories(bmi088_post_reset_dummy_read_test BEFORE PRIVATE bmi088_fakes)
  target_include_directories(bmi088_post_reset_dummy_read_test PRIVATE . ../../framework/modules/sensors/bmi088)
  target_compile_options(bmi088_post_reset_dummy_read_test PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(bmi088_post_reset_dummy_read_test PRIVATE -Wl,--gc-sections)
  target_link_libraries(bmi088_post_reset_dummy_read_test PRIVATE m)
  add_test(NAME bmi088_post_reset_dummy_read COMMAND bmi088_post_reset_dummy_read_test)

  add_executable(
    bmi088_init_write_error_test
    bmi088_init_write_error_test.c
    bmi088_host_fixture.c
    ../../framework/modules/sensors/bmi088/bmi088.c
    ../../framework/platform/mc02/bsp/adapters/platform_spi_blocking_stm32.c
    ../../framework/platform/mc02/bsp/adapters/platform_pwm_legacy_stm32.c) # 复用生产 SPI 和旧 PWM 适配。
  target_include_directories(bmi088_init_write_error_test BEFORE PRIVATE bmi088_fakes)
  target_include_directories(bmi088_init_write_error_test PRIVATE . ../../framework/modules/sensors/bmi088)
  target_compile_options(bmi088_init_write_error_test PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(bmi088_init_write_error_test PRIVATE -Wl,--gc-sections)
  target_link_libraries(bmi088_init_write_error_test PRIVATE m)
  add_test(NAME bmi088_init_spi_failures_abort_attempt COMMAND bmi088_init_write_error_test)

  add_executable(
    bmi088_sample_status_test
    bmi088_sample_status_test.c
    bmi088_host_fixture.c
    ../../framework/modules/sensors/bmi088/bmi088.c
    ../../framework/platform/mc02/bsp/adapters/platform_spi_blocking_stm32.c
    ../../framework/platform/mc02/bsp/adapters/platform_pwm_legacy_stm32.c) # 复用生产 SPI 和旧 PWM 适配。
  target_include_directories(bmi088_sample_status_test BEFORE PRIVATE bmi088_fakes)
  target_include_directories(bmi088_sample_status_test PRIVATE . ../../framework/modules/sensors/bmi088)
  target_compile_options(bmi088_sample_status_test PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(bmi088_sample_status_test PRIVATE -Wl,--gc-sections)
  target_link_libraries(bmi088_sample_status_test PRIVATE m)
  add_test(NAME bmi088_partial_and_non_finite_samples_are_not_published COMMAND bmi088_sample_status_test)
endif()

# 固定向量、错误入口和多实例分别报告，Release 下同样执行全部检查。
foreach(scenario IN ITEMS vectors failures instances)
  add_test(NAME production_crc_${scenario} COMMAND crc_test ${scenario})
  set_tests_properties(production_crc_${scenario} PROPERTIES TIMEOUT 15)
endforeach()
add_executable(crc_a5_test crc_a5_test.c ../../docs/history/seasky/seasky_protocol.c)
target_include_directories(crc_a5_test PRIVATE ../../docs/history/seasky)
# 归档源码只由历史兼容测试编译，仍执行与自有活动源码相同的格式检查。
target_compile_options(crc_a5_test PRIVATE ${MC02_FORMAT_FLAGS})
add_test(NAME historical_crc_a5_compatibility COMMAND crc_a5_test)
set_tests_properties(historical_crc_a5_compatibility PROPERTIES TIMEOUT 10 LABELS historical)

# 传输替身保留真实协议解析；包装只用于让选定的一次 CRC 调用返回失败。
add_executable(crc_protocol_test crc_protocol_test.c
  ../../framework/runtime/usb/usb_transport.c
  ../../application/vision/master_process.c ../../framework/modules/communication/vision/vision_protocol.c
  ../../framework/modules/communication/referee/rm_referee.c ../../framework/modules/communication/referee/referee_UI.c
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c) # 复用当前测试的任务锁与时钟。
target_include_directories(crc_protocol_test PRIVATE ${MC02_TEST_BSP_OS_INCLUDES})
target_include_directories(crc_protocol_test BEFORE PRIVATE crc_protocol_fakes can_comm_fakes)
target_include_directories(crc_protocol_test PRIVATE ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_REFEREE_INCLUDES}
  ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_BSP_USB_INCLUDES})
add_test(NAME production_crc_protocol_failure_and_compatibility COMMAND crc_protocol_test)

# UI使用生产构图、组帧和任务逻辑；只替代传输与时钟，包装用于选定的一次计算失败。
add_executable(referee_ui_test referee_ui_test.c crc_injection.c
  ../../framework/modules/communication/referee/referee_UI.c ../../framework/modules/communication/referee/rm_referee.c
  ../../framework/modules/communication/referee/referee_task.c referee_ui_platform_port.c)
target_include_directories(referee_ui_test BEFORE PRIVATE crc_protocol_fakes can_comm_fakes)
target_include_directories(referee_ui_test PRIVATE ${MC02_TEST_MODULES_REFEREE_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES}
  ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES})
target_link_libraries(referee_ui_test PRIVATE mc02_software_crc m)
target_compile_options(referee_ui_test PRIVATE -Wall -Wextra -Werror)
target_link_options(referee_ui_test PRIVATE -Wl,--wrap=CRCCompute)
if(WIN32)
  target_link_options(referee_ui_test PRIVATE -Wl,--wrap=__mingw_vsnprintf)
else()
  target_link_options(referee_ui_test PRIVATE -Wl,--wrap=vsnprintf)
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_link_options(referee_ui_test PRIVATE -Wl,--wrap=__vsnprintf_chk)
  endif()
endif()
foreach(case IN ITEMS drawing text frames transport task init-failure)
  add_test(NAME production_referee_ui_${case} COMMAND referee_ui_test ${case})
  set_tests_properties(production_referee_ui_${case} PROPERTIES TIMEOUT 10)
endforeach()
# 只给实际使用 CRC 的测试链接算法，其余测试保持各自依赖。
foreach(target IN ITEMS crc_test crc_a5_test crc_protocol_test can_comm_freshness_test
                        vision_protocol_test param_operation_test)
  if(TARGET ${target})
    target_link_libraries(${target} PRIVATE mc02_software_crc)
  endif()
endforeach()
foreach(target IN ITEMS crc_a5_test crc_protocol_test can_comm_freshness_test param_operation_test)
  if(TARGET ${target})
    target_sources(${target} PRIVATE crc_injection.c)
    target_link_options(${target} PRIVATE -Wl,--wrap=CRCCompute)
  endif()
endforeach()
if(TARGET param_operation_test)
  add_test(NAME production_crc_parameter_legacy_read COMMAND param_operation_test legacy-read)
  add_test(NAME production_crc_parameter_read_failure COMMAND param_operation_test read-failure)
endif()

# RLS 主机回归链接真实 CMSIS-DSP；Linux 额外注入矩阵失败并并发运行独立实例。
add_executable(rls_test rls_test.c ../../framework/modules/algorithm/RLS.c)
target_include_directories(rls_test PRIVATE ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_link_libraries(rls_test PRIVATE mc02_dsp_host)
# RLS 故障注入包装 CMSIS 符号，测试本身显式依赖后端头和可移植分支。
target_include_directories(rls_test PRIVATE ${MC02_DSP_ROOT}/Include)
target_compile_definitions(rls_test PRIVATE __GNUC_PYTHON__)
if(UNIX)
  target_link_libraries(rls_test PRIVATE m)
  find_package(Threads REQUIRED)
  target_link_libraries(rls_test PRIVATE Threads::Threads)
  target_compile_definitions(rls_test PRIVATE RLS_TEST_THREADS=1)
endif()
if(UNIX AND NOT APPLE)
  target_compile_definitions(rls_test PRIVATE
    RLS_TEST_MATRIX_WRAP=1 RLS_TEST_ALLOC_WRAP=1)
  target_link_options(rls_test PRIVATE
    -Wl,--wrap=arm_mat_mult_f32 -Wl,--wrap=arm_mat_sub_f32
    -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free)
endif()
foreach(scenario IN ITEMS math workspace failures instances)
  add_test(NAME production_rls_${scenario} COMMAND rls_test ${scenario})
  set_tests_properties(production_rls_${scenario} PROPERTIES TIMEOUT 30)
endforeach()

# HT04生产接收回调保留真实平均和PID，只替换CAN、任务及计时。
add_executable(ht_numeric_test ht_numeric_test.c ${MC02_HOST_HT_SOURCES}
  ../../framework/platform/rtos/freertos/platform_os_freertos.c # 任务入口使用生产平台适配。
  ../../framework/modules/motor/motor_feedback.c ../../framework/modules/motor/motor_pid.c
  ../../framework/modules/algorithm/controller.c)
target_include_directories(ht_numeric_test BEFORE PRIVATE ht_numeric_fakes motor_pid_fakes)
target_include_directories(ht_numeric_test PRIVATE ../../framework/modules/motor/ht
  ${MC02_TEST_MODULES_MOTOR_INCLUDES} ../../framework/runtime/monitoring ../../framework/runtime/monitoring)
target_link_libraries(ht_numeric_test PRIVATE mc02_numeric)
add_test(NAME production_ht_numeric_feedback COMMAND ht_numeric_test)
set_tests_properties(production_ht_numeric_feedback PROPERTIES TIMEOUT 10)

# HT04 控制回归捕获生产任务入口，并用有限延时轮次检查反馈源和失败输出。
add_executable(ht_control_test ht_control_test.c ${MC02_HOST_HT_SOURCES}
  ../../framework/platform/rtos/freertos/platform_os_freertos.c # 任务入口使用生产平台适配。
  ../../framework/modules/motor/motor_feedback.c ../../framework/modules/motor/motor_pid.c
  ../../framework/modules/algorithm/controller.c)
target_include_directories(ht_control_test BEFORE PRIVATE ht_control_fakes ht_numeric_fakes
  lk_motor_fakes motor_pid_fakes)
target_include_directories(ht_control_test PRIVATE ../../framework/modules/motor/ht
  ${MC02_TEST_MODULES_MOTOR_INCLUDES} ../../framework/runtime/monitoring ../../framework/runtime/monitoring .)
target_link_libraries(ht_control_test PRIVATE mc02_numeric)
foreach(scenario IN ITEMS feedback_0 feedback_1 feedback_2 feedback_3
    feedforward_1 feedforward_2 feedforward_3 init_failures runtime_recovery
    runtime_speed_failure feedforward_overflow task_create_failure startup_wait)
  add_test(NAME production_ht_control_${scenario} COMMAND ht_control_test ${scenario})
  set_tests_properties(production_ht_control_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
foreach(direction_case IN ITEMS angle speed)
  foreach(direction IN ITEMS 0 1)
    add_test(NAME production_ht_control_direction_${direction_case}_${direction}
      COMMAND ht_control_test direction-${direction_case}-${direction})
    set_tests_properties(production_ht_control_direction_${direction_case}_${direction}
      PROPERTIES TIMEOUT 10)
  endforeach()
endforeach()
foreach(scenario IN ITEMS direction-current direction-open direction-invalid)
  add_test(NAME production_ht_control_${scenario} COMMAND ht_control_test ${scenario})
  set_tests_properties(production_ht_control_${scenario} PROPERTIES TIMEOUT 10)
endforeach()

# 模长与分配失败注入仅在支持链接包装的Linux运行，其余路径仍执行真实计算。
if(UNIX AND NOT APPLE)
  add_executable(bmi088_numeric_test bmi088_numeric_test.c bmi088_host_fixture.c
    ../../framework/modules/sensors/bmi088/bmi088.c
    ../../framework/platform/mc02/bsp/adapters/platform_spi_blocking_stm32.c
    ../../framework/platform/mc02/bsp/adapters/platform_pwm_legacy_stm32.c) # 复用生产 SPI 和旧 PWM 适配。
  target_include_directories(bmi088_numeric_test BEFORE PRIVATE bmi088_fakes)
  target_include_directories(bmi088_numeric_test PRIVATE ../../framework/modules/sensors/bmi088)
  target_link_options(bmi088_numeric_test PRIVATE -Wl,--wrap=Vec3NormF32 -Wl,--wrap=calloc)
  foreach(scenario IN ITEMS once persistent allocation)
    add_test(NAME production_bmi088_numeric_${scenario} COMMAND bmi088_numeric_test ${scenario})
    set_tests_properties(production_bmi088_numeric_${scenario} PROPERTIES TIMEOUT 10)
  endforeach()
endif()
# BMI088只替换传输等硬件，其标定使用真实向量算法。
foreach(target IN ITEMS bmi088_calibration_temperature_test bmi088_heater_degraded_test bmi088_init_failure_test
    bmi088_post_reset_dummy_read_test bmi088_init_write_error_test bmi088_sample_status_test
    bmi088_numeric_test)
  if(TARGET ${target})
    target_include_directories(${target} PRIVATE ${MC02_TEST_APPLICATION_INCLUDES})
    target_link_libraries(${target} PRIVATE mc02_numeric)
  endif()
endforeach()

# 真实UART队列及两种流式协议一起运行；只替代HAL、时钟与看门狗。
add_executable(uart_stream_test uart_stream_test.c ../../framework/platform/mc02/bsp/usart/bsp_usart.c
  ../../application/vision/master_process.c ../../framework/modules/communication/vision/vision_protocol.c)
target_include_directories(uart_stream_test BEFORE PRIVATE remote_fakes ${MC02_TEST_BSP_USART_INCLUDES}
  crc_protocol_fakes can_comm_fakes)
target_include_directories(uart_stream_test PRIVATE ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_REFEREE_INCLUDES}
  ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES})
target_compile_definitions(uart_stream_test PRIVATE VISION_USE_UART=1)
target_compile_options(uart_stream_test PRIVATE -Wall -Wextra -Werror)
target_link_options(uart_stream_test PRIVATE -Wl,--wrap=USARTRegister)
target_link_libraries(uart_stream_test PRIVATE mc02_software_crc)
add_test(NAME production_uart_stream_protocols COMMAND uart_stream_test)
add_test(NAME production_uart_pool_limit COMMAND usart_snapshot_test pool)
foreach(case IN ITEMS init-race quarantine slots)
  add_test(NAME production_uart_${case} COMMAND usart_snapshot_test ${case})
  set_tests_properties(production_uart_${case} PROPERTIES TIMEOUT 10)
endforeach()
add_test(NAME production_remote_original_receive_time_zero COMMAND remote_control_test source-time-zero)
add_test(NAME production_remote_original_receive_time_tick_wrap COMMAND remote_control_test source-time-wrap)
set_tests_properties(production_uart_stream_protocols production_uart_pool_limit
  production_remote_original_receive_time_zero production_remote_original_receive_time_tick_wrap
  PROPERTIES TIMEOUT 10)

# 裁判生产解析器和UART块队列一起运行；Linux线程共享真实互斥临界区模型。
add_executable(referee_snapshot_test referee_snapshot_test.c ../../framework/platform/mc02/bsp/usart/bsp_usart.c
  ../../framework/modules/communication/referee/rm_referee.c ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c) # 沿用测试的互斥锁与时钟。
target_include_directories(referee_snapshot_test PRIVATE ${MC02_TEST_BSP_OS_INCLUDES})
target_include_directories(referee_snapshot_test BEFORE PRIVATE referee_snapshot_fakes remote_fakes
  ${MC02_TEST_BSP_USART_INCLUDES} crc_protocol_fakes)
target_include_directories(referee_snapshot_test PRIVATE ${MC02_TEST_MODULES_REFEREE_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES}
  ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ../../framework/runtime/monitoring ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES})
target_compile_options(referee_snapshot_test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(referee_snapshot_test PRIVATE mc02_software_crc)
if(UNIX)
  target_link_libraries(referee_snapshot_test PRIVATE m)
  find_package(Threads REQUIRED)
  target_link_libraries(referee_snapshot_test PRIVATE Threads::Threads)
  target_compile_definitions(referee_snapshot_test PRIVATE REFEREE_TEST_THREADS=1)
endif()
add_test(NAME production_referee_snapshot COMMAND referee_snapshot_test)
# 使用生产超级电容接口，CAN 由主机模型提供；每次测试进程重新初始化。
add_executable(super_cap_test super_cap_test.c ../../framework/platform/mc02/bsp/super_cap/super_cap.c)
target_include_directories(super_cap_test BEFORE PRIVATE super_cap_fakes ../../framework/platform/mc02/bsp/super_cap)
target_compile_options(super_cap_test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(super_cap_test PRIVATE Threads::Threads)
target_link_options(super_cap_test PRIVATE -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=free)
foreach(scenario normal allocation registration threads rollback)
  add_test(NAME production_super_cap_${scenario} COMMAND super_cap_test ${scenario})
  set_tests_properties(production_super_cap_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
# 模拟器是独立仓库；存在时检查互通，固件单独检出时不把它当成隐式依赖。
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../tools/referee_sim/referee_sim_app/protocol/frame.py")
  add_test(NAME referee_interaction_simulator_frame COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_referee_interaction_sim.py)
  set_tests_properties(referee_interaction_simulator_frame PROPERTIES TIMEOUT 10)
endif()
set_tests_properties(production_referee_snapshot PROPERTIES TIMEOUT 30)
# 生产日志核心只替代平台时钟、临界区、任务创建和整条RTT写入。
add_executable(log_test log_test.c ../../framework/runtime/log/bsp_log.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES} ../../application/diagnostics/robot_topics_diag.c
  ../../application/diagnostics/chassis_motion_diag.c) # 通过真实串口解析器检查底盘只读应答。
target_include_directories(log_test BEFORE PRIVATE init_resource_fakes)
target_include_directories(log_test PRIVATE . ${MC02_TEST_BSP_LOG_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES}
  ${MC02_TEST_APPLICATION_TOPICS_INCLUDES}
  ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES}) # 使用不依赖电机驱动的底盘反馈声明。
target_include_directories(log_test PRIVATE ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_definitions(log_test PRIVATE LOG_TEST=1 LOG_TEST_WRAP_FORMAT=1 BSP_LOG_TESTING=1
  MC02_LOG_COMPILED_MAX_LEVEL=3 LOG_TOPIC_DIAGNOSTIC_TEST=1)
target_compile_options(log_test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(log_test PRIVATE mc02_software_crc)
if(UNIX)
  target_link_libraries(log_test PRIVATE m)
  find_package(Threads REQUIRED)
  target_link_libraries(log_test PRIVATE Threads::Threads)
  target_compile_definitions(log_test PRIVATE LOG_TEST_THREADS=1)
endif()
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_link_options(log_test PRIVATE -Wl,--wrap=vsnprintf -Wl,--wrap=snprintf
    -Wl,--wrap=__vsnprintf_chk -Wl,--wrap=__snprintf_chk)
endif()
foreach(case IN ITEMS values history sequence queue catalog task levels diagnostic diagnostic-unavailable
    topic-diagnostics chassis-motion ordinary fairness format-overflow threads)
  if(case STREQUAL "threads" AND NOT UNIX)
    continue()
  endif()
  add_test(NAME production_log_${case} COMMAND log_test ${case})
  set_tests_properties(production_log_${case} PROPERTIES TIMEOUT 10)
endforeach()

add_executable(log_cap_test log_test.c ../../framework/runtime/log/bsp_log.c)
target_include_directories(log_cap_test PRIVATE . ${MC02_TEST_BSP_LOG_INCLUDES} ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_definitions(log_cap_test PRIVATE BSP_LOG_TESTING=1 MC02_LOG_COMPILED_MAX_LEVEL=2)
target_compile_options(log_cap_test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(log_cap_test PRIVATE mc02_software_crc)
if(UNIX)
  target_link_libraries(log_cap_test PRIVATE m)
endif()
add_test(NAME production_log_compile_cap COMMAND log_cap_test levels)
set_tests_properties(production_log_compile_cap PROPERTIES TIMEOUT 10)
add_test(NAME production_log_diagnostic_compile_cap COMMAND log_cap_test diagnostic)
set_tests_properties(production_log_diagnostic_compile_cap PROPERTIES TIMEOUT 10)

add_executable(log_fault_cap_test log_test.c ../../framework/runtime/log/bsp_log.c)
target_include_directories(log_fault_cap_test PRIVATE . ${MC02_TEST_BSP_LOG_INCLUDES} ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_definitions(log_fault_cap_test PRIVATE BSP_LOG_TESTING=1 MC02_LOG_COMPILED_MAX_LEVEL=1)
target_compile_options(log_fault_cap_test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(log_fault_cap_test PRIVATE mc02_software_crc)
if(UNIX)
  target_link_libraries(log_fault_cap_test PRIVATE m)
endif()
add_test(NAME production_log_fault_cap_levels COMMAND log_fault_cap_test levels)
add_test(NAME production_log_fault_cap_diagnostic COMMAND log_fault_cap_test diagnostic)
set_tests_properties(production_log_fault_cap_levels production_log_fault_cap_diagnostic
  PROPERTIES TIMEOUT 10)

add_executable(log_disabled_test log_disabled_test.c)
target_include_directories(log_disabled_test PRIVATE ${MC02_TEST_BSP_LOG_INCLUDES} .)
target_compile_definitions(log_disabled_test PRIVATE DISABLE_LOG_SYSTEM=1)
target_compile_options(log_disabled_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_log_disabled COMMAND log_disabled_test)
set_tests_properties(production_log_disabled PROPERTIES TIMEOUT 10)

add_executable(log_stdio_test log_stdio_test.c ../../framework/runtime/log/bsp_log_stdio.c)
target_compile_options(log_stdio_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_log_stdio COMMAND log_stdio_test)
set_tests_properties(production_log_stdio PROPERTIES TIMEOUT 10)
foreach(optimization IN ITEMS O0 O2)
  foreach(group IN ITEMS legacy ui_oled macros length)
    add_test(NAME production_format_diagnostics_${optimization}_${group}
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/workflow/check_format_diagnostics.py
        --compiler ${CMAKE_C_COMPILER} --optimization=-${optimization} --group ${group}
        --output ${CMAKE_BINARY_DIR}/format-tests-${optimization}-${group})
    set_tests_properties(production_format_diagnostics_${optimization}_${group} PROPERTIES TIMEOUT 10)
  endforeach()
endforeach()
add_test(NAME production_format_compile_commands
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/workflow/check_format_diagnostics.py
    --compile-commands ${CMAKE_BINARY_DIR}/compile_commands.json)
set_tests_properties(production_format_compile_commands PROPERTIES TIMEOUT 10)
# UART队列专项链接生产注册及队列；RX回归只替换硬件接入。
foreach(rx_target remote_control_test remote_control_thread_test usart_snapshot_test remote_bench_test remote_command_integration_test
    pc_vision_integration_test uart_stream_test referee_snapshot_test)
  if(TARGET ${rx_target})
    target_sources(${rx_target} PRIVATE ../../framework/platform/mc02/bsp/usart/bsp_usart_tx.c usart_tx_host_port.c)
    target_include_directories(${rx_target} PRIVATE ../../framework/platform/mc02/cubemx/Core/Inc ../../framework/platform/mc02/startup/include ../../framework/platform/mc02/bsp/i2c/include)
  endif()
endforeach()
add_executable(uart_tx_test uart_tx_test.c usart_tx_host_port.c
  ../../framework/platform/mc02/bsp/usart/bsp_usart.c ../../framework/platform/mc02/bsp/usart/bsp_usart_tx.c)
target_include_directories(uart_tx_test BEFORE PRIVATE remote_fakes)
target_include_directories(uart_tx_test PRIVATE . ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/platform/mc02/cubemx/Core/Inc ../../framework/platform/mc02/startup/include ../../framework/platform/mc02/bsp/i2c/include)
target_compile_definitions(uart_tx_test PRIVATE USART_TX_THREADS=1 USART_TX_ABORT_MODEL=1 USART_TX_LEASE_MODEL=1)
find_package(Threads REQUIRED)
target_link_libraries(uart_tx_test PRIVATE Threads::Threads)
target_compile_options(uart_tx_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario copy capacity ports busy error timeout isolate wrap cancel rx threads)
  add_test(NAME production_uart_tx_${scenario} COMMAND uart_tx_test ${scenario})
  set_tests_properties(production_uart_tx_${scenario} PROPERTIES TIMEOUT 10)
endforeach()

# UI及协议的纯发送类型已独立，所有相关目标显式获得同一声明。
foreach(protocol_target crc_protocol_test referee_ui_test)
  target_include_directories(${protocol_target} PRIVATE ${MC02_TEST_BSP_USART_INCLUDES})
endforeach()


# 完整H723发送接入：寄存器/IRQ由模型提供，后端条件检查仍运行生产实现。
add_executable(uart_tx_backend_test uart_tx_backend_test.c uart_tx_hal_model.c
  ../../framework/platform/mc02/bsp/usart/bsp_usart.c ../../framework/platform/mc02/bsp/usart/bsp_usart_tx.c ../../framework/platform/mc02/bsp/usart/usart_tx_port.c)
target_include_directories(uart_tx_backend_test BEFORE PRIVATE usart_tx_fakes remote_fakes)
target_include_directories(uart_tx_backend_test PRIVATE . ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/platform/mc02/cubemx/Core/Inc ../../framework/platform/mc02/startup/include ../../framework/platform/mc02/bsp/i2c/include)
target_link_libraries(uart_tx_backend_test PRIVATE Threads::Threads)
target_compile_options(uart_tx_backend_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario arguments guard completion race deadline-race error timeout isolate lost-dmat bounded)
  add_test(NAME production_uart_backend_${scenario} COMMAND uart_tx_backend_test ${scenario})
  set_tests_properties(production_uart_backend_${scenario} PROPERTIES TIMEOUT 10)
endforeach()

# UI状态机实际消费真实队列结果，身份从生产接收分帧和CRC发布。
add_executable(uart_ui_integration_test uart_ui_integration_test.c uart_tx_hal_model.c
  ../../framework/platform/mc02/bsp/usart/bsp_usart.c ../../framework/platform/mc02/bsp/usart/bsp_usart_tx.c ../../framework/platform/mc02/bsp/usart/usart_tx_port.c
  ../../framework/modules/communication/referee/rm_referee.c ../../framework/modules/communication/referee/referee_UI.c ../../framework/modules/communication/referee/referee_task.c referee_ui_platform_port.c)
target_include_directories(uart_ui_integration_test BEFORE PRIVATE usart_tx_fakes ${MC02_TEST_BSP_USART_INCLUDES}
  remote_fakes crc_protocol_fakes can_comm_fakes)
target_include_directories(uart_ui_integration_test PRIVATE . ${MC02_TEST_MODULES_REFEREE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES}
  ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ../../framework/platform/mc02/cubemx/Core/Inc ../../framework/platform/mc02/startup/include ../../framework/platform/mc02/bsp/i2c/include)
target_link_libraries(uart_ui_integration_test PRIVATE mc02_software_crc Threads::Threads m)
target_compile_options(uart_ui_integration_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario identity-before-start old-generation cadence failure latest queue-full partial-init reinit-inflight readonly link-recovery irq-restore)
  add_test(NAME production_uart_ui_${scenario} COMMAND uart_ui_integration_test ${scenario})
  set_tests_properties(production_uart_ui_${scenario} PROPERTIES TIMEOUT 10)
endforeach()

# 任务创建和运行入口均为生产实现；只以有限循环替代主机上的RTOS调度。
add_executable(uart_tx_worker_test uart_tx_worker_test.c uart_tx_hal_model.c
  ../../framework/platform/mc02/bsp/usart/bsp_usart.c ../../framework/platform/mc02/bsp/usart/bsp_usart_tx.c ../../framework/platform/mc02/bsp/usart/usart_tx_port.c
  ../../framework/platform/mc02/bsp/usart/usart_tx_task.c)
target_include_directories(uart_tx_worker_test BEFORE PRIVATE usart_tx_fakes remote_fakes)
target_include_directories(uart_tx_worker_test PRIVATE . ${MC02_TEST_BSP_USART_INCLUDES} ../../framework/platform/mc02/cubemx/Core/Inc ../../framework/platform/mc02/startup/include ../../framework/platform/mc02/bsp/i2c/include ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/runtime/monitoring)
target_link_libraries(uart_tx_worker_test PRIVATE Threads::Threads)
target_compile_options(uart_tx_worker_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_uart_tx_worker_creation_and_loop COMMAND uart_tx_worker_test)
set_tests_properties(production_uart_tx_worker_creation_and_loop PROPERTIES TIMEOUT 10)

add_executable(uart_tx_callers_test uart_tx_callers_test.c uart_tx_hal_model.c
  ../../framework/platform/mc02/bsp/usart/bsp_usart.c ../../framework/platform/mc02/bsp/usart/bsp_usart_tx.c ../../framework/platform/mc02/bsp/usart/usart_tx_port.c
  ../../framework/modules/motor/servo/servo_motor.c ../../framework/modules/communication/hc05/HC05.c
  ../../application/vision/master_process.c ../../framework/modules/communication/vision/vision_protocol.c
  ../../application/vision/vision_control.c)
target_include_directories(uart_tx_callers_test BEFORE PRIVATE usart_tx_fakes ${MC02_TEST_BSP_USART_INCLUDES}
  remote_fakes crc_protocol_fakes can_comm_fakes)
target_include_directories(uart_tx_callers_test PRIVATE . ../../framework/platform/mc02/cubemx/Core/Inc ../../framework/platform/mc02/startup/include ../../framework/platform/mc02/bsp/i2c/include ../../framework/modules/motor/servo
  ../../framework/modules/communication/hc05 ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES})
target_compile_definitions(uart_tx_callers_test PRIVATE VISION_USE_UART=1)
target_link_libraries(uart_tx_callers_test PRIVATE Threads::Threads mc02_software_crc m)
target_compile_options(uart_tx_callers_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario servo hc05 vision)
  add_test(NAME production_uart_caller_${scenario} COMMAND uart_tx_callers_test ${scenario})
  set_tests_properties(production_uart_caller_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
# 所有HAL模型目标都拦截分配器，启动登记后检查队列及通知没有分配/释放。
foreach(model_target uart_tx_backend_test uart_ui_integration_test uart_tx_worker_test uart_tx_callers_test)
  target_link_options(${model_target} PRIVATE -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=free)
endforeach()
# 专用采集工具离线核对CRC、半帧、MCU记录、身份和只读命令范围。
add_test(NAME referee_budget_capture_tools COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_referee_budget_capture.py)
set_tests_properties(referee_budget_capture_tools PROPERTIES TIMEOUT 10)
add_test(NAME usb_lifecycle_capture_tools COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_usb_lifecycle_capture.py)
# 检查框架目标的头路径允许列表，同时验证厂商路径和强制包含不能绕过。
add_test(NAME production_portable_include_contract COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_portable_include_contract.py)
set_tests_properties(usb_lifecycle_capture_tools PROPERTIES TIMEOUT 10)
add_test(NAME read_only_live_observation_tool COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_probe_snapshot_live.py)
add_test(NAME crash_record_offline_decoder COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_crash_log.py)
set_tests_properties(crash_record_offline_decoder PROPERTIES TIMEOUT 10)
add_test(NAME crash_test_permit_fixed_elf_and_one_shot_write COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_crash_test_permit.py)
set_tests_properties(crash_test_permit_fixed_elf_and_one_shot_write PROPERTIES TIMEOUT 10)
set_tests_properties(read_only_live_observation_tool PROPERTIES TIMEOUT 10)
add_test(NAME native_rtt_receive_only_tool COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_rtt_monitor.py)
set_tests_properties(native_rtt_receive_only_tool PROPERTIES TIMEOUT 10)
add_test(NAME vision_dual_protocol_fire_disabled_tool COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_vision_sim.py)
set_tests_properties(vision_dual_protocol_fire_disabled_tool PROPERTIES TIMEOUT 10)
add_test(NAME dt7_input_tool COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_dt7_input.py)
set_tests_properties(dt7_input_tool PROPERTIES TIMEOUT 10)
# 使用真实裁判和UART后端，验证两种业务竞争同一份发送额度。
add_executable(referee_budget_test referee_budget_test.c uart_tx_hal_model.c
  ../../framework/platform/mc02/bsp/usart/bsp_usart.c ../../framework/platform/mc02/bsp/usart/bsp_usart_tx.c ../../framework/platform/mc02/bsp/usart/usart_tx_port.c
  ../../framework/modules/communication/referee/rm_referee.c ../../framework/modules/communication/referee/referee_UI.c ../../framework/modules/communication/referee/referee_task.c referee_ui_platform_port.c)
target_include_directories(referee_budget_test BEFORE PRIVATE usart_tx_fakes ${MC02_TEST_BSP_USART_INCLUDES} remote_fakes crc_protocol_fakes can_comm_fakes)
target_include_directories(referee_budget_test PRIVATE . ${MC02_TEST_MODULES_REFEREE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ../../framework/platform/mc02/cubemx/Core/Inc ../../framework/platform/mc02/startup/include ../../framework/platform/mc02/bsp/i2c/include)
target_link_libraries(referee_budget_test PRIVATE mc02_software_crc Threads::Threads m)
target_compile_options(referee_budget_test PRIVATE -Wall -Wextra -Werror)
target_link_options(referee_budget_test PRIVATE -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=free)
foreach(scenario no-policy policy fixed-interaction arguments fifo threads ui-expire window radar receiver sequence errors wrap-identity cancel-expire busy-isolate)
  add_test(NAME production_referee_budget_${scenario} COMMAND referee_budget_test ${scenario})
  set_tests_properties(production_referee_budget_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
# 裁判接收目标也提供共享发送预算，正常路径始终链接生产计算。
get_property(referee_targets DIRECTORY PROPERTY BUILDSYSTEM_TARGETS)
foreach(target IN LISTS referee_targets)
  get_target_property(target_sources ${target} SOURCES)
  if("${target_sources}" MATCHES "rm_referee[.]c")
    target_sources(${target} PRIVATE ../../framework/modules/communication/referee/referee_tx_budget.c)
  endif()
endforeach()
# OLED使用生产显存及刷新，仅替换I2C并注入格式化失败；不增加生产显存读取入口。
add_executable(oled_bounds_test oled_bounds_test.c ../../framework/modules/display/oled/oled.c)
target_include_directories(oled_bounds_test BEFORE PRIVATE oled_fakes)
target_include_directories(oled_bounds_test PRIVATE . ../../framework/modules/display/oled)
target_compile_options(oled_bounds_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_options(oled_bounds_test PRIVATE -Wl,--wrap=vsnprintf -Wl,--wrap=__vsnprintf_chk)
foreach(scenario lines invalid characters strings formatting)
  add_test(NAME production_oled_${scenario} COMMAND oled_bounds_test ${scenario})
  set_tests_properties(production_oled_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
# 目标定义完成后统一施加；DSP厂商源码不在自有目录范围内。
get_property(host_targets DIRECTORY PROPERTY BUILDSYSTEM_TARGETS)
foreach(target IN LISTS host_targets)
  get_target_property(type ${target} TYPE)
  get_target_property(target_sources ${target} SOURCES)
  if(type STREQUAL "EXECUTABLE" AND "${target_sources}" MATCHES "robot_safety[.]c")
    target_sources(${target} PRIVATE ../../framework/runtime/safety/robot_control_policy.c) # 安全管理在任务和查询中复用同一纯C策略。
    # 编译生产平台适配器，继续使用每个目标自己的中断和时钟替身。
    if(NOT "${target_sources}" MATCHES "platform_irq_stm32[.]c")
      target_sources(${target} PRIVATE ../../framework/platform/mc02/bsp/os/platform_irq_stm32.c)
    endif()
    if(NOT "${target_sources}" MATCHES "platform_sync_freertos[.]c")
      target_sources(${target} PRIVATE ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c)
    endif()
  endif()
  # 独立头文件和可移植性编译目标同样需要仓库的格式诊断。
  if(type STREQUAL "EXECUTABLE" OR type STREQUAL "STATIC_LIBRARY" OR type STREQUAL "OBJECT_LIBRARY")
    mc02_apply_format_diagnostics(${target})
  endif()
endforeach()

# MC02-0054：手算轮速、生产依赖启动及实际CMake选择入口。
add_test(NAME production_init_auxiliary_failure_not_fatal COMMAND init_diagnostic_test degraded)
add_executable(chassis_kinematics_test chassis_kinematics_test.c
  ../../framework/modules/kinematics/chassis_kinematics.c ../../framework/modules/kinematics/mecanum.c
  ../../framework/modules/kinematics/omni.c ../../framework/modules/kinematics/unsupported/steering.c
  ../../framework/modules/kinematics/unsupported/wheel_leg.c ../../framework/modules/kinematics/unsupported/half_steering.c)
target_include_directories(chassis_kinematics_test PRIVATE . ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES})
target_link_libraries(chassis_kinematics_test PRIVATE m)
mc02_apply_format_diagnostics(chassis_kinematics_test)
add_test(NAME production_chassis_kinematics COMMAND chassis_kinematics_test)
add_executable(module_plan_test module_plan_test.c ../../framework/runtime/composition/module_plan.c)
target_include_directories(module_plan_test PRIVATE . ${MC02_TEST_APPLICATION_CONFIG_INCLUDES})
mc02_apply_format_diagnostics(module_plan_test)
add_test(NAME production_vehicle_module_plan COMMAND module_plan_test)
# 编译 production robot_def.c 的底盘／云台角色和两种底盘几何选择，检查功能隔离。
add_library(robot_def_chassis_role_compile OBJECT ../../framework/runtime/config/vehicle_validation.c)
target_include_directories(robot_def_chassis_role_compile BEFORE PRIVATE robot_def_role_fakes)
target_include_directories(robot_def_chassis_role_compile PRIVATE ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES})
target_compile_definitions(robot_def_chassis_role_compile PRIVATE MC02_PROFILE_ROBOT=1
  MC02_FEATURE_CHASSIS=1 MC02_FEATURE_GIMBAL=0 MC02_FEATURE_SHOOTER=0
  MC02_FEATURE_ALARM=0 MC02_FEATURE_UI=0 MC02_CHASSIS_IS_OMNI=1)
target_compile_options(robot_def_chassis_role_compile PRIVATE -Wall -Wextra -Werror)
mc02_apply_format_diagnostics(robot_def_chassis_role_compile)
add_library(robot_def_gimbal_role_compile OBJECT ../../framework/runtime/config/vehicle_validation.c)
target_include_directories(robot_def_gimbal_role_compile BEFORE PRIVATE robot_def_role_fakes)
target_include_directories(robot_def_gimbal_role_compile PRIVATE ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES})
target_compile_definitions(robot_def_gimbal_role_compile PRIVATE MC02_PROFILE_ROBOT=1
  MC02_FEATURE_CHASSIS=0 MC02_FEATURE_GIMBAL=1 MC02_FEATURE_SHOOTER=1
  MC02_FEATURE_ALARM=0 MC02_FEATURE_UI=0)
target_compile_options(robot_def_gimbal_role_compile PRIVATE -Wall -Wextra -Werror)
mc02_apply_format_diagnostics(robot_def_gimbal_role_compile)
add_library(robot_def_mecanum_role_compile OBJECT ../../framework/runtime/config/vehicle_validation.c)
target_include_directories(robot_def_mecanum_role_compile BEFORE PRIVATE robot_def_role_fakes)
target_include_directories(robot_def_mecanum_role_compile PRIVATE ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES})
target_compile_definitions(robot_def_mecanum_role_compile PRIVATE MC02_PROFILE_ROBOT=1
  MC02_FEATURE_CHASSIS=1 MC02_FEATURE_GIMBAL=0 MC02_FEATURE_SHOOTER=0
  MC02_FEATURE_ALARM=0 MC02_FEATURE_UI=0 MC02_CHASSIS_IS_OMNI=0)
target_compile_options(robot_def_mecanum_role_compile PRIVATE -Wall -Wextra -Werror)
mc02_apply_format_diagnostics(robot_def_mecanum_role_compile)
add_executable(robot_def_chassis_config_test robot_def_chassis_config_test.c
  ${MC02_HOST_DJI_CONTROL_CONFIG} ../../framework/modules/motor/motor_feedback.c # 用真实 DJI 和公共来源检查核对车型配置。
  ../../framework/runtime/config/vehicle_validation.c ../../framework/modules/kinematics/chassis_kinematics.c
  ../../framework/modules/kinematics/omni.c ../../framework/modules/algorithm/controller.c)
target_include_directories(robot_def_chassis_config_test BEFORE PRIVATE robot_def_role_fakes)
target_include_directories(robot_def_chassis_config_test PRIVATE . ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES})
target_compile_definitions(robot_def_chassis_config_test PRIVATE MC02_PROFILE_ROBOT=1
  MC02_FEATURE_CHASSIS=1 MC02_FEATURE_GIMBAL=0 MC02_FEATURE_SHOOTER=0
  MC02_FEATURE_ALARM=0 MC02_FEATURE_UI=0 MC02_CHASSIS_IS_OMNI=1)
target_compile_definitions(robot_def_chassis_config_test PRIVATE MC02_TASK_MOTOR_SPLIT=1) # 启用正式 DJI 轮组的独立计算拍点校验。
target_link_libraries(robot_def_chassis_config_test PRIVATE m)
mc02_apply_format_diagnostics(robot_def_chassis_config_test)
add_test(NAME production_chassis_config_rejects_invalid_geometry COMMAND robot_def_chassis_config_test)
# 同一车型校验入口也执行麦轮组合，几何只检查编入的麦轮模型。
add_executable(robot_def_mecanum_config_test robot_def_chassis_config_test.c
  ${MC02_HOST_DJI_CONTROL_CONFIG} ../../framework/modules/motor/motor_feedback.c # 麦轮复用同一电机和来源检查。
  ../../framework/runtime/config/vehicle_validation.c ../../framework/modules/kinematics/chassis_kinematics.c
  ../../framework/modules/kinematics/mecanum.c ../../framework/modules/algorithm/controller.c)
target_include_directories(robot_def_mecanum_config_test BEFORE PRIVATE robot_def_role_fakes)
target_include_directories(robot_def_mecanum_config_test PRIVATE . ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES})
target_compile_definitions(robot_def_mecanum_config_test PRIVATE MC02_PROFILE_ROBOT=1
  MC02_FEATURE_CHASSIS=1 MC02_FEATURE_GIMBAL=0 MC02_FEATURE_SHOOTER=0
  MC02_FEATURE_ALARM=0 MC02_FEATURE_UI=0 MC02_CHASSIS_IS_OMNI=0)
target_compile_definitions(robot_def_mecanum_config_test PRIVATE MC02_TASK_MOTOR_SPLIT=1) # 麦轮执行同一周期校验。
target_link_libraries(robot_def_mecanum_config_test PRIVATE m)
mc02_apply_format_diagnostics(robot_def_mecanum_config_test)
add_test(NAME production_mecanum_config_rejects_invalid_geometry COMMAND robot_def_mecanum_config_test)
add_test(NAME production_chassis_config_provider COMMAND robot_def_chassis_config_test provider)
add_test(NAME production_mecanum_config_provider COMMAND robot_def_mecanum_config_test provider)
foreach(stage IN ITEMS startup runtime)
  add_test(NAME production_chassis_feedback_range_${stage} COMMAND robot_def_chassis_config_test feedback-range-${stage})
  add_test(NAME production_mecanum_feedback_range_${stage} COMMAND robot_def_mecanum_config_test feedback-range-${stage})
  set_tests_properties(production_chassis_feedback_range_${stage} production_mecanum_feedback_range_${stage}
    PROPERTIES TIMEOUT 10) # 两种轮组都核对启动拒绝和运行时失效结果。
endforeach()
# 车型替身沿用实际电机配置，控制环和值域不再由主机另写一份。
foreach(target IN ITEMS robot_can_requirements_test robot_can_requirements_disabled_test
    robot_def_chassis_role_compile robot_def_gimbal_role_compile robot_def_mecanum_role_compile
    robot_def_chassis_config_test robot_def_mecanum_config_test)
  target_include_directories(${target} PRIVATE ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
endforeach()
foreach(check IN ITEMS mode pid period sources)
  add_test(NAME production_chassis_config_motor_${check} COMMAND robot_def_chassis_config_test motor-${check})
  add_test(NAME production_mecanum_config_motor_${check} COMMAND robot_def_mecanum_config_test motor-${check})
  set_tests_properties(production_chassis_config_motor_${check} production_mecanum_config_motor_${check}
    PROPERTIES TIMEOUT 10)
endforeach()
if(Python3_EXECUTABLE)
  add_test(NAME production_vehicle_build_selection
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_vehicle_selection.py)
endif()

# 裁判协议测试使用可控句柄；板级映射由遥控测试单独验证。
add_library(mc02_referee_header_portable OBJECT referee_public_header.c)
# 只提供通用发送类型所在目录，不提供芯片或 RTOS 头目录。
target_include_directories(mc02_referee_header_portable PRIVATE ${MC02_TEST_BSP_USART_INCLUDES})
mc02_apply_format_diagnostics(mc02_referee_header_portable)
add_library(mc02_vision_header_portable OBJECT vision_public_header.c)
# UART 发送结果类型是框架头，不需要芯片或 RTOS 目录。
target_include_directories(mc02_vision_header_portable PRIVATE
  ${MC02_TEST_BSP_USART_INCLUDES} ../../framework/modules/communication/vision)
mc02_apply_format_diagnostics(mc02_vision_header_portable)
foreach(target IN ITEMS crc_protocol_test referee_ui_test referee_snapshot_test referee_budget_test uart_ui_integration_test uart_stream_test uart_tx_callers_test)
  target_sources(${target} PRIVATE protocol_uart_binding_fake.c)
  # 新增的测试源位于第一次收集之后，需要补充同样的编译诊断。
  mc02_apply_format_diagnostics(${target})
endforeach()
# 裁判测试使用真实平台转接层，底层 UART 与板级绑定仍由各测试控制。
foreach(target IN ITEMS crc_protocol_test referee_ui_test referee_snapshot_test referee_budget_test uart_ui_integration_test)
  target_sources(${target} PRIVATE ../../framework/platform/mc02/bsp/bindings/platform_uart_stm32.c ../../framework/platform/mc02/bsp/bindings/platform_uart_tx_stm32.c)
  mc02_apply_format_diagnostics(${target}) # 后追加的适配源码也执行格式检查。
endforeach()
# UART 视觉测试也复用生产逻辑端口转接层。
foreach(target IN ITEMS uart_stream_test uart_tx_callers_test)
  target_sources(${target} PRIVATE ../../framework/platform/mc02/bsp/bindings/platform_uart_stm32.c ../../framework/platform/mc02/bsp/bindings/platform_uart_tx_stm32.c
    ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c)
  target_include_directories(${target} PRIVATE ${MC02_TEST_BSP_OS_INCLUDES})
  mc02_apply_format_diagnostics(${target}) # 后追加的适配源码也执行格式检查。
endforeach()

add_test(NAME production_can_tx_completed_slot_reuse COMMAND lk_motor_bsp_can_test tx-completed-slot-reuse)

target_compile_definitions(commissioning_gimbal_cycle_test PRIVATE MC02_PROFILE_COMMISSIONING=1 MC02_PROFILE_COMMISSIONING_GIMBAL=1)
target_include_directories(commissioning_gimbal_cycle_test PRIVATE ${MC02_TEST_APPLICATION_CMD_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES})
add_test(NAME production_commissioning_gimbal_motor_cycle COMMAND commissioning_gimbal_cycle_test comm)

# 整车控制与电机计算共用2ms任务；过期入口和完成超期都必须先撤销整车目标。
target_compile_definitions(commissioning_vehicle_cycle_test PRIVATE MC02_PROFILE_COMMISSIONING=1
    MC02_PROFILE_COMMISSIONING_GIMBAL=1 MC02_PROFILE_COMMISSIONING_VEHICLE=1)
add_test(NAME production_commissioning_vehicle_motor_cycle COMMAND commissioning_vehicle_cycle_test comm)
foreach(scenario IN ITEMS finish-error budget-error skip-release pre-work-deadline pre-work-budget pre-work-clock)
    add_test(NAME production_commissioning_vehicle_motor_${scenario} COMMAND commissioning_vehicle_cycle_test comm ${scenario})
endforeach()

add_test(NAME production_gimbal_three_axis_smc_selection COMMAND gimbal_three_axis_test smc)

add_executable(gimbal_smc_test gimbal_smc_test.c ../../framework/modules/control/gimbal_smc.c)
target_include_directories(gimbal_smc_test PRIVATE . ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES})
target_compile_options(gimbal_smc_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(gimbal_smc_test PRIVATE m)
add_test(NAME production_gimbal_smc_continuity COMMAND gimbal_smc_test)

add_test(NAME production_dji_loader_test_role COMMAND motor_single_safety_test single-loader-test-role)
add_test(NAME production_dji_loader_test_denied COMMAND motor_single_safety_test single-loader-test-denied)
get_target_property(loader_remote_sources remote_control_test SOURCES)
get_target_property(loader_remote_includes remote_control_test INCLUDE_DIRECTORIES)
get_target_property(loader_remote_definitions remote_control_test COMPILE_DEFINITIONS)
add_executable(loader_remote_test ${loader_remote_sources})
target_include_directories(loader_remote_test PRIVATE ${loader_remote_includes})
target_compile_definitions(loader_remote_test PRIVATE ${loader_remote_definitions} MC02_PROFILE_COMMISSIONING_LOADER=1)
target_link_libraries(loader_remote_test PRIVATE m)
add_test(NAME production_loader_remote_stop_channel COMMAND loader_remote_test loader-stop-channel)

add_executable(commissioning_loader_test commissioning_loader_test.c ../../application/cmd/commissioning/commissioning_loader.c)
target_include_directories(commissioning_loader_test PRIVATE ${vehicle_command_includes})
target_compile_definitions(commissioning_loader_test PRIVATE ONE_BOARD=1 MC02_CONFIG_GENERATED=1 MC02_PROFILE_COMMISSIONING_LOADER=1)
target_compile_options(commissioning_loader_test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(commissioning_loader_test PRIVATE m)
add_test(NAME production_commissioning_loader_manual_safety COMMAND commissioning_loader_test)

# 后追加目标也必须执行与生产入口相同的格式诊断。
foreach(target IN ITEMS gimbal_smc_test loader_remote_test commissioning_loader_test)
    mc02_apply_format_diagnostics(${target})
endforeach()

add_test(NAME production_shooter_direction_unconfirmed COMMAND shoot_freshness_test unconfirmed-direction)

# 独立摩擦轮入口使用真实命令逻辑，边界硬件由测试替身提供。
add_executable(commissioning_friction_test commissioning_friction_test.c ../../application/cmd/commissioning/commissioning_friction.c)
target_include_directories(commissioning_friction_test PRIVATE ${vehicle_command_includes})
target_compile_definitions(commissioning_friction_test PRIVATE ONE_BOARD=1 MC02_CONFIG_GENERATED=1 MC02_PROFILE_COMMISSIONING_FRICTION=1)
target_compile_options(commissioning_friction_test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(commissioning_friction_test PRIVATE m)
mc02_apply_format_diagnostics(commissioning_friction_test)
add_test(NAME production_commissioning_friction_manual_safety COMMAND commissioning_friction_test)
add_test(NAME production_commissioning_friction_partial_startup COMMAND commissioning_friction_test partial)
add_executable(friction_remote_test ${loader_remote_sources})
target_include_directories(friction_remote_test PRIVATE ${loader_remote_includes})
target_compile_definitions(friction_remote_test PRIVATE ${loader_remote_definitions} MC02_PROFILE_COMMISSIONING_FRICTION=1)
target_link_libraries(friction_remote_test PRIVATE m)
mc02_apply_format_diagnostics(friction_remote_test)
add_test(NAME production_friction_remote_stop_channel COMMAND friction_remote_test friction-stop-channel)

add_test(NAME production_dji_friction_test_role COMMAND motor_single_safety_test single-friction-test-role)

add_test(NAME production_friction_remote_master_stop COMMAND friction_remote_test friction-master-stop)

# 复用既有HAL替身，测试真实两组周期帧和第二次发送的期限检查。
add_executable(friction_pair_dispatch_test dm_motor_test.c ${MC02_HOST_DM_SOURCES}
  ../../framework/platform/mc02/bsp/can/bsp_can.c ../../framework/platform/mc02/bsp/adapters/platform_dispatch_stm32.c ${MC02_HOST_DAEMON_SOURCES})
target_include_directories(friction_pair_dispatch_test PRIVATE ${dm_dispatch_includes})
target_compile_definitions(friction_pair_dispatch_test PRIVATE DM_TEST_GIMBAL_DISPATCH=1 MC02_PROFILE_COMMISSIONING_FRICTION=1)
target_compile_options(friction_pair_dispatch_test PRIVATE -Wall -Wextra -Werror -Wno-type-limits -ffunction-sections -fdata-sections)
target_link_options(friction_pair_dispatch_test PRIVATE -Wl,--gc-sections)
mc02_apply_format_diagnostics(friction_pair_dispatch_test)
add_test(NAME production_friction_pair_can_dispatch COMMAND friction_pair_dispatch_test friction-pair)

# 同一生产入口以联动宏构建，验证第三台拨弹电机和独立许可。
add_executable(commissioning_shooter_test commissioning_friction_test.c ../../application/cmd/commissioning/commissioning_friction.c)
target_include_directories(commissioning_shooter_test PRIVATE ${vehicle_command_includes})
target_compile_definitions(commissioning_shooter_test PRIVATE ONE_BOARD=1 MC02_CONFIG_GENERATED=1 MC02_PROFILE_COMMISSIONING_FRICTION=1 MC02_PROFILE_COMMISSIONING_SHOOTER=1)
target_compile_options(commissioning_shooter_test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(commissioning_shooter_test PRIVATE m)
mc02_apply_format_diagnostics(commissioning_shooter_test)
add_test(NAME production_commissioning_shooter_interlocks_brake COMMAND commissioning_shooter_test)
add_test(NAME production_commissioning_shooter_loader_startup_failure COMMAND commissioning_shooter_test partial-loader)

add_test(NAME production_dji_shooter_test_role COMMAND motor_single_safety_test single-shooter-test-role)

# 新整车输入矩阵复用真实规划和已验收发射引擎，不连接探针。
add_executable(integrated_rc_mode_test integrated_rc_mode_test.c ../../application/cmd/vehicle/integrated_rc_mode.c)
target_include_directories(integrated_rc_mode_test PRIVATE ${MC02_TEST_APPLICATION_CMD_INCLUDES})
target_compile_options(integrated_rc_mode_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_integrated_rc_modes COMMAND integrated_rc_mode_test)

add_executable(integrated_shooter_test integrated_shooter_test.c ../../application/cmd/commissioning/commissioning_friction.c)
target_include_directories(integrated_shooter_test PRIVATE ${vehicle_command_includes})
target_compile_definitions(integrated_shooter_test PRIVATE ONE_BOARD=1 MC02_CONFIG_GENERATED=1 MC02_PROFILE_COMMISSIONING_INTEGRATED=1 MC02_PROFILE_COMMISSIONING_SHOOTER=1)
target_compile_options(integrated_shooter_test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(integrated_shooter_test PRIVATE m)
add_test(NAME production_integrated_shooter_external COMMAND integrated_shooter_test)
add_executable(integrated_vision_shooter_test integrated_shooter_test.c ../../application/cmd/commissioning/commissioning_friction.c)
target_include_directories(integrated_vision_shooter_test PRIVATE ${vehicle_command_includes})
target_compile_definitions(integrated_vision_shooter_test PRIVATE ONE_BOARD=1 MC02_CONFIG_GENERATED=1 MC02_PROFILE_COMMISSIONING_INTEGRATED=1 MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION=1 MC02_PROFILE_COMMISSIONING_SHOOTER=1)
target_compile_options(integrated_vision_shooter_test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(integrated_vision_shooter_test PRIVATE m)
add_test(NAME production_integrated_vision_shooter COMMAND integrated_vision_shooter_test)
add_executable(commissioning_integrated_cmd_test commissioning_integrated_cmd_test.c
    ../../application/cmd/vehicle/commissioning_integrated_cmd.c ../../application/cmd/vehicle/integrated_rc_mode.c
    ../../application/cmd/vehicle/commissioning_vehicle_plan.c ../../application/gimbal/gimbal_input_validation.c
    ${MC02_HOST_SENTINEL_CONFIG_DIR}/gimbal_input.c
    ../../application/gimbal/gimbal_follow.c ../../framework/modules/input/std_cmd.c ../../framework/modules/input/std_cmd_remote.c)
target_include_directories(commissioning_integrated_cmd_test PRIVATE ${vehicle_command_includes} ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES})
target_compile_definitions(commissioning_integrated_cmd_test PRIVATE ONE_BOARD=1 MC02_CONFIG_GENERATED=1 MC02_PROFILE_COMMISSIONING_INTEGRATED=1 MC02_PROFILE_COMMISSIONING_SHOOTER=1 MC02_PROFILE_COMMISSIONING_VEHICLE=1 MC02_PROFILE_COMMISSIONING_GIMBAL=1 MC02_PROFILE_COMMISSIONING_CHASSIS=1)
target_compile_options(commissioning_integrated_cmd_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(commissioning_integrated_cmd_test PRIVATE m)
add_test(NAME production_integrated_vehicle_command COMMAND commissioning_integrated_cmd_test)
add_executable(commissioning_integrated_vision_cmd_test commissioning_integrated_cmd_test.c
    ../../application/cmd/vehicle/commissioning_integrated_cmd.c ../../application/cmd/vehicle/integrated_rc_mode.c
    ../../application/cmd/vehicle/commissioning_vehicle_plan.c ../../application/gimbal/gimbal_input_validation.c
    ${MC02_HOST_SENTINEL_CONFIG_DIR}/gimbal_input.c
    ../../application/gimbal/gimbal_follow.c ../../framework/modules/input/std_cmd.c
    ../../framework/modules/input/std_cmd_remote.c ../../application/vision/vision_control.c)
target_include_directories(commissioning_integrated_vision_cmd_test PRIVATE ${vehicle_command_includes} ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES})
target_compile_definitions(commissioning_integrated_vision_cmd_test PRIVATE ONE_BOARD=1 MC02_CONFIG_GENERATED=1 MC02_PROFILE_COMMISSIONING_INTEGRATED=1 MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION=1 MC02_PROFILE_COMMISSIONING_SHOOTER=1 MC02_PROFILE_COMMISSIONING_VEHICLE=1 MC02_PROFILE_COMMISSIONING_GIMBAL=1 MC02_PROFILE_COMMISSIONING_CHASSIS=1)
target_compile_options(commissioning_integrated_vision_cmd_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(commissioning_integrated_vision_cmd_test PRIVATE m)
add_test(NAME production_integrated_vision_command COMMAND commissioning_integrated_vision_cmd_test)
add_executable(commissioning_vision_gimbal_cmd_test commissioning_vision_gimbal_cmd_test.c
    ../../application/cmd/commissioning/commissioning_vision_gimbal_cmd.c
    ../../application/vision/vision_control.c ../../framework/modules/remote/remote_safety.c)
target_include_directories(commissioning_vision_gimbal_cmd_test PRIVATE
    ${vehicle_command_includes} ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES})
target_compile_definitions(commissioning_vision_gimbal_cmd_test PRIVATE
    ONE_BOARD=1 MC02_CONFIG_GENERATED=1 MC02_PROFILE_COMMISSIONING_GIMBAL=1
    MC02_PROFILE_COMMISSIONING_VISION_GIMBAL=1)
target_compile_options(commissioning_vision_gimbal_cmd_test PRIVATE
    -Wall -Wextra -Werror -fno-fast-math)
mc02_apply_format_diagnostics(commissioning_vision_gimbal_cmd_test)
target_link_libraries(commissioning_vision_gimbal_cmd_test PRIVATE m)
add_test(NAME production_vision_gimbal_command COMMAND commissioning_vision_gimbal_cmd_test)
add_test(NAME production_dji_integrated_test_roles COMMAND motor_single_safety_test single-integrated-test-role)

add_executable(integrated_remote_test ${loader_remote_sources})
target_include_directories(integrated_remote_test PRIVATE ${loader_remote_includes})
target_compile_definitions(integrated_remote_test PRIVATE ${loader_remote_definitions} MC02_PROFILE_COMMISSIONING_INTEGRATED=1 MC02_STD_CMD_ADAPTER_TEST=1)
target_link_libraries(integrated_remote_test PRIVATE m)
add_test(NAME production_integrated_remote_channels COMMAND integrated_remote_test integrated-switches)

get_target_property(integrated_gimbal_sources gimbal_three_axis_test SOURCES)
get_target_property(integrated_gimbal_includes gimbal_three_axis_test INCLUDE_DIRECTORIES)
add_executable(integrated_gimbal_test ${integrated_gimbal_sources})
target_include_directories(integrated_gimbal_test BEFORE PRIVATE gimbal_mode_fakes)
target_include_directories(integrated_gimbal_test PRIVATE ${integrated_gimbal_includes} ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES})
target_compile_definitions(integrated_gimbal_test PRIVATE MC02_PROFILE_BENCH_SAFE=1 ONE_BOARD=1 MC02_HOST_TEST=1 MC02_PROFILE_COMMISSIONING_INTEGRATED=1)
target_compile_options(integrated_gimbal_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(integrated_gimbal_test PRIVATE m)
add_test(NAME production_integrated_gimbal_base_compensation COMMAND integrated_gimbal_test base-compensation)
add_test(NAME production_integrated_gimbal_smc COMMAND integrated_gimbal_test smc)
add_test(NAME production_integrated_gimbal_bounded_feedback COMMAND integrated_gimbal_test bounded-feedback) # 间断后新鲜单圈反馈不依赖多圈标志。

get_target_property(integrated_dispatch_sources friction_pair_dispatch_test SOURCES)
add_executable(integrated_quad_dispatch_test ${integrated_dispatch_sources})
target_include_directories(integrated_quad_dispatch_test PRIVATE ${dm_dispatch_includes})
target_compile_definitions(integrated_quad_dispatch_test PRIVATE DM_TEST_GIMBAL_DISPATCH=1 MC02_PROFILE_COMMISSIONING_INTEGRATED=1 MC02_PROFILE_COMMISSIONING_GIMBAL=1)
target_compile_options(integrated_quad_dispatch_test PRIVATE -Wall -Wextra -Werror -Wno-type-limits -ffunction-sections -fdata-sections)
target_link_options(integrated_quad_dispatch_test PRIVATE -Wl,--gc-sections)
add_test(NAME production_integrated_quad_can_dispatch COMMAND integrated_quad_dispatch_test integrated-quad)
foreach(target IN ITEMS integrated_rc_mode_test integrated_shooter_test commissioning_integrated_cmd_test integrated_remote_test integrated_gimbal_test integrated_quad_dispatch_test)
    mc02_apply_format_diagnostics(${target})
endforeach()

# 只读观察器与生产SP流一起验证；不链接任何执行器实现。
add_executable(vision_protocol_observer_test vision_protocol_observer_test.c
  ../../application/diagnostics/vision/vision_protocol_observer.c ../../framework/modules/communication/vision/vision_protocol.c)
target_include_directories(vision_protocol_observer_test PRIVATE ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES})
target_link_libraries(vision_protocol_observer_test PRIVATE mc02_software_crc m)
target_compile_options(vision_protocol_observer_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
add_test(NAME production_vision_protocol_observer COMMAND vision_protocol_observer_test)
set_tests_properties(production_vision_protocol_observer PROPERTIES TIMEOUT 10)
# 原有USB生产链路测试同时检查诊断钩子，UART和V2目标仍走默认路径。
target_sources(crc_protocol_test PRIVATE ../../application/diagnostics/vision/vision_protocol_observer.c)
target_compile_definitions(crc_protocol_test PRIVATE MC02_BENCH_PROTOCOL_OBSERVER=1)
mc02_apply_format_diagnostics(crc_protocol_test)

add_test(NAME protocol_observer_readback_decoder COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_protocol_observer_read.py)
set_tests_properties(protocol_observer_readback_decoder PROPERTIES TIMEOUT 10)

mc02_apply_format_diagnostics(vision_protocol_observer_test) # 新目标也执行仓库统一格式检查。

# 同名配置能通过编译，不代表实际读入了本分支的参数。Ninja 保留逐对象头依赖。
if(CMAKE_GENERATOR STREQUAL "Ninja")
  add_test(NAME production_vehicle_config_origin COMMAND ${Python3_EXECUTABLE}
    "${MC02_REPO_ROOT}/tools/workflow/check_config_inputs.py" --host --build-dir "${CMAKE_BINARY_DIR}")
endif()
