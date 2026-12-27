# 人工输入适配直接编译生产纯C实现，Release也用显式检查验证失败输出和期限。
add_executable(std_cmd_test framework/input/std_cmd_test.c ../../framework/modules/input/std_cmd.c)
add_executable(std_cmd_remote_test framework/input/std_cmd_remote_test.c ../../framework/modules/input/std_cmd.c
  ../../framework/modules/input/std_cmd_remote.c) # 使用人工测试配置验证遥控来源转换。
target_include_directories(std_cmd_remote_test PRIVATE . ../../framework/modules/input ${MC02_TEST_MODULES_REMOTE_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_options(std_cmd_remote_test PRIVATE -Wall -Wextra -Werror)
if(UNIX)
  target_link_libraries(std_cmd_remote_test PRIVATE m)
endif()
add_test(NAME production_std_cmd_remote_adapter COMMAND std_cmd_remote_test)
add_executable(robot_manual_motion_test application/robot_manual_motion_test.c ../../application/cmd/robot_manual_motion.c) # 使用生产单位转换。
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
add_executable(robot_control_policy_test framework/safety/robot_control_policy_test.c ../../framework/runtime/safety/robot_control_policy.c)
target_include_directories(robot_control_policy_test PRIVATE ../../framework/runtime/safety)
target_compile_features(robot_control_policy_test PRIVATE c_std_11)
target_compile_options(robot_control_policy_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_robot_control_policy COMMAND robot_control_policy_test)
add_executable(can_recovery_test framework/safety/can_recovery_test.c ../../framework/runtime/safety/can_recovery.c) # 使用生产恢复计算。
target_include_directories(can_recovery_test PRIVATE ../../framework/runtime/safety) # 只依赖框架公开头。
target_compile_features(can_recovery_test PRIVATE c_std_11) # 按项目 C 接口编译。
target_compile_options(can_recovery_test PRIVATE -Wall -Wextra -Werror) # 测试也拒绝编译警告。
add_test(NAME production_can_recovery_policy COMMAND can_recovery_test) # 覆盖反馈、故障及序号回绕。
set_tests_properties(production_robot_control_policy PROPERTIES TIMEOUT 10)
# 使用 FreeRTOS 状态替身运行生产调度批次，检查重复开始和退出。
add_executable(platform_task_batch_test platform/platform_task_batch_test.c ../../framework/platform/rtos/freertos/platform_task_batch_freertos.c)
target_include_directories(platform_task_batch_test BEFORE PRIVATE fakes/task_batch . ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(platform_task_batch_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_task_batch COMMAND platform_task_batch_test)
add_executable(platform_periodic_test platform/platform_periodic_test.c
  ../../framework/runtime/tasks/platform_periodic.c # 生产固定周期算法。
  ../../framework/platform/rtos/freertos/platform_periodic_freertos.c) # 生产等待适配，测试替换底层 RTOS 调用。
target_include_directories(platform_periodic_test BEFORE PRIVATE fakes/task_batch . ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(platform_periodic_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_periodic_wait COMMAND platform_periodic_test)
set_tests_properties(production_platform_periodic_wait PROPERTIES TIMEOUT 10)
add_executable(platform_periodic_tim5_test platform/platform_periodic_tim5_test.c
  ../../framework/runtime/tasks/platform_periodic.c # 使用生产拍点计算。
  ../../framework/platform/mc02/bsp/adapters/platform_periodic_tim5_stm32.c) # 使用生产硬件唤醒逻辑，替换寄存器与 RTOS。
target_include_directories(platform_periodic_tim5_test BEFORE PRIVATE fakes/periodic_tim5 . ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(platform_periodic_tim5_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_periodic_tim5 COMMAND platform_periodic_tim5_test)
set_tests_properties(production_platform_periodic_tim5 PROPERTIES TIMEOUT 10)
set_tests_properties(production_platform_task_batch PROPERTIES TIMEOUT 10)

# 直接编译日志 STM32 端口，用替身核对启动批次中的静态任务创建。
add_executable(log_port_startup_test framework/runtime/log_port_startup_test.c ../../framework/platform/mc02/bsp/log/bsp_log_port_stm32.c)
target_include_directories(log_port_startup_test BEFORE PRIVATE fakes/log_port)
target_include_directories(log_port_startup_test PRIVATE . ${MC02_TEST_BSP_LOG_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES})
target_compile_options(log_port_startup_test PRIVATE -Wall -Wextra -Werror -ffunction-sections -fdata-sections)
target_link_options(log_port_startup_test PRIVATE -Wl,--gc-sections)
foreach(context before batch critical-open critical-masked critical-runtime)
  add_test(NAME production_log_port_startup_${context} COMMAND log_port_startup_test ${context})
  set_tests_properties(production_log_port_startup_${context} PROPERTIES TIMEOUT 10)
endforeach()
# 直接执行生产启动协调器，通过独立进程注入设备、任务和放行失败。
add_executable(robot_power_test framework/runtime/robot_power_test.c ../../framework/runtime/supervision/robot_power.c ../../framework/runtime/can/robot_can_capacity.c
  ../../framework/runtime/composition/module_plan.c ../../framework/platform/mc02/bsp/adapters/platform_power_stm32.c)
target_include_directories(robot_power_test BEFORE PRIVATE fakes/power_stage .)
target_include_directories(robot_power_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ../../framework/platform/mc02/bsp/safety ../../framework/runtime/safety)
target_compile_definitions(robot_power_test PRIVATE MC02_PROFILE_ROBOT=1)
target_compile_options(robot_power_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario IN ITEMS all-off success before-aux-failure before-core-failure readback-failure after-aux-failure after-core-failure prior-aux-failure shutdown-before-module estop fault invalid-plan preflight-rejected preflight-shared preflight-invalid before-dependent-failure)
  add_test(NAME production_robot_power_${scenario} COMMAND robot_power_test ${scenario})
endforeach()
add_executable(platform_power_bench_test platform/platform_power_bench_test.c ../../framework/platform/mc02/bsp/adapters/platform_power_stm32.c)
add_executable(uart_irq_test platform/uart_irq_test.c ../../framework/platform/mc02/bsp/bindings/platform_uart_irq_stm32.c)
target_include_directories(uart_irq_test BEFORE PRIVATE fakes/uart_irq . ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_options(uart_irq_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_uart_irq_lifecycle COMMAND uart_irq_test)
add_executable(uart_msp_test platform/uart_msp_test.c ../../framework/platform/mc02/cubemx/Core/Src/usart.c)
target_include_directories(uart_msp_test BEFORE PRIVATE fakes/uart_msp . ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_options(uart_msp_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_uart_msp_failure_cleanup COMMAND uart_msp_test)
add_executable(adc_msp_test platform/adc_msp_test.c ../../framework/platform/mc02/cubemx/Core/Src/adc.c)
target_include_directories(adc_msp_test BEFORE PRIVATE fakes/adc_msp .)
target_compile_options(adc_msp_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_adc_msp_failure_cleanup COMMAND adc_msp_test)
add_executable(adc_calibration_test platform/adc_calibration_test.c ../../framework/platform/mc02/bsp/adc/bsp_adc_calibration.c)
target_include_directories(adc_calibration_test BEFORE PRIVATE fakes/adc_calibration . ../../framework/platform/mc02/bsp/adc)
target_compile_options(adc_calibration_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_adc_calibration_deadline COMMAND adc_calibration_test)
set_tests_properties(production_adc_calibration_deadline PROPERTIES TIMEOUT 10)
add_executable(i2c_msp_test platform/i2c_msp_test.c ../../framework/platform/mc02/bsp/i2c/i2c2_stm32.c)
target_include_directories(i2c_msp_test BEFORE PRIVATE fakes/i2c_msp .)
target_compile_options(i2c_msp_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_i2c_msp_interrupt_lifecycle COMMAND i2c_msp_test)
set_tests_properties(production_i2c_msp_interrupt_lifecycle PROPERTIES TIMEOUT 10)
add_executable(dma_init_test platform/dma_init_test.c ../../framework/platform/mc02/cubemx/Core/Src/dma.c)
target_include_directories(dma_init_test BEFORE PRIVATE fakes/dma_init .)
target_compile_options(dma_init_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_dma_init_without_unregistered_irqs COMMAND dma_init_test)
target_include_directories(platform_power_bench_test BEFORE PRIVATE fakes/power_stage . ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_definitions(platform_power_bench_test PRIVATE MC02_PROFILE_BENCH_SAFE=1)
target_compile_options(platform_power_bench_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_power_bench_disabled COMMAND platform_power_bench_test)
add_executable(robot_param_guard_test framework/runtime/robot_param_guard_test.c ../../framework/runtime/supervision/robot_param_guard.c)
target_include_directories(robot_param_guard_test BEFORE PRIVATE fakes/param_guard fakes/ins_heater_degraded .)
target_include_directories(robot_param_guard_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_definitions(robot_param_guard_test PRIVATE MC02_CONFIG_GENERATED=1)
target_compile_options(robot_param_guard_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario IN ITEMS success degraded heater-refused monitor-refused deadline write-failed reentrant)
  add_test(NAME production_robot_param_guard_${scenario} COMMAND robot_param_guard_test ${scenario})
endforeach()
add_executable(robot_startup_test framework/runtime/robot_startup_test.c ../../framework/runtime/startup/robot_startup.c)
add_test(NAME production_robot_startup_rollback_failure COMMAND robot_startup_test rollback-failure) # 验证资源回退失败时立即关断。
add_test(NAME production_robot_startup_can_diagnostic COMMAND robot_startup_test can-diagnostic) # 诊断失败产生辅助事件。
target_include_directories(robot_startup_test BEFORE PRIVATE fakes/ins_startup fakes/task_creation)
target_include_directories(robot_startup_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ../../framework/runtime/monitoring
  ${MC02_TEST_BSP_OS_INCLUDES} ../../framework/platform/mc02/bsp/watchdog)
target_compile_definitions(robot_startup_test PRIVATE MC02_CONFIG_GENERATED=1 MC02_FEATURE_IMU=1)
target_compile_options(robot_startup_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario IN ITEMS success disabled aux core application no-scheduler can-core batch-begin tasks batch-end watchdog release)
  add_test(NAME production_robot_startup_${scenario} COMMAND robot_startup_test ${scenario})
  set_tests_properties(production_robot_startup_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
# 使用生产 INS 启动步骤和温控故障分类，分别注入核心／辅助故障。
add_executable(ins_startup_test framework/runtime/ins_startup_test.c ../../framework/runtime/startup/ins_startup.c
  ../../framework/runtime/tasks/robot_task_create.c)
target_include_directories(ins_startup_test BEFORE PRIVATE fakes/ins_startup fakes/task_creation)
target_include_directories(ins_startup_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ../../framework/runtime/monitoring
  ../../framework/runtime/monitoring ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES})
target_compile_definitions(ins_startup_test PRIVATE MC02_CONFIG_GENERATED=1 MC02_PROFILE_BENCH_SAFE=1)
target_compile_options(ins_startup_test PRIVATE -Wall -Wextra -Werror -ffunction-sections -fdata-sections)
target_link_options(ins_startup_test PRIVATE -Wl,--gc-sections)
foreach(scenario success imu-core imu-aux heater-core heater-aux heater-disabled)
  add_test(NAME production_ins_startup_${scenario} COMMAND ins_startup_test ${scenario})
  set_tests_properties(production_ins_startup_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
add_executable(robot_monitor_plan_test framework/runtime/robot_monitor_plan_test.c ../../framework/runtime/tasks/robot_monitor_plan.c
  ../../framework/runtime/composition/module_plan.c
  ../../framework/runtime/tasks/platform_periodic.c) # 复用固件启动时的精度和容量判断。
target_include_directories(robot_monitor_plan_test BEFORE PRIVATE fakes/task_creation)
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
  add_executable(${target} framework/runtime/robot_task_cycle_test.c ../../framework/runtime/tasks/robot_task.c
    ../../framework/runtime/tasks/robot_monitor_plan.c)
  target_include_directories(${target} PRIVATE fakes/task_creation . ${MC02_TEST_APPLICATION_INCLUDES}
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
add_executable(robot_chassis_monitor_test framework/runtime/robot_monitor_plan_test.c ../../framework/runtime/tasks/robot_monitor_plan.c
  ../../framework/runtime/composition/module_plan.c ../../framework/runtime/tasks/platform_periodic.c)
add_executable(robot_chassis_create_test framework/runtime/robot_task_create_test.c ../../framework/runtime/tasks/robot_task_create.c)
add_executable(robot_chassis_cycle_test framework/runtime/robot_task_cycle_test.c ../../framework/runtime/tasks/robot_task.c)
foreach(target IN ITEMS robot_chassis_monitor_test robot_chassis_create_test robot_chassis_cycle_test)
  target_include_directories(${target} PRIVATE fakes/task_creation . ${MC02_TEST_APPLICATION_INCLUDES} ../../framework/runtime/monitoring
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
add_executable(fdcan_msp_test platform/fdcan_msp_test.c ../../framework/platform/mc02/cubemx/Core/Src/fdcan.c)
target_include_directories(fdcan_msp_test BEFORE PRIVATE fakes/fdcan_msp .)
target_compile_options(fdcan_msp_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_fdcan_msp_shared_clock COMMAND fdcan_msp_test)
set_tests_properties(production_fdcan_msp_shared_clock PROPERTIES TIMEOUT 10)
# 使用可控周期计数检查启动前固定期限和计数停止时的退出。
add_executable(platform_clock_guard_test platform/platform_clock_guard_test.c ../../framework/runtime/startup/platform_clock_guard.c)
target_include_directories(platform_clock_guard_test PRIVATE . ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(platform_clock_guard_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_clock_guard COMMAND platform_clock_guard_test)
set_tests_properties(production_platform_clock_guard PROPERTIES TIMEOUT 10)
# 用 HAL 和复位替身直接运行生产 H723 时钟适配器；测试缩短计数上限。
add_executable(clock_startup_test platform/clock_startup_test.c ../../framework/platform/mc02/bsp/startup/platform_clock_startup_stm32.c
  ../../framework/runtime/startup/platform_clock_guard.c ../../framework/runtime/startup/platform_startup_wait.c)
target_include_directories(clock_startup_test BEFORE PRIVATE fakes/clock_startup .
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
add_executable(platform_startup_wait_test platform/platform_startup_wait_test.c
  ../../framework/runtime/startup/platform_startup_wait.c)
target_include_directories(platform_startup_wait_test PRIVATE . ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(platform_startup_wait_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_startup_wait COMMAND platform_startup_wait_test)
set_tests_properties(production_platform_startup_wait PROPERTIES TIMEOUT 10)
# 使用生产共享 EXTI 入口与 HAL 待处理位模型验证逐引脚派发。
add_executable(exti_group_test platform/exti_group_test.c ../../framework/platform/mc02/bsp/adapters/platform_exti_stm32.c)
target_include_directories(exti_group_test BEFORE PRIVATE fakes/exti .)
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
  add_executable(feature_startup_${feature_case}_test platform/feature_startup_test.c
    ../../framework/platform/mc02/bsp/startup/platform_feature_startup.c)
  target_include_directories(feature_startup_${feature_case}_test BEFORE PRIVATE
    fakes/feature_startup . ${MC02_TEST_BSP_BOARD_INCLUDES})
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
  add_executable(power_gpio_${power_profile}_test platform/mc02/power_gpio_test.c ../../framework/platform/mc02/cubemx/Core/Src/gpio.c)
  target_include_directories(power_gpio_${power_profile}_test BEFORE PRIVATE fakes/power_gpio .)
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
add_executable(platform_spi_registration_test platform/platform_spi_registration_test.c
  ../../framework/platform/mc02/bsp/adapters/platform_spi_register_stm32.c ../../framework/platform/mc02/bsp/bindings/board_spi_stm32.c
  ../../framework/platform/mc02/bsp/bindings/board_gpio_stm32.c)
target_include_directories(platform_spi_registration_test BEFORE PRIVATE fakes/spi_registration fakes/ins_filter
  . ${MC02_TEST_BSP_BOARD_INCLUDES} ${MC02_TEST_BSP_DWT_INCLUDES} ../../framework/modules/sensors/bmi088)
target_compile_options(platform_spi_registration_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_spi_registration COMMAND platform_spi_registration_test)
set_tests_properties(production_platform_spi_registration PROPERTIES TIMEOUT 10)
add_executable(runtime_stats_test framework/runtime/runtime_stats_test.c ../../framework/runtime/monitoring/runtime_stats.c)
target_include_directories(runtime_stats_test PRIVATE . ../../framework/runtime/monitoring
  ${MC02_TEST_APPLICATION_INCLUDES} ../../framework/runtime/monitoring ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES} ../../framework/platform/mc02/bsp/observation ${MC02_TEST_BSP_DWT_INCLUDES})
target_compile_options(runtime_stats_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_runtime_stats_publication COMMAND runtime_stats_test)
set_tests_properties(production_runtime_stats_publication PROPERTIES TIMEOUT 10)

# 使用可控的任务后端验证真实启动计划，失败不启动真实线程。
add_executable(robot_task_create_test framework/runtime/robot_task_create_test.c ../../framework/runtime/tasks/robot_task_create.c)
target_include_directories(robot_task_create_test PRIVATE fakes/task_creation . ${MC02_TEST_APPLICATION_INCLUDES}
  ../../framework/runtime/monitoring ../../framework/runtime/monitoring ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES})
target_compile_definitions(robot_task_create_test PRIVATE MC02_CONFIG_GENERATED=1 MC02_PROFILE_BENCH_SAFE=1)
target_compile_options(robot_task_create_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario IN ITEMS normal core-ins aux-ins aux-ins-monitor-fail disabled-ins disabled-ins-monitor-fail core-motor core-daemon core-robot aux-ui core-ui disabled-ui
    aux-stats uart event no-event log core-log heater-core heater-aux)
  add_test(NAME production_task_creation_${scenario} COMMAND robot_task_create_test ${scenario})
  set_tests_properties(production_task_creation_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
# 使用机器人配置单独检查 HT 独立任务的创建结果如何进入整车故障。
add_executable(robot_ht_task_create_test framework/runtime/robot_task_create_test.c ../../framework/runtime/tasks/robot_task_create.c)
target_include_directories(robot_ht_task_create_test PRIVATE fakes/task_creation . ${MC02_TEST_APPLICATION_INCLUDES}
  ../../framework/runtime/monitoring ../../framework/runtime/monitoring ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES})
target_compile_definitions(robot_ht_task_create_test PRIVATE MC02_CONFIG_GENERATED=1
  MC02_SELECTED_DRIVER_HT=1 TEST_HT_TASK=1)
target_compile_options(robot_ht_task_create_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario IN ITEMS normal ht-failure core-ins)
  add_test(NAME production_ht_task_creation_${scenario} COMMAND robot_ht_task_create_test ${scenario})
  set_tests_properties(production_ht_task_creation_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
