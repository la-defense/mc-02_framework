include(CTest)

# 验证周期维护入口各自只调用其板级后端。
add_executable(platform_maintenance_test platform/platform_maintenance_test.c
  ../../framework/platform/mc02/bsp/adapters/platform_maintenance_stm32.c)
target_include_directories(platform_maintenance_test BEFORE PRIVATE fakes/platform_maintenance)
target_include_directories(platform_maintenance_test PRIVATE ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_definitions(platform_maintenance_test PRIVATE TEST_ADC_SELECTED=1) # 默认兼容路径继续更新 ADC。
target_compile_options(platform_maintenance_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_maintenance_dispatch COMMAND platform_maintenance_test)
set_tests_properties(production_platform_maintenance_dispatch PROPERTIES TIMEOUT 10)

# 分别编译已选和未选 ADC 的生产维护入口，验证未选资源没有周期调用。
foreach(adc_selected IN ITEMS 0 1)
  add_executable(platform_maintenance_adc_${adc_selected}_test platform/platform_maintenance_test.c
    ../../framework/platform/mc02/bsp/adapters/platform_maintenance_stm32.c)
  target_include_directories(platform_maintenance_adc_${adc_selected}_test BEFORE PRIVATE fakes/platform_maintenance)
  target_include_directories(platform_maintenance_adc_${adc_selected}_test PRIVATE ${MC02_TEST_BSP_OS_INCLUDES})
  target_compile_definitions(platform_maintenance_adc_${adc_selected}_test PRIVATE
    MC02_CONFIG_GENERATED=1 MC02_FEATURE_ADC=${adc_selected} TEST_ADC_SELECTED=${adc_selected})
  target_compile_options(platform_maintenance_adc_${adc_selected}_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME production_platform_maintenance_adc_${adc_selected}
    COMMAND platform_maintenance_adc_${adc_selected}_test)
endforeach()


# 对生成配置的 ADC 平台适配器验证绑定与实际读取行为。
foreach(adc_selected IN ITEMS 0 1)
  add_executable(platform_adc_selection_${adc_selected}_test platform/platform_adc_selection_test.c
    ../../framework/platform/mc02/bsp/adapters/platform_adc_stm32.c)
  target_include_directories(platform_adc_selection_${adc_selected}_test PRIVATE
    . ${MC02_TEST_BSP_BOARD_INCLUDES} ../../framework/platform/mc02/bsp/adc fakes/platform_maintenance)
  target_compile_definitions(platform_adc_selection_${adc_selected}_test PRIVATE
    MC02_CONFIG_GENERATED=1 MC02_FEATURE_ADC=${adc_selected} TEST_ADC_SELECTED=${adc_selected})
  target_compile_options(platform_adc_selection_${adc_selected}_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME production_platform_adc_selection_${adc_selected}
    COMMAND platform_adc_selection_${adc_selected}_test)
endforeach()

# 只用替身验证显式启用的回环入口，主机测试不连接 CAN 硬件。
add_executable(platform_can_diagnostic_test platform/platform_can_diagnostic_test.c
  ../../framework/platform/mc02/bsp/can/platform_can_diagnostic_stm32.c)
target_include_directories(platform_can_diagnostic_test BEFORE PRIVATE fakes/platform_maintenance)
target_include_directories(platform_can_diagnostic_test PRIVATE ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_definitions(platform_can_diagnostic_test PRIVATE CAN_SELFTEST_LOOPBACK=1)
target_compile_options(platform_can_diagnostic_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_can_diagnostic COMMAND platform_can_diagnostic_test)
set_tests_properties(production_platform_can_diagnostic PROPERTIES TIMEOUT 10)

# 只替换 DWT 时间来源，检查诊断毫秒值经过平台后端保持不变。
add_executable(platform_timeline_ms_test platform/platform_timeline_ms_test.c
  ../../framework/platform/mc02/bsp/adapters/platform_timeline_ms_stm32.c)
target_include_directories(platform_timeline_ms_test BEFORE PRIVATE fakes/shoot)
target_include_directories(platform_timeline_ms_test PRIVATE ${MC02_TEST_BSP_DWT_INCLUDES})
target_compile_options(platform_timeline_ms_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_timeline_ms COMMAND platform_timeline_ms_test)
set_tests_properties(production_platform_timeline_ms PROPERTIES TIMEOUT 10)

add_executable(time_mapping_test framework/communication/time_mapping_test.c
  ../../framework/modules/communication/time_sync/time_mapping.c)
target_include_directories(time_mapping_test PRIVATE ../../framework/modules/communication/time_sync)
target_compile_options(time_mapping_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
add_test(NAME production_time_mapping_wrap_expiry_and_recovery COMMAND time_mapping_test)
set_tests_properties(production_time_mapping_wrap_expiry_and_recovery PROPERTIES TIMEOUT 10)

# 生产 WS2812 初始化只配置 PA7，避免改写 ADC 按键的 PA5 模拟输入。
add_executable(ws2812_pin_ownership_test platform/ws2812_pin_ownership_test.c
  ../../framework/platform/mc02/bsp/ws2812/ws2812.c ../../framework/platform/mc02/bsp/adapters/platform_rgb_mc02.c
  ../../framework/modules/alarm/led.c ../../framework/modules/alarm/robot_alarm_policy.c)
target_include_directories(ws2812_pin_ownership_test BEFORE PRIVATE fakes/ws2812_pin)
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
add_executable(robot_alarm_policy_test framework/runtime/robot_alarm_policy_test.c
  ../../framework/modules/alarm/robot_alarm_policy.c)
target_include_directories(robot_alarm_policy_test PRIVATE ../../framework/modules/alarm ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_options(robot_alarm_policy_test PRIVATE -Wall -Wextra -Werror
  -fno-fast-math)
foreach(scenario priority timing mute validation outputs)
  add_test(NAME production_robot_alarm_${scenario} COMMAND robot_alarm_policy_test ${scenario})
  set_tests_properties(production_robot_alarm_${scenario} PROPERTIES TIMEOUT 10)
endforeach()

# 蜂鸣器目标链接生产音符映射；仅以记录 PWM 调用的替身代替定时器外设。
add_executable(buzzer_driver_test framework/devices/buzzer_driver_test.c ../../framework/modules/alarm/buzzer.c
  ../../framework/platform/mc02/bsp/adapters/platform_buzzer_mc02.c)
target_include_directories(buzzer_driver_test BEFORE PRIVATE fakes/alarm_driver)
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
add_executable(alarm_startup_test framework/runtime/alarm_startup_test.c ../../framework/runtime/startup/alarm_startup.c
  ../../framework/runtime/composition/module_plan.c)
target_include_directories(alarm_startup_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES}
  ../../framework/modules/alarm ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_options(alarm_startup_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_alarm_startup_core_and_degraded COMMAND alarm_startup_test)
set_tests_properties(production_alarm_startup_core_and_degraded PROPERTIES TIMEOUT 10)

# 用生产依赖计划检查 RTT 失败时核心与辅助模块的不同结果。
add_executable(log_startup_test framework/runtime/log_startup_test.c ../../framework/runtime/startup/log_startup.c
  ../../framework/runtime/composition/module_plan.c)
target_include_directories(log_startup_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES})
target_compile_options(log_startup_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_log_startup_core_and_degraded COMMAND log_startup_test)
set_tests_properties(production_log_startup_core_and_degraded PROPERTIES TIMEOUT 10)

# 使用生产模块依赖传播检查诊断后的 CAN 隔离。
add_executable(robot_can_guard_test framework/runtime/robot_can_guard_test.c ../../framework/runtime/can/robot_can_guard.c
  ../../framework/runtime/composition/module_plan.c)
target_include_directories(robot_can_guard_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES}
  ${MC02_TEST_BSP_CAN_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_options(robot_can_guard_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_robot_can_guard_core_and_aux COMMAND robot_can_guard_test)
set_tests_properties(production_robot_can_guard_core_and_aux PROPERTIES TIMEOUT 10)

add_executable(robot_can_runtime_test framework/runtime/robot_can_runtime_test.c ../../framework/runtime/can/robot_can_runtime.c
  ../../framework/runtime/composition/module_plan.c ../../framework/runtime/safety/robot_safety.c
  ../../framework/runtime/safety/can_recovery.c) # 使用生产模块依赖、安全管理和恢复计算。
target_include_directories(robot_can_runtime_test BEFORE PRIVATE fakes/robot_cmd) # 提供主机中断与日志替身。
target_include_directories(robot_can_runtime_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES}
  ../../framework/runtime/safety ${MC02_TEST_BSP_CAN_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(robot_can_runtime_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_robot_can_runtime_core_fault COMMAND robot_can_runtime_test) # 核心总线故障即时撤销许可。

# 使用生产模块依赖图检查标准／扩展过滤器和全局登记容量。
add_executable(robot_can_capacity_test framework/runtime/robot_can_capacity_test.c ../../framework/runtime/can/robot_can_capacity.c
  ../../framework/runtime/composition/module_plan.c)
target_include_directories(robot_can_capacity_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_options(robot_can_capacity_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_robot_can_capacity_core_and_aux COMMAND robot_can_capacity_test)
set_tests_properties(production_robot_can_capacity_core_and_aux PROPERTIES TIMEOUT 10)

add_executable(robot_can_requirements_test framework/runtime/robot_can_requirements_test.c ../../framework/runtime/can/robot_can_requirements.c
  ../../framework/runtime/can/robot_can_capacity.c ../../framework/runtime/composition/module_plan.c)
target_include_directories(robot_can_requirements_test BEFORE PRIVATE fakes/robot_def_role)
target_include_directories(robot_can_requirements_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_definitions(robot_can_requirements_test PRIVATE MC02_PROFILE_ROBOT=1 CHASSIS_BOARD=1)
target_compile_options(robot_can_requirements_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_robot_can_requirements_mapping COMMAND robot_can_requirements_test)

add_executable(robot_can_motor_recovery_test framework/runtime/robot_can_motor_recovery_test.c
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

add_executable(robot_control_feedback_test framework/runtime/robot_control_feedback_test.c ../../framework/runtime/supervision/robot_control_feedback.c) # 使用生产反馈汇总实现。
target_include_directories(robot_control_feedback_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES}
  ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES} ../../framework/contracts ${MC02_TEST_MODULES_MOTOR_INCLUDES} ../../framework/modules/motor/dji ${MC02_TEST_MODULES_ALGORITHM_INCLUDES}
  ../../framework/runtime/monitoring ../../framework/runtime/safety ../../framework/modules/alarm ${MC02_TEST_MODULES_REFEREE_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES}
  ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES} ${MC02_TEST_BSP_CAN_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES})
target_compile_options(robot_control_feedback_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_control_feedback_by_function COMMAND robot_control_feedback_test)

add_executable(robot_can_recovery_coordinator_test framework/runtime/robot_can_recovery_coordinator_test.c
  ../../framework/runtime/can/robot_can_recovery_coordinator.c ../../framework/runtime/safety/can_recovery.c # 验证实际协调逻辑。
  ../../framework/runtime/messaging/message_center.c) # 由实际话题记录撤销和恢复后的新发布区间。
target_include_directories(robot_can_recovery_coordinator_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES}
  ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES} ../../framework/contracts ${MC02_TEST_MODULES_MOTOR_INCLUDES} ../../framework/modules/motor/dji
  ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ../../framework/runtime/monitoring ../../framework/runtime/safety ../../framework/modules/alarm ${MC02_TEST_MODULES_REFEREE_INCLUDES}
  ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_MODULES_REMOTE_INCLUDES}
  ${MC02_TEST_BSP_BOARD_INCLUDES} ${MC02_TEST_BSP_CAN_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES})
target_compile_options(robot_can_recovery_coordinator_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_can_recovery_coordinator COMMAND robot_can_recovery_coordinator_test)

add_executable(robot_can_requirements_disabled_test framework/runtime/robot_can_requirements_disabled_test.c
  ../../framework/runtime/can/robot_can_requirements.c) # 使用关闭业务模块的生成配置检查双板需求。
target_include_directories(robot_can_requirements_disabled_test BEFORE PRIVATE fakes/motor_profile fakes/robot_def_role)
target_include_directories(robot_can_requirements_disabled_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_definitions(robot_can_requirements_disabled_test PRIVATE MC02_CONFIG_GENERATED=1 MC02_PROFILE_ROBOT=1 CHASSIS_BOARD=1)
target_compile_options(robot_can_requirements_disabled_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_robot_can_requirements_disabled COMMAND robot_can_requirements_disabled_test)

add_executable(robot_alarm_adapter_test framework/runtime/robot_alarm_adapter_test.c
  ../../framework/modules/alarm/robot_alarm.c ../../framework/modules/alarm/robot_alarm_policy.c)
target_include_directories(robot_alarm_adapter_test BEFORE PRIVATE fakes/robot_alarm_adapter)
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
  add_executable(${target} application/vehicle_health_test.c ../../framework/runtime/health/vehicle_health.c
    ../../application/diagnostics/vehicle_health_diag.c ../../framework/runtime/startup/init_diagnostic.c)
  target_include_directories(${target} BEFORE PRIVATE fakes/init_diagnostic)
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
target_include_directories(vehicle_health_generated_test BEFORE PRIVATE fakes/vehicle_health_generated)
mc02_add_vehicle_health_test(commissioning MC02_CONFIG_GENERATED=1 MC02_PROFILE_BENCH_SAFE=1 MC02_TEST_COMMISSIONING=1 VISION_USE_VCP=1) # 验证调试身份与裸板身份不同。
target_include_directories(vehicle_health_commissioning_test BEFORE PRIVATE fakes/vehicle_health_generated) # 复用可控的生成配置输入。
# 三位小数入口独立于日志硬件；Python Decimal提供不同实现的数值参考。
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_executable(
  bsp_adc_snapshot_test
  platform/bsp_adc_snapshot_test.c
  ../../framework/platform/mc02/bsp/adc/bsp_adc.c)
target_include_directories(bsp_adc_snapshot_test BEFORE PRIVATE fakes/bsp_adc)
target_include_directories(bsp_adc_snapshot_test PRIVATE ../../framework/platform/mc02/bsp/adc)
add_test(NAME production_adc_snapshot_age_error_and_diagnostics COMMAND bsp_adc_snapshot_test)
set_tests_properties(production_adc_snapshot_age_error_and_diagnostics PROPERTIES TIMEOUT 10)

add_executable(
  bsp_adc_invalid_config_test
  platform/bsp_adc_snapshot_test.c
  ../../framework/platform/mc02/bsp/adc/bsp_adc.c)
target_include_directories(bsp_adc_invalid_config_test BEFORE PRIVATE fakes/bsp_adc)
target_include_directories(bsp_adc_invalid_config_test PRIVATE ../../framework/platform/mc02/bsp/adc)
target_compile_definitions(bsp_adc_invalid_config_test PRIVATE
  BSP_ADC_EXPECT_INVALID_CONFIG
  BSP_ADC_VREF_MV=0u)
add_test(NAME production_adc_rejects_invalid_voltage_config COMMAND bsp_adc_invalid_config_test)
set_tests_properties(production_adc_rejects_invalid_voltage_config PROPERTIES TIMEOUT 10)

add_test(NAME production_adc_vin_measurement_tool
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_adc_vin_measurement.py)
set_tests_properties(production_adc_vin_measurement_tool PROPERTIES TIMEOUT 10)
