if(UNIX AND NOT APPLE)
  foreach(profile IN ITEMS bench_safe robot robot_chassis robot_chassis_generated)
    set(target motor_profile_${profile})
    add_executable(${target} framework/motor/motor_profile_test.c ../../framework/runtime/tasks/motor_task.c
      ../../framework/platform/mc02/bsp/adapters/platform_dispatch_stm32.c # 使用真实派发适配器及测试队列。
      ../../framework/runtime/tasks/platform_periodic.c) # 使用生产周期计算验证分开的拍点。
    target_include_directories(${target} BEFORE PRIVATE fakes/motor_profile)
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
  framework/communication/vision_protocol_test.c
  ../../framework/modules/communication/vision/vision_protocol.c
  ../../application/vision/vision_control.c)
target_include_directories(vision_protocol_test PRIVATE ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES})
if(UNIX)
  target_link_libraries(vision_protocol_test PRIVATE m)
endif()
add_test(NAME vision_protocol_and_control_safety COMMAND vision_protocol_test)

add_executable(
  bsp_safety_test
  platform/bsp_safety_test.c
  ../../framework/platform/mc02/bsp/safety/bsp_safety.c)
target_include_directories(bsp_safety_test BEFORE PRIVATE fakes/shared)
target_include_directories(bsp_safety_test PRIVATE ../../framework/platform/mc02/bsp/safety)
target_compile_definitions(bsp_safety_test PRIVATE MC02_SAFETY_TRACE_TEST)
add_test(NAME production_emergency_output_shutdown COMMAND bsp_safety_test)

add_executable(
  fatal_error_entry_test
  platform/fatal_error_entry_test.c
  ../../framework/platform/mc02/bsp/safety/bsp_safety.c
  ../../framework/platform/mc02/bsp/safety/bsp_safety_error.c)
target_include_directories(fatal_error_entry_test BEFORE PRIVATE fakes/shared)
target_include_directories(fatal_error_entry_test PRIVATE ../../framework/platform/mc02/bsp/safety)
target_compile_definitions(fatal_error_entry_test PRIVATE MC02_HOST_TEST)
add_test(NAME production_fatal_error_entry_shutdown COMMAND fatal_error_entry_test)

# 使用生产致命错误入口模拟提前失败与恢复额度耗尽；不会触发真实复位。
add_executable(fatal_startup_test platform/fatal_startup_test.c ../../framework/platform/mc02/bsp/safety/bsp_safety_error.c)
target_include_directories(fatal_startup_test BEFORE PRIVATE fakes/fatal_startup .
  ../../framework/platform/mc02/bsp/safety ${MC02_TEST_BSP_RESET_RECOVERY_INCLUDES})
target_compile_options(fatal_startup_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario IN ITEMS reset locked)
  add_test(NAME production_fatal_startup_${scenario} COMMAND fatal_startup_test ${scenario})
  set_tests_properties(production_fatal_startup_${scenario} PROPERTIES TIMEOUT 10)
endforeach()

add_executable(
  bsp_crash_frame_test
  platform/bsp_crash_frame_test.c
  ../../framework/platform/mc02/bsp/crash/bsp_crash_frame.c)
target_include_directories(bsp_crash_frame_test PRIVATE ${MC02_TEST_BSP_CRASH_INCLUDES})
add_test(NAME crash_frame_range_and_stacking_errors COMMAND bsp_crash_frame_test)
set_tests_properties(crash_frame_range_and_stacking_errors PROPERTIES TIMEOUT 10)

add_executable(
  bsp_crash_record_test
  platform/bsp_crash_record_test.c
  ../../framework/runtime/diagnostics/bsp_crash_record.c)
target_include_directories(bsp_crash_record_test PRIVATE ${MC02_TEST_BSP_CRASH_INCLUDES})
add_test(NAME crash_record_layout_crc_and_legacy_detection COMMAND bsp_crash_record_test)
set_tests_properties(crash_record_layout_crc_and_legacy_detection PROPERTIES TIMEOUT 10)

# 同时验证纯策略边界和使用生产 NOLOAD 存储适配的跨启动行为。
add_executable(reset_recovery_policy_test framework/safety/reset_recovery_policy_test.c
  ../../framework/runtime/recovery/reset_recovery_policy.c)
target_include_directories(reset_recovery_policy_test PRIVATE ${MC02_TEST_BSP_RESET_RECOVERY_INCLUDES})
target_compile_options(reset_recovery_policy_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME reset_recovery_policy_bounds COMMAND reset_recovery_policy_test)
set_tests_properties(reset_recovery_policy_bounds PROPERTIES TIMEOUT 10)

add_executable(reset_recovery_test platform/reset_recovery_test.c
  ../../framework/platform/mc02/bsp/reset_recovery/bsp_reset_recovery.c
  ../../framework/runtime/recovery/reset_recovery_policy.c)
target_include_directories(reset_recovery_test BEFORE PRIVATE fakes/reset_recovery)
target_include_directories(reset_recovery_test PRIVATE ${MC02_TEST_BSP_RESET_RECOVERY_INCLUDES} ${MC02_TEST_BSP_CRASH_INCLUDES})
target_compile_options(reset_recovery_test PRIVATE -Wall -Wextra -Werror)
target_compile_definitions(reset_recovery_test PRIVATE MC02_RESET_RECOVERY_TESTING=1)
add_test(NAME production_reset_recovery_persistence_and_lockout COMMAND reset_recovery_test)
set_tests_properties(production_reset_recovery_persistence_and_lockout PROPERTIES TIMEOUT 10)

add_executable(
  crash_guard_test
  platform/crash_guard_test.c
  ../../framework/platform/mc02/bsp/crash/bsp_crash_guard.c)
target_include_directories(crash_guard_test BEFORE PRIVATE fakes/shared)
target_include_directories(crash_guard_test PRIVATE ${MC02_TEST_BSP_CRASH_INCLUDES})
add_test(NAME crash_reentry_immediate_reset COMMAND crash_guard_test)

add_executable(
  task_monitor_shutdown_test
  framework/runtime/task_monitor_shutdown_test.c
  ../../framework/runtime/monitoring/task_monitor.c
  ../../framework/platform/mc02/bsp/adapters/platform_safety_stm32.c # 通过生产平台适配保留关断顺序。
  support/task_monitor_delay_fake.c # 任务等待映射到可控时钟。
  ../../framework/platform/rtos/freertos/platform_scheduler_freertos.c # 使用生产调度器状态适配。
  ../../framework/platform/mc02/bsp/adapters/platform_startup_delay_stm32.c # 使用生产启动前等待适配。
  ../../framework/platform/mc02/bsp/adapters/platform_context_stm32.c # 使用可控异常编号验证上下文检查。
  ../../framework/platform/mc02/bsp/os/platform_irq_stm32.c # 验证生产中断状态保存与恢复。
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c # 验证生产毫秒时钟适配。
  ../../framework/platform/mc02/bsp/safety/bsp_safety.c)
target_include_directories(task_monitor_shutdown_test BEFORE PRIVATE fakes/task_monitor fakes/shared)
target_include_directories(task_monitor_shutdown_test PRIVATE ../../framework/runtime/monitoring ../../framework/platform/mc02/bsp/safety)
add_test(NAME task_monitor_fault_shutdown_order COMMAND task_monitor_shutdown_test)
set_tests_properties(task_monitor_fault_shutdown_order PROPERTIES TIMEOUT 10)

add_executable(
  task_monitor_progress_test
  framework/runtime/task_monitor_progress_test.c
  ../../framework/runtime/monitoring/task_monitor.c
  ../../framework/platform/mc02/bsp/adapters/platform_safety_stm32.c # 通过生产平台适配保留看门狗行为。
  support/task_monitor_delay_fake.c # 任务等待映射到可控时钟。
  ../../framework/platform/rtos/freertos/platform_scheduler_freertos.c # 使用生产调度器状态适配。
  ../../framework/platform/mc02/bsp/adapters/platform_startup_delay_stm32.c # 使用生产启动前等待适配。
  ../../framework/platform/mc02/bsp/adapters/platform_context_stm32.c # 使用可控异常编号验证上下文检查。
  ../../framework/platform/mc02/bsp/os/platform_irq_stm32.c # 复用生产中断屏蔽适配。
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c # 复用生产毫秒时钟适配。
  ../../framework/platform/mc02/bsp/safety/bsp_safety.c)
target_include_directories(task_monitor_progress_test BEFORE PRIVATE fakes/task_monitor fakes/shared)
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
  platform/watchdog_debug_safety_test.c
  ../../framework/platform/mc02/bsp/watchdog/bsp_watchdog.c
  ../../framework/runtime/startup/platform_startup_wait.c) # 与固件相同的固定期限和计数停止兜底。
target_include_directories(watchdog_debug_safety_test BEFORE PRIVATE fakes/watchdog fakes/shared)
target_include_directories(watchdog_debug_safety_test PRIVATE ../../framework/platform/mc02/bsp/watchdog ${MC02_TEST_BSP_DWT_INCLUDES})
add_test(NAME watchdog_debug_freeze_and_bounded_wait COMMAND watchdog_debug_safety_test)
set_tests_properties(watchdog_debug_freeze_and_bounded_wait PROPERTIES TIMEOUT 2)

add_executable(bmi088_temperature_test framework/devices/bmi088_temperature_test.c)
target_include_directories(bmi088_temperature_test PRIVATE ../../framework/modules/sensors/bmi088)
add_test(NAME bmi088_temperature_signed_decode COMMAND bmi088_temperature_test)

# 同一生产源码分别验证 Windows 顺序交错和 WSL 真实线程；分配器只在该目标重命名。
add_library(bsp_spi_host_model STATIC ../../framework/platform/mc02/bsp/spi/bsp_spi.c)
target_include_directories(bsp_spi_host_model BEFORE PRIVATE fakes/bsp_spi)
target_include_directories(bsp_spi_host_model PRIVATE ${MC02_TEST_BSP_SPI_INCLUDES})
target_compile_definitions(bsp_spi_host_model PRIVATE malloc=mc02_spi_malloc free=mc02_spi_free)
add_executable(bsp_spi_status_test platform/bsp_spi_status_test.c)
target_include_directories(bsp_spi_status_test BEFORE PRIVATE fakes/bsp_spi)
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
    platform/mc02/hal_tick_suspend_test.c
    ../../framework/platform/mc02/cubemx/Core/Src/stm32h7xx_hal_timebase_tim.c)
  target_include_directories(hal_tick_suspend_test BEFORE PRIVATE fakes/hal_timebase)
  target_include_directories(hal_tick_suspend_test PRIVATE ../../framework/platform/mc02/cubemx/Core/Inc ../../framework/platform/mc02/startup/include ../../framework/platform/mc02/bsp/i2c/include)
  target_compile_options(hal_tick_suspend_test PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(hal_tick_suspend_test PRIVATE -Wl,--gc-sections)
  add_test(NAME production_hal_tick_suspend_and_spi_wait_lease COMMAND hal_tick_suspend_test)

  add_executable(
    imu_heater_sample_test
    framework/devices/imu_heater_sample_test.c
    ../../framework/modules/imu/imu_heater.c ../../framework/modules/algorithm/controller.c)
  target_include_directories(imu_heater_sample_test BEFORE PRIVATE fakes/imu_heater)
  target_include_directories(imu_heater_sample_test PRIVATE ${MC02_TEST_MODULES_IMU_INCLUDES} ../../framework/modules/sensors/bmi088)
  target_compile_definitions(imu_heater_sample_test PRIVATE MC02_HEATER_ENABLED=1)
  target_link_libraries(imu_heater_sample_test PRIVATE m)
  add_test(NAME production_heater_rejects_stale_imu_sample COMMAND imu_heater_sample_test)

  foreach(heater_profile IN ITEMS enabled disabled)
    set(heater_recovery_target imu_heater_fault_recovery_${heater_profile})
    add_executable(
      ${heater_recovery_target}
      framework/devices/imu_heater_fault_recovery_test.c
      ../../framework/modules/imu/imu_heater.c
      ../../framework/modules/algorithm/controller.c)
    target_include_directories(${heater_recovery_target} BEFORE PRIVATE fakes/imu_heater_recovery)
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
  add_executable(imu_heater_pid_init_failure_test framework/devices/imu_heater_pid_init_failure_test.c
    ../../framework/modules/imu/imu_heater.c ../../framework/modules/algorithm/controller.c)
  target_include_directories(imu_heater_pid_init_failure_test BEFORE PRIVATE fakes/imu_heater_recovery)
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
    target_include_directories(${target} PRIVATE fakes/imu_heater_os ${MC02_TEST_BSP_BOARD_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
  endforeach()

  add_executable(
    param_operation_test
    platform/param_operation_test.c
    ../../framework/platform/mc02/bsp/flash/bsp_flash.c
    ../../framework/platform/mc02/bsp/param/bsp_param.c)
  target_include_directories(param_operation_test BEFORE PRIVATE fakes/param_operation)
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
  add_executable(bsp_flash_invalid_layout_test platform/bsp_flash_invalid_layout_test.c
    ../../framework/platform/mc02/bsp/flash/bsp_flash.c)
  target_include_directories(bsp_flash_invalid_layout_test BEFORE PRIVATE fakes/param_operation)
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

  # 只替换硬件传输和存储，使用生产驱动检查三轴校正和重复标定。
  add_executable(
    bmi088_gyro_bias_test
    framework/devices/bmi088_gyro_bias_test.c
    support/bmi088_host_fixture.c
    ../../framework/modules/sensors/bmi088/bmi088.c
    ../../framework/platform/mc02/bsp/adapters/platform_spi_blocking_stm32.c
    ../../framework/platform/mc02/bsp/adapters/platform_pwm_legacy_stm32.c) # 复用生产 SPI 和旧 PWM 适配。
  target_include_directories(
    bmi088_gyro_bias_test
    BEFORE PRIVATE fakes/bmi088)
  target_include_directories(
    bmi088_gyro_bias_test
    PRIVATE ../../framework/modules/sensors/bmi088)
  target_compile_definitions(bmi088_gyro_bias_test PRIVATE MC02_PROFILE_COMMISSIONING_GIMBAL=1) # 同时检查原始诊断列。
  target_compile_options(bmi088_gyro_bias_test PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(bmi088_gyro_bias_test PRIVATE -Wl,--gc-sections)
  target_link_libraries(bmi088_gyro_bias_test PRIVATE m)
  foreach(origin IN ITEMS auto reload invalid)
    add_test(NAME production_bmi088_gyro_bias_${origin} COMMAND bmi088_gyro_bias_test ${origin})
    set_tests_properties(production_bmi088_gyro_bias_${origin} PROPERTIES TIMEOUT 10)
  endforeach()

  add_executable(
    bmi088_calibration_temperature_test
    framework/devices/bmi088_calibration_temperature_test.c
    support/bmi088_host_fixture.c
    ../../framework/modules/sensors/bmi088/bmi088.c
    ../../framework/platform/mc02/bsp/adapters/platform_spi_blocking_stm32.c
    ../../framework/platform/mc02/bsp/adapters/platform_pwm_legacy_stm32.c) # 复用生产 SPI 和旧 PWM 适配。
  target_include_directories(
    bmi088_calibration_temperature_test
    BEFORE PRIVATE fakes/bmi088)
  target_include_directories(
    bmi088_calibration_temperature_test
    PRIVATE ../../framework/modules/sensors/bmi088)
  target_compile_options(bmi088_calibration_temperature_test PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(bmi088_calibration_temperature_test PRIVATE -Wl,--gc-sections)
  target_link_libraries(bmi088_calibration_temperature_test PRIVATE m)
  add_test(NAME bmi088_calibration_preserves_celsius COMMAND bmi088_calibration_temperature_test)

  # 使用生产 BMI088 标定和同一传感器替身，检查温控降级后的长操作。
  add_executable(bmi088_heater_degraded_test framework/devices/bmi088_heater_degraded_test.c support/bmi088_host_fixture.c
    ../../framework/modules/sensors/bmi088/bmi088.c ../../framework/platform/mc02/bsp/adapters/platform_spi_blocking_stm32.c
    ../../framework/platform/mc02/bsp/adapters/platform_pwm_legacy_stm32.c)
  target_include_directories(bmi088_heater_degraded_test BEFORE PRIVATE fakes/ins_heater_degraded fakes/bmi088 .)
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
    framework/devices/bmi088_init_failure_test.c
    support/bmi088_host_fixture.c
    ../../framework/modules/sensors/bmi088/bmi088.c
    ../../framework/platform/mc02/bsp/adapters/platform_spi_blocking_stm32.c
    ../../framework/platform/mc02/bsp/adapters/platform_pwm_legacy_stm32.c) # 复用生产 SPI 和旧 PWM 适配。
  target_include_directories(bmi088_init_failure_test BEFORE PRIVATE fakes/bmi088)
  target_include_directories(bmi088_init_failure_test PRIVATE . ../../framework/modules/sensors/bmi088)
  target_compile_options(bmi088_init_failure_test PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(bmi088_init_failure_test PRIVATE -Wl,--gc-sections)
  target_link_libraries(bmi088_init_failure_test PRIVATE m)
  add_test(NAME bmi088_startup_failure_diagnostics COMMAND bmi088_init_failure_test)

  add_executable(
    bmi088_post_reset_dummy_read_test
    framework/devices/bmi088_post_reset_dummy_read_test.c
    support/bmi088_host_fixture.c
    ../../framework/modules/sensors/bmi088/bmi088.c
    ../../framework/platform/mc02/bsp/adapters/platform_spi_blocking_stm32.c
    ../../framework/platform/mc02/bsp/adapters/platform_pwm_legacy_stm32.c) # 复用生产 SPI 和旧 PWM 适配。
  target_include_directories(bmi088_post_reset_dummy_read_test BEFORE PRIVATE fakes/bmi088)
  target_include_directories(bmi088_post_reset_dummy_read_test PRIVATE . ../../framework/modules/sensors/bmi088)
  target_compile_options(bmi088_post_reset_dummy_read_test PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(bmi088_post_reset_dummy_read_test PRIVATE -Wl,--gc-sections)
  target_link_libraries(bmi088_post_reset_dummy_read_test PRIVATE m)
  add_test(NAME bmi088_post_reset_dummy_read COMMAND bmi088_post_reset_dummy_read_test)

  add_executable(
    bmi088_init_write_error_test
    framework/devices/bmi088_init_write_error_test.c
    support/bmi088_host_fixture.c
    ../../framework/modules/sensors/bmi088/bmi088.c
    ../../framework/platform/mc02/bsp/adapters/platform_spi_blocking_stm32.c
    ../../framework/platform/mc02/bsp/adapters/platform_pwm_legacy_stm32.c) # 复用生产 SPI 和旧 PWM 适配。
  target_include_directories(bmi088_init_write_error_test BEFORE PRIVATE fakes/bmi088)
  target_include_directories(bmi088_init_write_error_test PRIVATE . ../../framework/modules/sensors/bmi088)
  target_compile_options(bmi088_init_write_error_test PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(bmi088_init_write_error_test PRIVATE -Wl,--gc-sections)
  target_link_libraries(bmi088_init_write_error_test PRIVATE m)
  add_test(NAME bmi088_init_spi_failures_abort_attempt COMMAND bmi088_init_write_error_test)

  add_executable(
    bmi088_sample_status_test
    framework/devices/bmi088_sample_status_test.c
    support/bmi088_host_fixture.c
    ../../framework/modules/sensors/bmi088/bmi088.c
    ../../framework/platform/mc02/bsp/adapters/platform_spi_blocking_stm32.c
    ../../framework/platform/mc02/bsp/adapters/platform_pwm_legacy_stm32.c) # 复用生产 SPI 和旧 PWM 适配。
  target_include_directories(bmi088_sample_status_test BEFORE PRIVATE fakes/bmi088)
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
