add_executable(crc_a5_test framework/algorithms/crc_a5_test.c ../../docs/history/seasky/seasky_protocol.c)
target_include_directories(crc_a5_test PRIVATE ../../docs/history/seasky)
# 归档源码只由历史兼容测试编译，仍执行与自有活动源码相同的格式检查。
target_compile_options(crc_a5_test PRIVATE ${MC02_FORMAT_FLAGS})
add_test(NAME historical_crc_a5_compatibility COMMAND crc_a5_test)
set_tests_properties(historical_crc_a5_compatibility PROPERTIES TIMEOUT 10 LABELS historical)

# 传输替身保留真实协议解析；包装只用于让选定的一次 CRC 调用返回失败。
add_executable(crc_protocol_test framework/algorithms/crc_protocol_test.c
  ../../framework/runtime/usb/usb_transport.c
  ../../application/vision/master_process.c ../../framework/modules/communication/vision/vision_protocol.c
  ../../framework/modules/communication/referee/rm_referee.c ../../framework/modules/communication/referee/referee_UI.c
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c) # 复用当前测试的任务锁与时钟。
target_include_directories(crc_protocol_test PRIVATE ${MC02_TEST_BSP_OS_INCLUDES})
target_include_directories(crc_protocol_test BEFORE PRIVATE fakes/crc_protocol fakes/can_comm)
target_include_directories(crc_protocol_test PRIVATE ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_REFEREE_INCLUDES}
  ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_BSP_USB_INCLUDES})
add_test(NAME production_crc_protocol_failure_and_compatibility COMMAND crc_protocol_test)

# UI使用生产构图、组帧和任务逻辑；只替代传输与时钟，包装用于选定的一次计算失败。
add_executable(referee_ui_test framework/communication/referee_ui_test.c support/crc_injection.c
  ../../framework/modules/communication/referee/referee_UI.c ../../framework/modules/communication/referee/rm_referee.c
  ../../framework/modules/communication/referee/referee_task.c support/referee_ui_platform_port.c)
target_include_directories(referee_ui_test BEFORE PRIVATE fakes/crc_protocol fakes/can_comm)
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
    target_sources(${target} PRIVATE support/crc_injection.c)
    target_link_options(${target} PRIVATE -Wl,--wrap=CRCCompute)
  endif()
endforeach()
if(TARGET param_operation_test)
  add_test(NAME production_crc_parameter_legacy_read COMMAND param_operation_test legacy-read)
  add_test(NAME production_crc_parameter_read_failure COMMAND param_operation_test read-failure)
endif()

# RLS 主机回归链接真实 CMSIS-DSP；Linux 额外注入矩阵失败并并发运行独立实例。
add_executable(rls_test framework/algorithms/rls_test.c ../../framework/modules/algorithm/RLS.c)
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
add_executable(ht_numeric_test framework/motor/ht_numeric_test.c ${MC02_HOST_HT_SOURCES}
  ../../framework/platform/rtos/freertos/platform_os_freertos.c # 任务入口使用生产平台适配。
  ../../framework/modules/motor/motor_feedback.c ../../framework/modules/motor/motor_pid.c
  ../../framework/modules/algorithm/controller.c)
target_include_directories(ht_numeric_test BEFORE PRIVATE fakes/ht_numeric fakes/motor_pid)
target_include_directories(ht_numeric_test PRIVATE ../../framework/modules/motor/ht
  ${MC02_TEST_MODULES_MOTOR_INCLUDES} ../../framework/runtime/monitoring ../../framework/runtime/monitoring)
target_link_libraries(ht_numeric_test PRIVATE mc02_numeric)
add_test(NAME production_ht_numeric_feedback COMMAND ht_numeric_test)
set_tests_properties(production_ht_numeric_feedback PROPERTIES TIMEOUT 10)

# HT04 控制回归捕获生产任务入口，并用有限延时轮次检查反馈源和失败输出。
add_executable(ht_control_test framework/motor/ht_control_test.c ${MC02_HOST_HT_SOURCES}
  ../../framework/platform/rtos/freertos/platform_os_freertos.c # 任务入口使用生产平台适配。
  ../../framework/modules/motor/motor_feedback.c ../../framework/modules/motor/motor_pid.c
  ../../framework/modules/algorithm/controller.c)
target_include_directories(ht_control_test BEFORE PRIVATE fakes/ht_control fakes/ht_numeric
  fakes/lk_motor fakes/motor_pid)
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
  add_executable(bmi088_numeric_test framework/devices/bmi088_numeric_test.c support/bmi088_host_fixture.c
    ../../framework/modules/sensors/bmi088/bmi088.c
    ../../framework/platform/mc02/bsp/adapters/platform_spi_blocking_stm32.c
    ../../framework/platform/mc02/bsp/adapters/platform_pwm_legacy_stm32.c) # 复用生产 SPI 和旧 PWM 适配。
  target_include_directories(bmi088_numeric_test BEFORE PRIVATE fakes/bmi088)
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
    bmi088_numeric_test bmi088_gyro_bias_test)
  if(TARGET ${target})
    target_include_directories(${target} PRIVATE ${MC02_TEST_APPLICATION_INCLUDES})
    target_link_libraries(${target} PRIVATE mc02_numeric)
  endif()
endforeach()

# 真实UART队列及两种流式协议一起运行；只替代HAL、时钟与看门狗。
add_executable(uart_stream_test platform/uart_stream_test.c ../../framework/platform/mc02/bsp/usart/bsp_usart.c
  ../../application/vision/master_process.c ../../framework/modules/communication/vision/vision_protocol.c)
target_include_directories(uart_stream_test BEFORE PRIVATE fakes/remote ${MC02_TEST_BSP_USART_INCLUDES}
  fakes/crc_protocol fakes/can_comm)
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
add_executable(referee_snapshot_test framework/communication/referee_snapshot_test.c ../../framework/platform/mc02/bsp/usart/bsp_usart.c
  ../../framework/modules/communication/referee/rm_referee.c ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c) # 沿用测试的互斥锁与时钟。
target_include_directories(referee_snapshot_test PRIVATE ${MC02_TEST_BSP_OS_INCLUDES})
target_include_directories(referee_snapshot_test BEFORE PRIVATE fakes/referee_snapshot fakes/remote
  ${MC02_TEST_BSP_USART_INCLUDES} fakes/crc_protocol)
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
add_executable(super_cap_test framework/motor/super_cap_test.c ../../framework/platform/mc02/bsp/super_cap/super_cap.c)
target_include_directories(super_cap_test BEFORE PRIVATE fakes/super_cap ../../framework/platform/mc02/bsp/super_cap)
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
