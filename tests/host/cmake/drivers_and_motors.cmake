add_executable(float_to_string_test framework/runtime/float_to_string_test.c ../../framework/runtime/log/float_to_string.c)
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
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/framework/runtime/float_to_string_reference.py
    $<TARGET_FILE:float_to_string_test>)
set_tests_properties(production_float_to_string_decimal_reference PROPERTIES TIMEOUT 10)

# 两个独立调用源文件共同链接生产启动实现，防止头文件再次带入函数体。
add_executable(bsp_init_link_test platform/bsp_init_link_test.c platform/bsp_init_caller_a.c
  platform/bsp_init_caller_b.c ../../framework/platform/mc02/bsp/startup/bsp_init.c)
target_include_directories(bsp_init_link_test BEFORE PRIVATE fakes/bsp_init)
target_include_directories(bsp_init_link_test PRIVATE ${MC02_TEST_BSP_INCLUDES})
target_compile_features(bsp_init_link_test PRIVATE c_std_11)
target_compile_options(bsp_init_link_test PRIVATE -Wall -Wextra -Werror)
foreach(caller IN ITEMS a b watchdog-fail adc-disabled adc-board-fail adc-start-fail deadline-enter-fail deadline-leave-fail log-rtt-fail log-uart-fail log-both-fail log-query-fail)
  add_test(NAME production_bsp_init_link_${caller} COMMAND bsp_init_link_test ${caller})
  set_tests_properties(production_bsp_init_link_${caller} PROPERTIES TIMEOUT 10)
endforeach()
# 生产 LK、PID 和 Daemon 共同链接；仅替换 CAN 与硬件时基，检查资源回滚及三总线路由。
add_executable(lk_motor_registration_test framework/motor/lk_motor_registration_test.c
  ${MC02_HOST_LK_SOURCES} ../../framework/modules/motor/motor_feedback.c
  ../../framework/platform/mc02/bsp/adapters/platform_time_us_stm32.c # 微秒时间沿用测试的 DWT 替身。
  ../../framework/modules/motor/motor_pid.c
  ../../framework/modules/algorithm/controller.c ${MC02_HOST_DAEMON_SOURCES})
target_include_directories(lk_motor_registration_test BEFORE PRIVATE fakes/lk_motor)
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
add_executable(lk_motor_bsp_can_test framework/motor/lk_motor_bsp_can_test.c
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
target_include_directories(lk_motor_bsp_can_test BEFORE PRIVATE ${MC02_TEST_BSP_CAN_INCLUDES} fakes/lk_motor_can
  fakes/lk_motor . ../../framework/modules/motor/lk ${MC02_TEST_MODULES_MOTOR_INCLUDES} ../../framework/contracts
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
add_executable(dm_motor_test framework/motor/dm_motor_test.c ${MC02_HOST_DM_SOURCES}
  ../../framework/platform/mc02/bsp/can/bsp_can.c ${MC02_HOST_DAEMON_SOURCES})
target_include_directories(dm_motor_test BEFORE PRIVATE fakes/dm_motor fakes/lk_motor_can .)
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
add_executable(dm_gimbal_dispatch_test framework/motor/dm_motor_test.c ${MC02_HOST_DM_SOURCES}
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

# 只给四髋用例所在的目标增加参数表，其他复用 framework/motor/dm_motor_test.c 的测试不需要车型配置。
target_sources(dm_motor_test PRIVATE ../../vehicle/wheel_leg_robot/hip_dm_config.c)
target_include_directories(dm_motor_test PRIVATE ../../vehicle/wheel_leg_robot)
target_compile_definitions(dm_motor_test PRIVATE DM_TEST_HIP_READBACK=1)
foreach(scenario IN ITEMS range-config range-mixed readback-rx-only)
  add_test(NAME production_dm_motor_${scenario} COMMAND dm_motor_test ${scenario})
  set_tests_properties(production_dm_motor_${scenario} PROPERTIES TIMEOUT 10)
endforeach()

# PID 本身只依赖标准 C；Linux 用真实线程检查不同实例同时计算。
add_executable(pid_test framework/algorithms/pid_test.c ../../framework/modules/algorithm/controller.c ../../framework/modules/motor/motor_pid.c)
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
add_executable(math_utils_test framework/algorithms/math_utils_test.c)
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
add_executable(sample_filter_test framework/algorithms/sample_filter_test.c)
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
add_executable(motor_pid_integration_test framework/motor/motor_pid_integration_test.c
  ${MC02_HOST_DJI_SOURCES} ../../framework/modules/motor/motor_feedback.c
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c # 映射到此目标的临界区和毫秒时钟替身。
  ../../framework/platform/mc02/bsp/can/platform_can_periodic_stm32.c # 周期发送适配到测试队列。
  support/dji_can_unregister_fake.c # 此目标使用静态 CAN 测试实例。
  ../../framework/modules/motor/motor_pid.c
  ../../framework/modules/algorithm/controller.c)
target_include_directories(motor_pid_integration_test BEFORE PRIVATE fakes/motor_pid)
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
add_executable(motor_feedback_filter_test framework/motor/motor_feedback_filter_test.c
  ${MC02_HOST_DJI_SOURCES} ../../framework/modules/motor/motor_pid.c
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c # 映射到此目标的临界区和毫秒时钟替身。
  ../../framework/platform/mc02/bsp/can/platform_can_periodic_stm32.c # 周期发送适配到测试队列。
  support/dji_can_unregister_fake.c # 此目标使用静态 CAN 测试实例。
  ../../framework/modules/motor/motor_feedback.c
  ../../framework/modules/algorithm/controller.c ../../framework/modules/algorithm/sample_filter.c
  ../../framework/modules/algorithm/math_utils.c)
target_include_directories(motor_feedback_filter_test BEFORE PRIVATE fakes/motor_pid)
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
add_executable(motor_chassis_safety_test framework/motor/motor_feedback_filter_test.c
  ${MC02_HOST_DJI_SOURCES} ../../framework/modules/motor/motor_pid.c
  ../../framework/platform/mc02/bsp/can/platform_can_periodic_stm32.c # 周期发送适配到测试队列。
  support/dji_can_unregister_fake.c # 此目标使用静态 CAN 测试实例。
  ../../framework/modules/motor/motor_feedback.c ../../framework/modules/algorithm/controller.c
  ../../framework/modules/algorithm/sample_filter.c ../../framework/modules/algorithm/math_utils.c
  ../../framework/runtime/safety/robot_safety.c)
target_include_directories(motor_chassis_safety_test BEFORE PRIVATE fakes/motor_safety fakes/motor_pid fakes/bsp_recovery)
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
add_executable(motor_single_safety_test framework/motor/motor_feedback_filter_test.c
  ${MC02_HOST_DJI_SOURCES} ../../framework/modules/motor/motor_pid.c
  ../../framework/runtime/can/robot_can_recovery_coordinator.c # 联合真实安全管理和电机反馈验证恢复协调。
  ../../framework/runtime/supervision/robot_control_feedback.c # 联合真实反馈和安全管理验证功能期限。
  ../../framework/runtime/supervision/robot_control_feedback_runtime.c # 复用固件周期提交入口，无需由测试复制反馈数据。
  ../../framework/runtime/can/robot_can_motor_recovery.c ../../framework/runtime/composition/module_plan.c # 使用真实车型映射处理生产驱动反馈。
  ../../framework/runtime/can/robot_can_runtime.c # 将电机、总线与真实安全管理共同用于恢复测试。
  ../../framework/platform/mc02/bsp/can/platform_can_periodic_stm32.c support/dji_can_unregister_fake.c
  ../../framework/modules/motor/motor_feedback.c ../../framework/modules/algorithm/controller.c
  ../../framework/modules/algorithm/sample_filter.c ../../framework/modules/algorithm/math_utils.c
  ../../framework/runtime/safety/robot_safety.c ../../framework/runtime/safety/can_recovery.c
  ../../framework/runtime/messaging/message_center.c) # 使用实际方向发布、撤销和队列发送前检查。
target_include_directories(motor_single_safety_test BEFORE PRIVATE fakes/motor_safety fakes/motor_pid fakes/bsp_recovery)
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
add_executable(motor_feedback_test framework/motor/motor_feedback_test.c ../../framework/modules/motor/motor_feedback.c)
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
