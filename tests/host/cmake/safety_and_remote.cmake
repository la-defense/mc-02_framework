add_executable(robot_safety_test framework/safety/robot_safety_test.c ../../framework/runtime/safety/robot_safety.c)
add_executable(robot_safety_control_test framework/safety/robot_safety_control_test.c ../../framework/runtime/safety/robot_safety.c)
target_include_directories(robot_safety_control_test BEFORE PRIVATE fakes/robot_cmd)
target_include_directories(robot_safety_control_test PRIVATE ../../framework/runtime/safety)
target_compile_options(robot_safety_control_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_safety_control_manager COMMAND robot_safety_control_test)
set_tests_properties(production_safety_control_manager PROPERTIES TIMEOUT 10)
target_include_directories(robot_safety_test BEFORE PRIVATE fakes/robot_cmd)
target_include_directories(robot_safety_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES}
  ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ../../framework/runtime/safety ${MC02_TEST_BSP_USART_INCLUDES})
add_test(NAME production_safety_reported_faults COMMAND robot_safety_test)
add_test(NAME production_safety_immediate_inhibit COMMAND robot_safety_test immediate)
add_test(NAME production_safety_fault_recovery_priority COMMAND robot_safety_test recovery)
add_test(NAME production_safety_init_failure_sticky COMMAND robot_safety_test init-failure)
add_test(NAME production_safety_reset_recovery_lockout COMMAND robot_safety_test reset-lockout)
add_executable(robot_safety_chassis_test framework/safety/robot_safety_chassis_test.c ../../framework/runtime/safety/robot_safety.c)
target_include_directories(robot_safety_chassis_test BEFORE PRIVATE fakes/robot_cmd)
target_include_directories(robot_safety_chassis_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES}
  ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ../../framework/runtime/safety ${MC02_TEST_BSP_USART_INCLUDES})
target_compile_definitions(robot_safety_chassis_test PRIVATE CHASSIS_BOARD=1)
add_test(NAME production_safety_chassis_remote_permit COMMAND robot_safety_chassis_test)
if(UNIX AND NOT APPLE)
  find_package(Threads REQUIRED)
  add_executable(robot_safety_thread_test framework/safety/robot_safety_test.c
    ../../framework/runtime/safety/robot_safety.c support/host_critical_model.c)
  target_include_directories(robot_safety_thread_test BEFORE PRIVATE fakes/remote fakes/robot_cmd)
  target_include_directories(robot_safety_thread_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES}
    ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ../../framework/runtime/safety ${MC02_TEST_BSP_USART_INCLUDES})
  target_compile_definitions(robot_safety_thread_test PRIVATE MC02_THREAD_CRITICAL=1 MC02_THREAD_TEST=1)
  target_link_libraries(robot_safety_thread_test PRIVATE Threads::Threads)
  add_test(NAME production_safety_concurrent_snapshot COMMAND robot_safety_thread_test threads)
  add_test(NAME production_safety_irq_restore COMMAND robot_safety_thread_test irq-restore)
  set_tests_properties(production_safety_concurrent_snapshot PROPERTIES TIMEOUT 10)
endif()
add_executable(remote_control_test framework/communication/remote_control_test.c ../../framework/platform/mc02/bsp/usart/bsp_usart.c
  ../../framework/modules/remote/remote_safety.c
  ../../framework/modules/input/std_cmd.c ../../framework/modules/input/std_cmd_remote.c # 联合真实遥控接收与人工转换。
  ../../framework/runtime/safety/can_recovery.c # 联合真实遥控来源验证恢复屏障。
  ${MC02_HOST_REMOTE_SOURCES} ${MC02_HOST_DAEMON_SOURCES} ../../framework/runtime/safety/robot_safety.c)
target_include_directories(remote_control_test BEFORE PRIVATE fakes/remote fakes/robot_cmd)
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
  add_executable(remote_control_thread_test framework/communication/remote_control_test.c ../../framework/platform/mc02/bsp/usart/bsp_usart.c
    ../../framework/modules/remote/remote_safety.c ${MC02_HOST_REMOTE_SOURCES}
    ${MC02_HOST_DAEMON_SOURCES} ../../framework/runtime/safety/robot_safety.c
    ../../framework/runtime/safety/can_recovery.c support/host_critical_model.c)
  target_include_directories(remote_control_thread_test BEFORE PRIVATE fakes/remote fakes/robot_cmd)
  target_include_directories(remote_control_thread_test PRIVATE ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_MODULES_REMOTE_INCLUDES}
    ../../framework/runtime/monitoring ../../framework/runtime/safety ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES}
    ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_APPLICATION_INCLUDES})
  target_compile_definitions(remote_control_thread_test PRIVATE
    MC02_THREAD_CRITICAL=1 MC02_REMOTE_THREAD_TEST=1)
  target_link_libraries(remote_control_thread_test PRIVATE Threads::Threads)
  add_test(NAME production_remote_concurrent_snapshot COMMAND remote_control_thread_test threads)
  set_tests_properties(production_remote_concurrent_snapshot PROPERTIES TIMEOUT 10)
endif()
add_executable(usart_snapshot_test platform/usart_snapshot_test.c ../../framework/platform/mc02/bsp/usart/bsp_usart.c)
target_compile_definitions(usart_snapshot_test PRIVATE MC02_UART_IRQ_TEST=1)
target_include_directories(usart_snapshot_test BEFORE PRIVATE fakes/remote)
target_include_directories(usart_snapshot_test PRIVATE ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES})
if(UNIX AND NOT APPLE)
  target_link_options(usart_snapshot_test PRIVATE -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=free)
endif()
add_test(NAME production_uart_immutable_dispatch COMMAND usart_snapshot_test)
add_test(NAME production_uart_registration_irq_state COMMAND usart_snapshot_test registration-irq)
add_test(NAME production_uart_start_retry COMMAND usart_snapshot_test start-retry) # 遗留接收忙时停止一次后重试成功。
set_tests_properties(production_uart_immutable_dispatch PROPERTIES TIMEOUT 10)
add_executable(remote_bench_test framework/communication/remote_control_test.c ../../framework/platform/mc02/bsp/usart/bsp_usart.c
  ${MC02_HOST_REMOTE_SOURCES} ../../framework/modules/remote/remote_safety.c
  ../../application/diagnostics/bench/remote_bench.c ${MC02_HOST_DAEMON_SOURCES} ../../framework/runtime/safety/robot_safety.c
  ../../framework/runtime/safety/can_recovery.c)
target_include_directories(remote_bench_test BEFORE PRIVATE fakes/remote fakes/robot_cmd)
target_include_directories(remote_bench_test PRIVATE ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_MODULES_REMOTE_INCLUDES}
  ../../framework/runtime/monitoring ../../framework/runtime/safety ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_APPLICATION_INCLUDES})
target_compile_definitions(remote_bench_test PRIVATE MC02_PROFILE_BENCH_SAFE=1 MC02_BENCH_RC_DIAGNOSTICS=1)
add_test(NAME production_remote_bench_never_ready COMMAND remote_bench_test)
add_executable(remote_command_integration_test application/remote_command_integration_test.c
  ../../framework/platform/mc02/bsp/usart/bsp_usart.c ${MC02_HOST_REMOTE_SOURCES} ../../framework/modules/remote/remote_safety.c
  ${MC02_HOST_DAEMON_SOURCES} ../../framework/runtime/safety/robot_safety.c ../../application/cmd/robot_cmd.c
  ../../application/topics/robot_topics.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES} ../../application/vision/vision_control.c)
target_include_directories(remote_command_integration_test BEFORE PRIVATE fakes/remote fakes/robot_cmd)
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
add_executable(pc_vision_integration_test application/remote_command_integration_test.c
  ../../framework/platform/mc02/bsp/usart/bsp_usart.c ${MC02_HOST_REMOTE_SOURCES} ../../framework/modules/remote/remote_safety.c
  ${MC02_HOST_DAEMON_SOURCES} ../../framework/runtime/safety/robot_safety.c ../../application/cmd/robot_cmd.c
  ../../application/topics/robot_topics.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES} ../../application/vision/vision_control.c)
target_include_directories(pc_vision_integration_test BEFORE PRIVATE fakes/remote fakes/robot_cmd)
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
add_executable(vision_limits_test application/vision_limits_test.c ../../application/vision/vision_control.c)
target_include_directories(vision_limits_test PRIVATE ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES})
if(UNIX)
  target_link_libraries(vision_limits_test PRIVATE m)
endif()
add_test(NAME vision_mechanical_limits_and_conversion COMMAND vision_limits_test)
