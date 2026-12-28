add_executable(quaternion_ekf_inv_sqrt_test framework/algorithms/quaternion_ekf_inv_sqrt_test.c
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

add_executable(attitude_filter_test framework/algorithms/attitude_filter_test.c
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

add_executable(message_freshness_test framework/runtime/message_freshness_test.c ${MC02_HOST_MESSAGE_CENTER_SOURCES})
target_include_directories(message_freshness_test BEFORE PRIVATE fakes/init_resource)
target_include_directories(message_freshness_test PRIVATE ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES})
add_test(NAME message_freshness_age_and_snapshot_consistency COMMAND message_freshness_test)
set_tests_properties(message_freshness_age_and_snapshot_consistency PROPERTIES TIMEOUT 10)
add_executable(message_center_capacity_test framework/runtime/message_center_capacity_test.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES})
target_include_directories(message_center_capacity_test BEFORE PRIVATE fakes/init_resource)
target_include_directories(message_center_capacity_test PRIVATE ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES})
add_test(NAME production_message_center_payload_storage_capacity COMMAND message_center_capacity_test)
set_tests_properties(production_message_center_payload_storage_capacity PROPERTIES TIMEOUT 10)
add_executable(message_center_pair_test framework/runtime/message_center_pair_test.c ${MC02_HOST_MESSAGE_CENTER_SOURCES}) # 使用生产消息中心测试成对登记。
add_executable(message_center_source_deadline_test framework/runtime/message_center_source_deadline_test.c ${MC02_HOST_MESSAGE_CENTER_SOURCES}) # 来源和发布期限各自检查。
target_include_directories(message_center_source_deadline_test BEFORE PRIVATE fakes/init_resource) # 复用主机锁替身。
target_include_directories(message_center_source_deadline_test PRIVATE . ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES}) # 引入断言和消息接口。
add_test(NAME production_message_center_source_deadline COMMAND message_center_source_deadline_test) # 检查重复发布、边界和回绕。
target_include_directories(message_center_pair_test BEFORE PRIVATE fakes/init_resource) # 复用主机锁替身。
target_include_directories(message_center_pair_test PRIVATE . ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES}) # 引入测试断言和公共接口。
add_test(NAME production_message_center_pair_payload_capacity COMMAND message_center_pair_test payload) # 订阅负载不足。
add_test(NAME production_message_center_pair_publisher_capacity COMMAND message_center_pair_test publishers) # 发布槽不足。
if(UNIX AND NOT APPLE)
  find_package(Threads REQUIRED)
  add_executable(message_center_thread_test framework/runtime/message_center_thread_test.c
    ${MC02_HOST_MESSAGE_CENTER_SOURCES})
  target_include_directories(message_center_thread_test BEFORE PRIVATE fakes/message_center_thread)
  target_include_directories(message_center_thread_test PRIVATE ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES})
  target_link_libraries(message_center_thread_test PRIVATE Threads::Threads)
  target_compile_options(message_center_thread_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME production_message_center_cross_thread_snapshot COMMAND message_center_thread_test)
  set_tests_properties(production_message_center_cross_thread_snapshot PROPERTIES TIMEOUT 10)

  # 对比生产复制读写与只读租约视图模型；模型只用于评估，不进入固件。
  add_executable(message_center_pointer_eval_test framework/runtime/message_center_pointer_eval_test.c
    ../../application/topics/robot_topics.c ${MC02_HOST_MESSAGE_CENTER_SOURCES})
  target_include_directories(message_center_pointer_eval_test BEFORE PRIVATE
    fakes/message_center_thread fakes/robot_cmd)
  target_include_directories(message_center_pointer_eval_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES}
    ${MC02_TEST_APPLICATION_TOPICS_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} ../../framework/contracts ${MC02_TEST_MODULES_IMU_INCLUDES}
    ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_MODULES_ALGORITHM_INCLUDES}
    ${MC02_TEST_BSP_USART_INCLUDES})
  target_compile_definitions(message_center_pointer_eval_test PRIVATE ONE_BOARD=1)
  target_compile_options(message_center_pointer_eval_test PRIVATE -Wall -Wextra -Werror
    -fno-builtin-memcpy -include ${CMAKE_CURRENT_SOURCE_DIR}/fakes/robot_cmd/main.h)
  target_link_options(message_center_pointer_eval_test PRIVATE -Wl,--wrap=memcpy)
  target_link_libraries(message_center_pointer_eval_test PRIVATE Threads::Threads m)
  add_test(NAME production_message_center_pointer_interface_evaluation
    COMMAND message_center_pointer_eval_test)
  set_tests_properties(production_message_center_pointer_interface_evaluation
    PROPERTIES TIMEOUT 10)

  add_executable(dwt_timeline_thread_test platform/dwt_timeline_thread_test.c
    ../../framework/platform/mc02/bsp/dwt/bsp_dwt.c support/host_critical_model.c)
  target_include_directories(dwt_timeline_thread_test BEFORE PRIVATE fakes/dwt_thread)
  target_include_directories(dwt_timeline_thread_test PRIVATE ${MC02_TEST_BSP_DWT_INCLUDES})
  target_link_libraries(dwt_timeline_thread_test PRIVATE Threads::Threads m)
  target_compile_options(dwt_timeline_thread_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
  add_test(NAME production_dwt_timeline_atomic_snapshot COMMAND dwt_timeline_thread_test)
  set_tests_properties(production_dwt_timeline_atomic_snapshot PROPERTIES TIMEOUT 10)
endif()
add_executable(can_comm_freshness_test framework/communication/can_comm_freshness_test.c ../../framework/modules/communication/legacy/can_comm.c)
target_include_directories(can_comm_freshness_test BEFORE PRIVATE fakes/can_comm)
target_include_directories(can_comm_freshness_test PRIVATE ${MC02_TEST_MODULES_CAN_COMM_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES})
if(UNIX)
  target_compile_options(can_comm_freshness_test PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(can_comm_freshness_test PRIVATE -Wl,--gc-sections)
endif()
add_test(NAME can_comm_crc_and_snapshot_expiry COMMAND can_comm_freshness_test)
add_executable(can_topic_wire_test framework/communication/can_topic_wire_test.c ../../framework/modules/communication/can/can_topic_wire.c)
target_include_directories(can_topic_wire_test PRIVATE ${MC02_TEST_MODULES_CAN_COMM_INCLUDES})
target_link_libraries(can_topic_wire_test PRIVATE mc02_software_crc)
target_compile_options(can_topic_wire_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
add_test(NAME production_can_topic_wire COMMAND can_topic_wire_test)
set_tests_properties(production_can_topic_wire PROPERTIES TIMEOUT 10)
add_executable(can_time_sync_test framework/communication/can_time_sync_test.c
  ../../framework/modules/communication/can/can_time_sync.c ../../framework/modules/communication/time_sync/time_mapping.c support/platform_can_request_fake.c)
target_include_directories(can_time_sync_test BEFORE PRIVATE fakes/can_comm)
target_include_directories(can_time_sync_test PRIVATE ${MC02_TEST_MODULES_CAN_COMM_INCLUDES} ../../framework/modules/communication/time_sync)
target_link_libraries(can_time_sync_test PRIVATE mc02_software_crc)
target_compile_options(can_time_sync_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
add_test(NAME production_can_time_sync COMMAND can_time_sync_test)
set_tests_properties(production_can_time_sync PROPERTIES TIMEOUT 10)
add_executable(can_topic_transport_test framework/communication/can_topic_transport_test.c
  ../../framework/modules/communication/can/can_topic_transport.c ../../framework/modules/communication/can/can_topic_wire.c)
target_include_directories(can_topic_transport_test BEFORE PRIVATE fakes/can_comm)
target_include_directories(can_topic_transport_test PRIVATE ${MC02_TEST_MODULES_CAN_COMM_INCLUDES})
target_link_libraries(can_topic_transport_test PRIVATE mc02_software_crc)
target_compile_options(can_topic_transport_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
add_test(NAME production_can_topic_transport COMMAND can_topic_transport_test)
set_tests_properties(production_can_topic_transport PROPERTIES TIMEOUT 10)
add_executable(can_topic_bridge_test framework/communication/can_topic_bridge_test.c ../../framework/modules/communication/can/can_topic_bridge.c
  ../../framework/modules/communication/can/can_topic_transport.c ../../framework/modules/communication/can/can_topic_wire.c
  ../../framework/modules/communication/can/can_topic_link.c ../../framework/modules/communication/can/can_time_sync.c ../../framework/modules/communication/time_sync/time_mapping.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES} ../../application/topics/chassis_topic_codec.c support/platform_can_request_fake.c
  support/platform_can_rx_fake.c ../../framework/platform/mc02/bsp/can/platform_can_rx_stm32.c)
target_include_directories(can_topic_bridge_test BEFORE PRIVATE fakes/can_comm fakes/init_resource fakes/chassis)
target_include_directories(can_topic_bridge_test PRIVATE ${MC02_TEST_MODULES_CAN_COMM_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/modules/communication/time_sync ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_TOPICS_INCLUDES})
target_link_libraries(can_topic_bridge_test PRIVATE mc02_software_crc)
target_compile_options(can_topic_bridge_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
add_test(NAME production_can_topic_bridge COMMAND can_topic_bridge_test)
set_tests_properties(production_can_topic_bridge PROPERTIES TIMEOUT 10)
foreach(role IN ITEMS CHASSIS_BOARD GIMBAL_BOARD)
  string(TOLOWER ${role} role_name)
  set(robot_can_bridge_test_sources framework/communication/robot_can_bridge_test.c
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
    fakes/can_bridge fakes/can_comm fakes/init_resource fakes/chassis fakes/bsp_recovery)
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
add_executable(chassis_topic_codec_test application/chassis/chassis_topic_codec_test.c ../../application/topics/chassis_topic_codec.c)
target_include_directories(chassis_topic_codec_test BEFORE PRIVATE fakes/chassis)
target_include_directories(chassis_topic_codec_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_TOPICS_INCLUDES})
target_compile_options(chassis_topic_codec_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
add_test(NAME production_chassis_topic_codec COMMAND chassis_topic_codec_test)
set_tests_properties(production_chassis_topic_codec PROPERTIES TIMEOUT 10)
add_executable(init_resource_test framework/runtime/init_resource_test.c
  ${MC02_HOST_DAEMON_SOURCES} ${MC02_HOST_MESSAGE_CENTER_SOURCES})
target_include_directories(init_resource_test BEFORE PRIVATE fakes/init_resource)
target_include_directories(init_resource_test PRIVATE ${MC02_TEST_BSP_DWT_INCLUDES} ../../framework/runtime/monitoring
  ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/modules/alarm)
if(UNIX AND NOT APPLE)
  target_compile_options(init_resource_test PRIVATE -ffunction-sections -fdata-sections)
  target_link_options(init_resource_test PRIVATE -Wl,--gc-sections
    -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=free)
endif()
add_test(NAME production_init_resource_failures COMMAND init_resource_test)
add_executable(iic_registration_test platform/iic_registration_test.c
  ../../framework/platform/mc02/bsp/i2c/bsp_iic.c ../../framework/modules/sensors/tfmini_plus/tfminiplus.c
  ../../framework/modules/sensors/ist8310/ist8310.c)
target_include_directories(iic_registration_test BEFORE PRIVATE fakes/iic_registration)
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
add_executable(init_diagnostic_test framework/runtime/init_diagnostic_test.c ../../framework/runtime/startup/init_diagnostic.c)
target_include_directories(init_diagnostic_test BEFORE PRIVATE fakes/init_diagnostic)
target_include_directories(init_diagnostic_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
add_test(NAME production_init_diagnostic_preserves_first_failure COMMAND init_diagnostic_test first-failure)
add_test(NAME production_init_diagnostic_event_ring COMMAND init_diagnostic_test history)
set_tests_properties(production_init_diagnostic_preserves_first_failure
  production_init_diagnostic_event_ring PROPERTIES TIMEOUT 10)
# 旧分配器测试替换为调用者工作区、无分配及失败原值测试。
add_executable(kalman_filter_init_test framework/algorithms/kalman_filter_init_test.c)
target_link_libraries(kalman_filter_init_test PRIVATE mc02_kf)
add_test(NAME production_kalman_workspace_and_results COMMAND kalman_filter_init_test)
# 单个用例超过 10 秒就判失败，与上面各条保持一致；不写这条会落到默认的 1500 秒，
# 用例卡住时整轮 ctest 要白等 25 分钟才报错。
set_tests_properties(production_kalman_workspace_and_results PROPERTIES TIMEOUT 10)
add_executable(dsp_numeric_test framework/algorithms/dsp_numeric_test.c)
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
add_executable(ins_filter_test framework/devices/ins_filter_test.c ../../framework/modules/imu/ins_task.c
  ../../application/vision/ins_telemetry.c ${MC02_HOST_SENTINEL_CONFIG_DIR}/imu_mount.c
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c # 使用测试的任务锁和模拟毫秒时钟。
  ../../framework/platform/mc02/bsp/bindings/ins_sensor_mc02.c # 用板级适配器连接传感器替身。
  ../../framework/platform/mc02/bsp/bindings/board_spi_stm32.c ../../framework/platform/mc02/bsp/bindings/board_gpio_stm32.c # 使用真实资源映射。
  ../../framework/platform/mc02/bsp/adapters/platform_probe_stm32.c # 用同一短时探针后端连接测试时钟。
  ../../framework/modules/algorithm/attitude_filter.c ../../framework/modules/algorithm/QuaternionEKF.c
  ../../framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion/FusionAhrs.c)
target_include_directories(ins_filter_test BEFORE PRIVATE fakes/ins_filter)
target_include_directories(ins_filter_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ../../framework/modules/sensors/bmi088
  ../../framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_DWT_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_definitions(ins_filter_test PRIVATE MC02_VISION_PROTOCOL_V2=1
  MC02_ATTITUDE_FILTER_ENABLE_BOTH_BACKENDS=1 MC02_IMU_BACKEND_FUSION=0)
target_link_libraries(ins_filter_test PRIVATE mc02_kf mc02_numeric)
get_target_property(ins_filter_sources ins_filter_test SOURCES)
# 用真实姿态任务验证综合版 SP 发送的数据来源，不把 V2 的独立 IMU 帧混进来。
add_executable(ins_sp_sample_test ${ins_filter_sources})
get_target_property(ins_filter_includes ins_filter_test INCLUDE_DIRECTORIES)
target_include_directories(ins_sp_sample_test PRIVATE ${ins_filter_includes})
target_compile_definitions(ins_sp_sample_test PRIVATE MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION=1
  MC02_ATTITUDE_FILTER_ENABLE_BOTH_BACKENDS=1 MC02_IMU_BACKEND_FUSION=0)
target_link_libraries(ins_sp_sample_test PRIVATE mc02_kf mc02_numeric)
add_test(NAME production_integrated_sp_imu_sample COMMAND ins_sp_sample_test)
mc02_apply_format_diagnostics(ins_sp_sample_test)

# 使用同一生产姿态路径，模拟车型计划中辅助温控已失败。
add_executable(ins_heater_degraded_test ${ins_filter_sources})
target_include_directories(ins_heater_degraded_test BEFORE PRIVATE fakes/ins_heater_degraded fakes/ins_filter)
target_include_directories(ins_heater_degraded_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ../../framework/modules/sensors/bmi088
  ../../framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_DWT_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_definitions(ins_heater_degraded_test PRIVATE MC02_CONFIG_GENERATED=1 INS_TEST_HEATER_DEGRADED=1
  MC02_VISION_PROTOCOL_V2=1 MC02_ATTITUDE_FILTER_ENABLE_BOTH_BACKENDS=1 MC02_IMU_BACKEND_FUSION=0)
target_link_libraries(ins_heater_degraded_test PRIVATE mc02_kf mc02_numeric)
add_test(NAME production_ins_auxiliary_heater_degraded COMMAND ins_heater_degraded_test)
set_tests_properties(production_ins_auxiliary_heater_degraded PROPERTIES TIMEOUT 10)
add_test(NAME production_ins_filter_validity_and_recovery COMMAND ins_filter_test)
# 换标定后必须先撤销旧姿态，恢复时保留累计偏航。
add_test(NAME production_ins_recalibrate COMMAND ins_filter_test --recalibrate)
set_tests_properties(production_ins_recalibrate PROPERTIES TIMEOUT 10)
add_test(NAME production_ins_bmi088_registration_failure COMMAND ins_filter_test --bmi-registration-failure)
add_test(NAME production_ins_unconfigured_sensor COMMAND ins_filter_test --unconfigured)
add_test(NAME production_ins_numeric_init_failure COMMAND ins_filter_test --math-failure)
foreach(direction IN ITEMS tilt inverted zero short)
  add_test(NAME production_ins_numeric_initial_${direction} COMMAND ins_filter_test --initial-${direction})
  set_tests_properties(production_ins_numeric_initial_${direction} PROPERTIES TIMEOUT 10)
endforeach()
set_tests_properties(production_ins_numeric_init_failure PROPERTIES TIMEOUT 10)
add_executable(ins_filter_fusion_test framework/devices/ins_filter_test.c ../../framework/modules/imu/ins_task.c
  ../../application/vision/ins_telemetry.c ${MC02_HOST_SENTINEL_CONFIG_DIR}/imu_mount.c
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c # 与 EKF 测试使用相同的平台同步入口。
  ../../framework/platform/mc02/bsp/bindings/ins_sensor_mc02.c # 同时验证板级传感器适配。
  ../../framework/platform/mc02/bsp/bindings/board_spi_stm32.c ../../framework/platform/mc02/bsp/bindings/board_gpio_stm32.c # 验证相同板级绑定。
  ../../framework/platform/mc02/bsp/adapters/platform_probe_stm32.c # 保留测试原有的耗时探针替身。
  ../../framework/modules/algorithm/attitude_filter.c ../../framework/modules/algorithm/QuaternionEKF.c
  ../../framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion/FusionAhrs.c)
target_include_directories(ins_filter_fusion_test BEFORE PRIVATE fakes/ins_filter)
target_include_directories(ins_filter_fusion_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ../../framework/modules/sensors/bmi088
  ../../framework/platform/mc02/cubemx/Middlewares/Third_Party/Fusion ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_DWT_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_definitions(ins_filter_fusion_test PRIVATE MC02_VISION_PROTOCOL_V2=1
  MC02_ATTITUDE_FILTER_ENABLE_BOTH_BACKENDS=1 MC02_IMU_BACKEND_FUSION=1)
target_link_libraries(ins_filter_fusion_test PRIVATE mc02_kf mc02_numeric)
add_test(NAME production_ins_fusion_backend_validity_and_recovery COMMAND ins_filter_fusion_test)
# 换标定后必须先撤销旧姿态，恢复时保留累计偏航。
add_test(NAME production_ins_fusion_recalibrate COMMAND ins_filter_fusion_test --recalibrate)
set_tests_properties(production_ins_fusion_recalibrate PROPERTIES TIMEOUT 10)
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
  add_executable(kf_matrix_failure_test framework/algorithms/kf_matrix_failure_test.c)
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
