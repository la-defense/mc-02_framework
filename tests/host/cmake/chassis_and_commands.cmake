add_executable(chassis_motion_test application/chassis/chassis_motion_test.c ../../application/chassis/chassis_motion.c
    ../../framework/modules/kinematics/chassis_kinematics.c ../../framework/modules/kinematics/mecanum.c ../../framework/modules/kinematics/omni.c)
target_include_directories(chassis_motion_test BEFORE PRIVATE fakes/chassis)
target_include_directories(chassis_motion_test PRIVATE ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES})
target_link_libraries(chassis_motion_test PRIVATE mc02_dsp_host)
if(UNIX)
  target_link_libraries(chassis_motion_test PRIVATE m)
endif()
add_test(NAME production_chassis_motion_limits COMMAND chassis_motion_test)
foreach(chassis_limits_profile IN ITEMS configured unconfigured)
  set(target chassis_task_${chassis_limits_profile}_test)
  add_executable(${target} application/chassis/chassis_task_test.c
    ../../application/chassis/chassis.c ../../framework/platform/mc02/bsp/adapters/chassis_supercap_legacy.c ../../application/chassis/chassis_motion.c
    ../../framework/modules/kinematics/chassis_kinematics.c ../../framework/modules/kinematics/mecanum.c ../../framework/modules/kinematics/omni.c
    ../../application/topics/robot_topics.c
    ${MC02_HOST_MESSAGE_CENTER_SOURCES})
  target_include_directories(${target} BEFORE PRIVATE fakes/chassis)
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
add_executable(chassis_dual_topic_test application/chassis/chassis_task_test.c
  ../../application/chassis/chassis.c ../../framework/platform/mc02/bsp/adapters/chassis_supercap_legacy.c ../../application/chassis/chassis_motion.c
    ../../framework/modules/kinematics/chassis_kinematics.c ../../framework/modules/kinematics/mecanum.c ../../framework/modules/kinematics/omni.c
  ../../application/topics/robot_topics.c ${MC02_HOST_MESSAGE_CENTER_SOURCES}
  ../../framework/runtime/safety/robot_safety.c)
target_include_directories(chassis_dual_topic_test BEFORE PRIVATE fakes/chassis fakes/bsp_recovery)
target_include_directories(chassis_dual_topic_test PRIVATE ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES}
  ../../framework/contracts ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES}
  ../../framework/runtime/safety ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_BOARD_INCLUDES})
target_compile_definitions(chassis_dual_topic_test PRIVATE CHASSIS_BOARD=1 CHASSIS_TASK_EXPECT_CONFIGURED=1
  CHASSIS_MOTION_LIMITS_CONFIGURED=1 CHASSIS_MAX_WZ_DEG_S=10.0f
  CHASSIS_ROTATE_WZ_DEG_S=8.0f CHASSIS_MAX_MOTOR_SPEED_DEG_S=10000.0f)
target_link_libraries(chassis_dual_topic_test PRIVATE mc02_dsp_host m)
add_test(NAME production_chassis_dual_topic_invalidation COMMAND chassis_dual_topic_test)
set_tests_properties(production_chassis_dual_topic_invalidation PROPERTIES TIMEOUT 10)
add_executable(chassis_bridge_integration_test application/chassis/chassis_task_test.c
  ../../application/chassis/chassis.c ../../framework/platform/mc02/bsp/adapters/chassis_supercap_legacy.c ../../application/chassis/chassis_motion.c
    ../../framework/modules/kinematics/chassis_kinematics.c ../../framework/modules/kinematics/mecanum.c ../../framework/modules/kinematics/omni.c
  ../../application/topics/robot_topics.c ../../application/topics/chassis_topic_codec.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES} ../../framework/modules/communication/can/can_topic_link.c
  ../../framework/modules/communication/can/can_topic_bridge.c ../../framework/modules/communication/can/can_topic_transport.c
  ../../framework/modules/communication/can/can_topic_wire.c ../../framework/modules/communication/can/can_time_sync.c
  ../../framework/modules/communication/time_sync/time_mapping.c ../../framework/runtime/safety/robot_safety.c support/platform_can_request_fake.c
  support/platform_can_rx_fake.c ../../framework/platform/mc02/bsp/can/platform_can_rx_stm32.c)
target_include_directories(chassis_bridge_integration_test BEFORE PRIVATE fakes/chassis fakes/can_comm fakes/bsp_recovery)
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
add_executable(chassis_generated_cap_test application/chassis/chassis_task_test.c
  ../../application/chassis/chassis.c ../../framework/platform/mc02/bsp/adapters/chassis_supercap_legacy.c ../../application/chassis/chassis_motion.c
  ../../framework/modules/kinematics/chassis_kinematics.c ../../framework/modules/kinematics/mecanum.c
  ../../framework/modules/kinematics/omni.c ../../application/topics/robot_topics.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES})
target_include_directories(chassis_generated_cap_test BEFORE PRIVATE fakes/chassis fakes/chassis_generated)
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
add_executable(robot_cmd_task_test application/robot_cmd_task_test.c ../../application/cmd/robot_cmd.c
  ../../framework/modules/remote/remote_safety.c
  ../../application/topics/robot_topics.c
  ../../framework/runtime/safety/robot_safety.c ${MC02_HOST_MESSAGE_CENTER_SOURCES}
  ../../application/vision/vision_control.c)
add_executable(robot_cmd_generated_manual_test application/robot_cmd_task_test.c ../../application/cmd/robot_cmd.c
  ../../application/cmd/robot_manual_motion.c ../../framework/modules/input/std_cmd.c
  ../../framework/modules/input/std_cmd_remote.c ../../framework/modules/remote/remote_safety.c
  ../../application/topics/robot_topics.c ../../framework/runtime/safety/robot_safety.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES} ../../application/vision/vision_control.c) # 使用生产命令与适配实现检查生成配置。
target_include_directories(robot_cmd_generated_manual_test BEFORE PRIVATE fakes/robot_cmd_generated fakes/robot_cmd)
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
add_executable(commissioning_chassis_cmd_test application/commissioning/commissioning_chassis_cmd_test.c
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
target_include_directories(commissioning_chassis_cmd_test BEFORE PRIVATE fakes/commissioning_chassis fakes/motor_pid)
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
add_executable(commissioning_vehicle_cmd_test application/commissioning/commissioning_vehicle_cmd_test.c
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
# 用同一批遥控、反馈和消息替身走 USB 导航版，不能只测独立的帧解析。
get_target_property(vehicle_command_sources commissioning_vehicle_cmd_test SOURCES)
get_target_property(vehicle_command_defines commissioning_vehicle_cmd_test COMPILE_DEFINITIONS)
add_executable(commissioning_navigation_test ${vehicle_command_sources}
    ../../application/navigation/sentry_navigation.c ../../framework/common/checksum/crc.c)
target_include_directories(commissioning_navigation_test PRIVATE ${vehicle_command_includes}
    ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES} ${MC02_TEST_BSP_USB_INCLUDES})
target_compile_definitions(commissioning_navigation_test PRIVATE ${vehicle_command_defines}
    MC02_PROFILE_COMMISSIONING_NAVIGATION=1)
target_compile_options(commissioning_navigation_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(commissioning_navigation_test PRIVATE m)
add_test(NAME production_commissioning_usb_navigation COMMAND commissioning_navigation_test)
# 整车必须用实际话题目录登记两组命令，避免替身隐藏单机构条件编译遗漏。
add_executable(commissioning_vehicle_topics_test application/commissioning/commissioning_vehicle_topics_test.c
    ../../application/topics/robot_topics.c ../../framework/runtime/messaging/message_center.c)
target_include_directories(commissioning_vehicle_topics_test PRIVATE ${vehicle_command_includes})
target_compile_definitions(commissioning_vehicle_topics_test PRIVATE ONE_BOARD=1 MC02_CONFIG_GENERATED=1
    MC02_PROFILE_COMMISSIONING_VEHICLE=1 MC02_PROFILE_COMMISSIONING_GIMBAL=1 MC02_PROFILE_COMMISSIONING_CHASSIS=1)
target_compile_options(commissioning_vehicle_topics_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_commissioning_vehicle_real_topics COMMAND commissioning_vehicle_topics_test)


add_test(NAME production_commissioning_chassis_rate_wrap COMMAND commissioning_chassis_cmd_test wrap) # 速度步长不受毫秒回绕影响。
# 实测底盘配置：核对几何、限值与人工映射的取值，并要求未确认方向时拒绝准备几何。
add_executable(sentinel_chassis_config_test vehicle/sentinel_chassis_config_test.c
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
target_include_directories(robot_cmd_task_test BEFORE PRIVATE fakes/robot_cmd)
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
add_executable(robot_cmd_vision_test application/robot_cmd_task_test.c ../../application/cmd/robot_cmd.c
  ../../framework/modules/remote/remote_safety.c
  ../../application/topics/robot_topics.c
  ../../framework/runtime/safety/robot_safety.c ${MC02_HOST_MESSAGE_CENTER_SOURCES}
  ../../application/vision/vision_control.c)
target_include_directories(robot_cmd_vision_test BEFORE PRIVATE fakes/robot_cmd)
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
add_executable(robot_cmd_v2_test application/robot_cmd_v2_test.c ../../application/cmd/robot_cmd.c
  ../../framework/modules/remote/remote_safety.c ../../application/topics/robot_topics.c
  ../../framework/runtime/safety/robot_safety.c ${MC02_HOST_MESSAGE_CENTER_SOURCES}
  ../../application/vision/vision_control.c)
target_include_directories(robot_cmd_v2_test BEFORE PRIVATE fakes/robot_cmd fakes/init_resource)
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
