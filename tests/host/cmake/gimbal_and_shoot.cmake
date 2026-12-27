# 直接编译生产云台任务；仅将 INS、消息中心和电机操作接到固定的主机替身。
add_executable(gimbal_mode_test application/gimbal/gimbal_mode_test.c ../../application/gimbal/gimbal.c
  ../../application/gimbal/gimbal_pitch.c ../../application/gimbal/gimbal_follow.c ../../framework/modules/control/gimbal_smc.c ../../framework/modules/algorithm/controller.c)
target_include_directories(gimbal_mode_test BEFORE PRIVATE fakes/gimbal_mode)
target_include_directories(gimbal_mode_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES}
  ${MC02_TEST_APPLICATION_TOPICS_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MOTOR_INCLUDES}
  ../../framework/modules/motor/dji ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ../../framework/runtime/monitoring
  ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/contracts ${MC02_TEST_BSP_CAN_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_definitions(gimbal_mode_test PRIVATE MC02_PROFILE_BENCH_SAFE=1 MC02_HOST_TEST=1)
target_compile_options(gimbal_mode_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(gimbal_mode_test PRIVATE m)
add_test(NAME production_gimbal_mode_state_transitions COMMAND gimbal_mode_test)
add_executable(gimbal_single_mode_test application/gimbal/gimbal_mode_test.c ../../application/gimbal/gimbal.c
  ../../application/gimbal/gimbal_pitch.c ../../application/gimbal/gimbal_follow.c ../../framework/modules/control/gimbal_smc.c ../../framework/modules/algorithm/controller.c)
target_include_directories(gimbal_single_mode_test BEFORE PRIVATE fakes/gimbal_mode)
target_include_directories(gimbal_single_mode_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES}
  ${MC02_TEST_APPLICATION_TOPICS_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MOTOR_INCLUDES}
  ../../framework/modules/motor/dji ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ../../framework/runtime/monitoring
  ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/contracts ${MC02_TEST_BSP_CAN_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_definitions(gimbal_single_mode_test PRIVATE MC02_PROFILE_BENCH_SAFE=1 ONE_BOARD=1 MC02_HOST_TEST=1) # 单板路径检查命令代际。
target_compile_options(gimbal_single_mode_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(gimbal_single_mode_test PRIVATE m)
add_test(NAME production_gimbal_single_generation COMMAND gimbal_single_mode_test)
# 三轴构型：登记小 yaw、按配置限位钳位 pitch；不连接电机。
add_executable(gimbal_three_axis_test application/gimbal/gimbal_three_axis_test.c ../../application/gimbal/gimbal.c
  ../../application/gimbal/gimbal_pitch.c ../../application/gimbal/gimbal_follow.c ../../framework/modules/control/gimbal_smc.c ../../framework/modules/algorithm/controller.c)
target_include_directories(gimbal_three_axis_test BEFORE PRIVATE fakes/gimbal_mode)
target_include_directories(gimbal_three_axis_test PRIVATE . ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES}
  ${MC02_TEST_APPLICATION_TOPICS_INCLUDES} ${MC02_TEST_MODULES_IMU_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MOTOR_INCLUDES}
  ../../framework/modules/motor/dji ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ../../framework/runtime/monitoring
  ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/contracts ${MC02_TEST_BSP_CAN_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_definitions(gimbal_three_axis_test PRIVATE MC02_PROFILE_BENCH_SAFE=1 ONE_BOARD=1 MC02_HOST_TEST=1) # 与单板云台路径一致。
target_compile_options(gimbal_three_axis_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(gimbal_three_axis_test PRIVATE m)
# pitch 外部 IMU 闭环：目标钳位、输出方向、限幅与失效停止。
add_executable(gimbal_pitch_test application/gimbal/gimbal_pitch_test.c
  ../../application/gimbal/gimbal_pitch.c ../../application/gimbal/gimbal_follow.c ../../framework/modules/control/gimbal_smc.c ../../framework/modules/algorithm/controller.c)
target_include_directories(gimbal_pitch_test PRIVATE . ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES} ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_options(gimbal_pitch_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(gimbal_pitch_test PRIVATE m)
add_test(NAME production_gimbal_pitch_loop COMMAND gimbal_pitch_test)
# 整车调试版额外保存控制拍；主机只验证记录完整性，不推断机械稳定性。
add_executable(gimbal_pitch_trace_test application/gimbal/gimbal_pitch_trace_test.c
  ../../application/gimbal/gimbal_pitch.c ../../framework/modules/control/gimbal_smc.c ../../framework/modules/algorithm/controller.c)
target_include_directories(gimbal_pitch_trace_test PRIVATE . ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES} ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_definitions(gimbal_pitch_trace_test PRIVATE MC02_PROFILE_COMMISSIONING_INTEGRATED=1)
target_compile_options(gimbal_pitch_trace_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(gimbal_pitch_trace_test PRIVATE m)
add_test(NAME commissioning_gimbal_pitch_trace COMMAND gimbal_pitch_trace_test)
add_executable(gimbal_follow_test application/gimbal/gimbal_follow_test.c ../../application/gimbal/gimbal_follow.c)
target_include_directories(gimbal_follow_test PRIVATE . ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES})
target_compile_options(gimbal_follow_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(gimbal_follow_test PRIVATE m)
add_test(NAME production_gimbal_follow COMMAND gimbal_follow_test)
add_executable(commissioning_vehicle_plan_test application/commissioning/commissioning_vehicle_plan_test.c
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
  set(ROBOT_CMD_PERF_SOURCES benchmarks/robot_cmd_perf_test.c ../../application/cmd/robot_cmd.c
    ../../framework/modules/remote/remote_safety.c ../../application/topics/robot_topics.c
    ../../framework/runtime/safety/robot_safety.c ${MC02_HOST_MESSAGE_CENTER_SOURCES}
    ../../application/vision/vision_control.c ${MC02_HOST_DAEMON_SOURCES})
  function(add_robot_cmd_perf_target target)
    add_executable(${target} ${ROBOT_CMD_PERF_SOURCES})
    target_include_directories(${target} BEFORE PRIVATE fakes/robot_cmd)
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
add_executable(robot_cmd_dual_test application/robot_cmd_task_test.c ../../application/cmd/robot_cmd.c
  ../../framework/modules/remote/remote_safety.c ../../framework/runtime/safety/robot_safety.c
  ../../application/topics/robot_topics.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES} ../../application/vision/vision_control.c)
target_include_directories(robot_cmd_dual_test BEFORE PRIVATE fakes/robot_cmd)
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
add_executable(shoot_freshness_test application/shoot_freshness_test.c
  ../../application/shoot/shoot.c ../../application/topics/robot_topics.c
  ../../framework/runtime/safety/robot_safety.c # 使用真实安全管理验证发射任务的跨周期检查。
  ${MC02_HOST_MESSAGE_CENTER_SOURCES})
target_include_directories(shoot_freshness_test BEFORE PRIVATE fakes/shoot fakes/init_resource fakes/bsp_recovery)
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
