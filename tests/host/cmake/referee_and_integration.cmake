# 裁判协议测试使用可控句柄；板级映射由遥控测试单独验证。
add_library(mc02_referee_header_portable OBJECT contracts/referee_public_header.c)
# 只提供通用发送类型所在目录，不提供芯片或 RTOS 头目录。
target_include_directories(mc02_referee_header_portable PRIVATE ${MC02_TEST_BSP_USART_INCLUDES})
mc02_apply_format_diagnostics(mc02_referee_header_portable)
add_library(mc02_vision_header_portable OBJECT contracts/vision_public_header.c)
# UART 发送结果类型是框架头，不需要芯片或 RTOS 目录。
target_include_directories(mc02_vision_header_portable PRIVATE
  ${MC02_TEST_BSP_USART_INCLUDES} ../../framework/modules/communication/vision)
mc02_apply_format_diagnostics(mc02_vision_header_portable)
foreach(target IN ITEMS crc_protocol_test referee_ui_test referee_snapshot_test referee_budget_test uart_ui_integration_test uart_stream_test uart_tx_callers_test)
  target_sources(${target} PRIVATE support/protocol_uart_binding_fake.c)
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

add_executable(gimbal_smc_test application/gimbal/gimbal_smc_test.c ../../framework/modules/control/gimbal_smc.c)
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

add_executable(commissioning_loader_test application/commissioning/commissioning_loader_test.c ../../application/cmd/commissioning/commissioning_loader.c)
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
add_executable(commissioning_friction_test application/commissioning/commissioning_friction_test.c ../../application/cmd/commissioning/commissioning_friction.c)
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
add_executable(friction_pair_dispatch_test framework/motor/dm_motor_test.c ${MC02_HOST_DM_SOURCES}
  ../../framework/platform/mc02/bsp/can/bsp_can.c ../../framework/platform/mc02/bsp/adapters/platform_dispatch_stm32.c ${MC02_HOST_DAEMON_SOURCES})
target_include_directories(friction_pair_dispatch_test PRIVATE ${dm_dispatch_includes})
target_compile_definitions(friction_pair_dispatch_test PRIVATE DM_TEST_GIMBAL_DISPATCH=1 MC02_PROFILE_COMMISSIONING_FRICTION=1)
target_compile_options(friction_pair_dispatch_test PRIVATE -Wall -Wextra -Werror -Wno-type-limits -ffunction-sections -fdata-sections)
target_link_options(friction_pair_dispatch_test PRIVATE -Wl,--gc-sections)
mc02_apply_format_diagnostics(friction_pair_dispatch_test)
add_test(NAME production_friction_pair_can_dispatch COMMAND friction_pair_dispatch_test friction-pair)

# 同一生产入口以联动宏构建，验证第三台拨弹电机和独立许可。
add_executable(commissioning_shooter_test application/commissioning/commissioning_friction_test.c ../../application/cmd/commissioning/commissioning_friction.c)
target_include_directories(commissioning_shooter_test PRIVATE ${vehicle_command_includes})
target_compile_definitions(commissioning_shooter_test PRIVATE ONE_BOARD=1 MC02_CONFIG_GENERATED=1 MC02_PROFILE_COMMISSIONING_FRICTION=1 MC02_PROFILE_COMMISSIONING_SHOOTER=1)
target_compile_options(commissioning_shooter_test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(commissioning_shooter_test PRIVATE m)
mc02_apply_format_diagnostics(commissioning_shooter_test)
add_test(NAME production_commissioning_shooter_interlocks_brake COMMAND commissioning_shooter_test)
add_test(NAME production_commissioning_shooter_loader_startup_failure COMMAND commissioning_shooter_test partial-loader)

add_test(NAME production_dji_shooter_test_role COMMAND motor_single_safety_test single-shooter-test-role)

# 新整车输入矩阵复用真实规划和已验收发射引擎，不连接探针。
add_executable(integrated_rc_mode_test application/commissioning/integrated_rc_mode_test.c ../../application/cmd/vehicle/integrated_rc_mode.c)
target_include_directories(integrated_rc_mode_test PRIVATE ${MC02_TEST_APPLICATION_CMD_INCLUDES})
target_compile_options(integrated_rc_mode_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_integrated_rc_modes COMMAND integrated_rc_mode_test)

add_executable(integrated_shooter_test application/commissioning/integrated_shooter_test.c ../../application/cmd/commissioning/commissioning_friction.c)
target_include_directories(integrated_shooter_test PRIVATE ${vehicle_command_includes})
target_compile_definitions(integrated_shooter_test PRIVATE ONE_BOARD=1 MC02_CONFIG_GENERATED=1 MC02_PROFILE_COMMISSIONING_INTEGRATED=1 MC02_PROFILE_COMMISSIONING_SHOOTER=1)
target_compile_options(integrated_shooter_test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(integrated_shooter_test PRIVATE m)
add_test(NAME production_integrated_shooter_external COMMAND integrated_shooter_test)
add_executable(integrated_vision_shooter_test application/commissioning/integrated_shooter_test.c ../../application/cmd/commissioning/commissioning_friction.c)
target_include_directories(integrated_vision_shooter_test PRIVATE ${vehicle_command_includes})
target_compile_definitions(integrated_vision_shooter_test PRIVATE ONE_BOARD=1 MC02_CONFIG_GENERATED=1 MC02_PROFILE_COMMISSIONING_INTEGRATED=1 MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION=1 MC02_PROFILE_COMMISSIONING_SHOOTER=1)
target_compile_options(integrated_vision_shooter_test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(integrated_vision_shooter_test PRIVATE m)
add_test(NAME production_integrated_vision_shooter COMMAND integrated_vision_shooter_test)
add_executable(commissioning_integrated_cmd_test application/commissioning/commissioning_integrated_cmd_test.c
    ../../application/cmd/vehicle/commissioning_integrated_cmd.c ../../application/cmd/vehicle/integrated_rc_mode.c
    ../../application/cmd/vehicle/commissioning_vehicle_plan.c ../../application/gimbal/gimbal_input_validation.c
    ${MC02_HOST_SENTINEL_CONFIG_DIR}/gimbal_input.c
    ../../application/gimbal/gimbal_follow.c ../../framework/modules/input/std_cmd.c ../../framework/modules/input/std_cmd_remote.c)
target_include_directories(commissioning_integrated_cmd_test PRIVATE ${vehicle_command_includes} ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES})
target_compile_definitions(commissioning_integrated_cmd_test PRIVATE ONE_BOARD=1 MC02_CONFIG_GENERATED=1 MC02_PROFILE_COMMISSIONING_INTEGRATED=1 MC02_PROFILE_COMMISSIONING_SHOOTER=1 MC02_PROFILE_COMMISSIONING_VEHICLE=1 MC02_PROFILE_COMMISSIONING_GIMBAL=1 MC02_PROFILE_COMMISSIONING_CHASSIS=1)
target_compile_options(commissioning_integrated_cmd_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(commissioning_integrated_cmd_test PRIVATE m)
add_test(NAME production_integrated_vehicle_command COMMAND commissioning_integrated_cmd_test)
add_executable(commissioning_integrated_vision_cmd_test application/commissioning/commissioning_integrated_cmd_test.c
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
add_executable(commissioning_vision_gimbal_cmd_test application/commissioning/commissioning_vision_gimbal_cmd_test.c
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
target_include_directories(integrated_gimbal_test BEFORE PRIVATE fakes/gimbal_mode)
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
add_executable(vision_protocol_observer_test framework/communication/vision_protocol_observer_test.c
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

# 轮腿截图参数只读表；没有链接任何电机驱动或总线实现。
add_executable(wheel_leg_motor_readback_test vehicle/wheel_leg/wheel_leg_motor_readback_test.c)
target_include_directories(wheel_leg_motor_readback_test PRIVATE . ../../vehicle/wheel_leg_robot)
target_compile_options(wheel_leg_motor_readback_test PRIVATE -Wall -Wextra -Werror)
mc02_apply_format_diagnostics(wheel_leg_motor_readback_test)
add_test(NAME wheel_leg_motor_readback_units_and_disabled_output COMMAND wheel_leg_motor_readback_test)

# MC02-0178：C 手算测试和 Python 对照加载同一份实现。这里只建主机库，不把它接入车型。
add_library(wheel_leg_kinematics_host SHARED
  ../../application/chassis/wheel_leg/wheel_leg_kinematics.c
  ../../application/chassis/wheel_leg/wheel_leg_state.c)
target_include_directories(wheel_leg_kinematics_host PUBLIC ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES})
target_compile_features(wheel_leg_kinematics_host PUBLIC c_std_11)
target_compile_options(wheel_leg_kinematics_host PRIVATE -Wall -Wextra -Werror -fno-fast-math)
set_target_properties(wheel_leg_kinematics_host PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)
if(UNIX)
  target_link_libraries(wheel_leg_kinematics_host PUBLIC m)
endif()
mc02_apply_format_diagnostics(wheel_leg_kinematics_host)
add_executable(wheel_leg_kinematics_test vehicle/wheel_leg/wheel_leg_kinematics_test.c ../../framework/modules/kinematics/unsupported/wheel_leg.c)
target_link_libraries(wheel_leg_kinematics_test PRIVATE wheel_leg_kinematics_host)
target_compile_options(wheel_leg_kinematics_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
mc02_apply_format_diagnostics(wheel_leg_kinematics_test)
add_test(NAME wheel_leg_kinematics_boundaries COMMAND wheel_leg_kinematics_test)
add_test(NAME wheel_leg_kinematics_python_comparison
  COMMAND ${Python3_EXECUTABLE} -B -X utf8 ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/wheel_leg/compare_kinematics.py
          $<TARGET_FILE:wheel_leg_kinematics_host>)

# MC02-0178：同一状态解算库分别跑 C 手算和 Python 独立公式、轨迹差分对照。
add_executable(wheel_leg_state_test vehicle/wheel_leg/wheel_leg_state_test.c)
target_link_libraries(wheel_leg_state_test PRIVATE wheel_leg_kinematics_host)
target_compile_options(wheel_leg_state_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
mc02_apply_format_diagnostics(wheel_leg_state_test)
add_test(NAME wheel_leg_state_boundaries COMMAND wheel_leg_state_test)
add_test(NAME wheel_leg_state_python_comparison
  COMMAND ${Python3_EXECUTABLE} -B -X utf8 ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/wheel_leg/compare_leg_state.py
          $<TARGET_FILE:wheel_leg_kinematics_host>)

# 纯协议换算不依赖芯片或调度器，用固定报文字节检查各台量程。
add_executable(dm_protocol_test framework/motor/dm_protocol_test.c ../../framework/modules/motor/dm/dm_protocol.c)
target_include_directories(dm_protocol_test PRIVATE . ../../framework/modules/motor/dm)
target_compile_options(dm_protocol_test PRIVATE -Wall -Wextra -Werror)
mc02_apply_format_diagnostics(dm_protocol_test)
add_test(NAME production_dm_protocol_per_motor_ranges COMMAND dm_protocol_test)

# 同名配置能通过编译，不代表实际读入了本分支的参数。Ninja 保留逐对象头依赖。
if(CMAKE_GENERATOR STREQUAL "Ninja")
  add_test(NAME production_vehicle_config_origin COMMAND ${Python3_EXECUTABLE}
    "${MC02_REPO_ROOT}/tools/workflow/check_config_inputs.py" --host --build-dir "${CMAKE_BINARY_DIR}")
endif()
