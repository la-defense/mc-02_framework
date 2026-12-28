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
# 用与综合固件相同的记录器跑 120 秒模拟时钟，不建立硬件连接。
add_executable(sentry_pitch_record_test application/vision/sentry_pitch_record_test.c ../../application/diagnostics/sentry_pitch_record.c)
target_include_directories(sentry_pitch_record_test PRIVATE ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES})
target_compile_options(sentry_pitch_record_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
mc02_apply_format_diagnostics(sentry_pitch_record_test)
target_link_libraries(sentry_pitch_record_test PRIVATE m)
add_test(NAME production_sentry_pitch_record COMMAND sentry_pitch_record_test)
# 不让 C 和 Python 各自的假样本在字段错位时同时通过。
add_test(NAME production_sentry_pitch_record_decode
    COMMAND ${Python3_EXECUTABLE} -B ${CMAKE_CURRENT_SOURCE_DIR}/application/vision/check_sentry_pitch_record.py
            $<TARGET_FILE:sentry_pitch_record_test>)
set_tests_properties(production_sentry_pitch_record_decode PROPERTIES TIMEOUT 20)

# 只通过原有整车记录入口驱动，不接探针。
add_executable(sentry_motion_record_test application/vision/sentry_motion_record_test.c ../../application/diagnostics/sentry_pitch_record.c)
target_include_directories(sentry_motion_record_test PRIVATE ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES})
target_compile_options(sentry_motion_record_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
mc02_apply_format_diagnostics(sentry_motion_record_test)
target_link_libraries(sentry_motion_record_test PRIVATE m)
add_test(NAME production_sentry_motion_record COMMAND sentry_motion_record_test)
add_test(NAME production_sentry_motion_record_decode
    COMMAND ${Python3_EXECUTABLE} -B ${CMAKE_CURRENT_SOURCE_DIR}/application/vision/check_sentry_motion_record.py
            $<TARGET_FILE:sentry_motion_record_test>)
set_tests_properties(production_sentry_motion_record_decode PROPERTIES TIMEOUT 25)
add_executable(commissioning_integrated_vision_cmd_test application/commissioning/commissioning_integrated_cmd_test.c
    ../../application/diagnostics/sentry_pitch_record.c
    ../../application/cmd/vehicle/commissioning_integrated_cmd.c ../../application/cmd/vehicle/integrated_rc_mode.c
    ../../application/cmd/vehicle/commissioning_vehicle_plan.c ../../application/gimbal/gimbal_input_validation.c
    ${MC02_HOST_SENTINEL_CONFIG_DIR}/gimbal_input.c
    ../../application/gimbal/gimbal_follow.c ../../framework/modules/input/std_cmd.c
    ../../framework/modules/input/std_cmd_remote.c ../../application/vision/vision_control.c)
target_include_directories(commissioning_integrated_vision_cmd_test PRIVATE ${vehicle_command_includes} ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES})
target_compile_definitions(commissioning_integrated_vision_cmd_test PRIVATE ONE_BOARD=1 MC02_CONFIG_GENERATED=1 MC02_PROFILE_COMMISSIONING_INTEGRATED=1 MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION=1 MC02_PROFILE_COMMISSIONING_VEHICLE=1 MC02_PROFILE_COMMISSIONING_GIMBAL=1 MC02_PROFILE_COMMISSIONING_CHASSIS=1)
target_compile_options(commissioning_integrated_vision_cmd_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(commissioning_integrated_vision_cmd_test PRIVATE m)
add_test(NAME production_integrated_vision_command COMMAND commissioning_integrated_vision_cmd_test)
add_test(NAME production_integrated_trajectory_command COMMAND commissioning_integrated_vision_cmd_test trajectory)
add_test(NAME production_integrated_tracking_two COMMAND commissioning_integrated_vision_cmd_test tracking-two)
add_test(NAME production_integrated_no_fire COMMAND commissioning_integrated_vision_cmd_test no-fire)
add_test(NAME production_integrated_sp_status COMMAND commissioning_integrated_vision_cmd_test uplink)
# 只有活动哨兵配置能验证实车的 pitch 参数，不能用 main 留存的历史样例代替。
if(MC02_PRODUCT_CONFIGURED AND MC02_PRODUCT_NAME STREQUAL "sentinel")
    target_sources(commissioning_integrated_vision_cmd_test PRIVATE
        ${MC02_HOST_SENTINEL_CONFIG_DIR}/sentinel_config.c
        ${MC02_HOST_SENTINEL_CONFIG_DIR}/sentinel_chassis_config.c
        ../../application/gimbal/gimbal_pitch.c ../../framework/modules/control/gimbal_smc.c
        ../../framework/modules/algorithm/controller.c)
    # 车型配置使用完整的角度单位换算，优先于电机替身的简化 general_def.h。
    target_include_directories(commissioning_integrated_vision_cmd_test BEFORE PRIVATE ../../framework/contracts)
    target_compile_definitions(commissioning_integrated_vision_cmd_test PRIVATE MC02_HOST_SENTINEL_PITCH=1)
    add_test(NAME production_sentry_manual_pitch COMMAND commissioning_integrated_vision_cmd_test pitch)
    add_test(NAME production_sentry_sampled_pitch COMMAND commissioning_integrated_vision_cmd_test sampled-pitch)
endif()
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
# 两个版本共用驱动替身。综合视觉版另有目标类型字段，实际订阅者也会写入俯仰记录器。
add_executable(integrated_sampled_gimbal_test ${integrated_gimbal_sources} ../../application/diagnostics/sentry_pitch_record.c)
foreach(target IN ITEMS integrated_gimbal_test integrated_sampled_gimbal_test)
    target_include_directories(${target} BEFORE PRIVATE fakes/gimbal_mode)
    target_include_directories(${target} PRIVATE ${integrated_gimbal_includes} ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES})
    target_compile_definitions(${target} PRIVATE MC02_PROFILE_BENCH_SAFE=1 ONE_BOARD=1 MC02_HOST_TEST=1 MC02_PROFILE_COMMISSIONING_INTEGRATED=1)
    target_compile_options(${target} PRIVATE -Wall -Wextra -Werror -fno-fast-math)
    target_link_libraries(${target} PRIVATE m)
endforeach()
target_compile_definitions(integrated_sampled_gimbal_test PRIVATE MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION=1)
add_test(NAME production_integrated_sampled_gimbal COMMAND integrated_sampled_gimbal_test sampled-pitch)
# 反向转动的编码器只改变相对角；大轴世界角不变时检查额外驱动量。
add_test(NAME production_integrated_inertial_hold COMMAND integrated_sampled_gimbal_test inertial-hold)
add_test(NAME production_integrated_inertial_wheel_slip COMMAND integrated_sampled_gimbal_test wheel-slip)
add_test(NAME production_integrated_inertial_config COMMAND integrated_sampled_gimbal_test inertial-config)
add_test(NAME production_integrated_inertial_reserve COMMAND integrated_sampled_gimbal_test travel-reserve)
add_test(NAME production_integrated_inertial_log COMMAND integrated_sampled_gimbal_test motion-log)
add_test(NAME production_integrated_tracking_restoring COMMAND integrated_sampled_gimbal_test visual-restoring)
add_test(NAME production_integrated_tracking_pitch_weight COMMAND integrated_sampled_gimbal_test visual-pitch-weight)
add_test(NAME production_integrated_tracking_handover COMMAND integrated_sampled_gimbal_test visual-handover)
add_test(NAME production_integrated_tracking_ripple COMMAND integrated_sampled_gimbal_test visual-ripple)
add_test(NAME production_integrated_trajectory_gimbal COMMAND integrated_sampled_gimbal_test trajectory)
add_test(NAME production_integrated_trajectory_ramp COMMAND integrated_sampled_gimbal_test ramp)
add_test(NAME production_integrated_tracking_chain
    COMMAND ${CMAKE_COMMAND}
        -DCOMMAND_TEST=$<TARGET_FILE:commissioning_integrated_vision_cmd_test>
        -DGIMBAL_TEST=$<TARGET_FILE:integrated_sampled_gimbal_test>
        -P ${CMAKE_CURRENT_SOURCE_DIR}/application/vision/check_tracking_chain.cmake)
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
foreach(target IN ITEMS integrated_rc_mode_test integrated_shooter_test commissioning_integrated_cmd_test commissioning_integrated_vision_cmd_test integrated_remote_test integrated_gimbal_test integrated_sampled_gimbal_test integrated_quad_dispatch_test)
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

# 只读滑模试算与 USB 接收一起验证。这个目标不链接任何电机或整车仲裁代码。
add_executable(vision_smc_observer_test application/vision/vision_smc_observer_test.c
  ../../framework/runtime/usb/usb_transport.c ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c
  ../../application/vision/master_process.c ../../framework/modules/communication/vision/vision_protocol.c
  ../../application/diagnostics/vision/vision_protocol_observer.c ../../application/diagnostics/vision/vision_smc_observer.c
  ../../framework/modules/control/gimbal_smc.c)
target_include_directories(vision_smc_observer_test BEFORE PRIVATE fakes/crc_protocol fakes/can_comm)
target_include_directories(vision_smc_observer_test PRIVATE ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES}
  ${MC02_TEST_APPLICATION_GIMBAL_INCLUDES} ${MC02_TEST_MODULES_REFEREE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_BSP_USB_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES})
target_compile_definitions(vision_smc_observer_test PRIVATE MC02_PROFILE_BENCH_SAFE=1
  MC02_BENCH_PROTOCOL_OBSERVER=1 MC02_BENCH_SMC_OBSERVER=1)
target_compile_options(vision_smc_observer_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(vision_smc_observer_test PRIVATE mc02_software_crc m)
mc02_apply_format_diagnostics(vision_smc_observer_test)
add_test(NAME production_vision_smc_observer COMMAND vision_smc_observer_test)
set_tests_properties(production_vision_smc_observer PROPERTIES TIMEOUT 10)

# 非观察器组合的 SP 状态上行：没有收到过任何帧也能先提交。
add_executable(vision_auto_send_test application/vision/vision_auto_send_test.c
  ../../framework/runtime/usb/usb_transport.c
  ../../application/vision/master_process.c ../../framework/modules/communication/vision/vision_protocol.c
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c)
target_include_directories(vision_auto_send_test PRIVATE ${MC02_TEST_BSP_OS_INCLUDES})
target_include_directories(vision_auto_send_test BEFORE PRIVATE fakes/crc_protocol fakes/can_comm)
target_include_directories(vision_auto_send_test PRIVATE ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_REFEREE_INCLUDES}
  ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_BSP_USB_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES})
# 观察综合调试版的请求计数，仍使用主机 USB 替身。
target_compile_definitions(vision_auto_send_test PRIVATE MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION=1)
target_compile_options(vision_auto_send_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_libraries(vision_auto_send_test PRIVATE mc02_software_crc m)
add_test(NAME production_vision_auto_send_before_rx COMMAND vision_auto_send_test)
mc02_apply_format_diagnostics(vision_auto_send_test)

add_test(NAME protocol_observer_readback_decoder COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_protocol_observer_read.py)
set_tests_properties(protocol_observer_readback_decoder PROPERTIES TIMEOUT 10)

mc02_apply_format_diagnostics(vision_protocol_observer_test) # 新目标也执行仓库统一格式检查。

# 同名配置能通过编译，不代表实际读入了本分支的参数。Ninja 保留逐对象头依赖。
if(CMAKE_GENERATOR STREQUAL "Ninja")
  add_test(NAME production_vehicle_config_origin COMMAND ${Python3_EXECUTABLE}
    "${MC02_REPO_ROOT}/tools/workflow/check_config_inputs.py" --host --build-dir "${CMAKE_BINARY_DIR}")
endif()
