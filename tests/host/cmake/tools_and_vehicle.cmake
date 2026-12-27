# 专用采集工具离线核对CRC、半帧、MCU记录、身份和只读命令范围。
add_test(NAME referee_budget_capture_tools COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_referee_budget_capture.py)
set_tests_properties(referee_budget_capture_tools PROPERTIES TIMEOUT 10)
add_test(NAME usb_lifecycle_capture_tools COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_usb_lifecycle_capture.py)
# 检查框架目标的头路径允许列表，同时验证厂商路径和强制包含不能绕过。
add_test(NAME production_portable_include_contract COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/../contracts/test_portable_include_contract.py)
set_tests_properties(usb_lifecycle_capture_tools PROPERTIES TIMEOUT 10)
add_test(NAME read_only_live_observation_tool COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_probe_snapshot_live.py)
add_test(NAME crash_record_offline_decoder COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_crash_log.py)
set_tests_properties(crash_record_offline_decoder PROPERTIES TIMEOUT 10)
add_test(NAME crash_test_permit_fixed_elf_and_one_shot_write COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_crash_test_permit.py)
set_tests_properties(crash_test_permit_fixed_elf_and_one_shot_write PROPERTIES TIMEOUT 10)
set_tests_properties(read_only_live_observation_tool PROPERTIES TIMEOUT 10)
add_test(NAME native_rtt_receive_only_tool COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_rtt_monitor.py)
set_tests_properties(native_rtt_receive_only_tool PROPERTIES TIMEOUT 10)
add_test(NAME vision_dual_protocol_fire_disabled_tool COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_vision_sim.py)
set_tests_properties(vision_dual_protocol_fire_disabled_tool PROPERTIES TIMEOUT 10)
add_test(NAME dt7_input_tool COMMAND ${Python3_EXECUTABLE}
  ${CMAKE_CURRENT_SOURCE_DIR}/../tools/test_dt7_input.py)
set_tests_properties(dt7_input_tool PROPERTIES TIMEOUT 10)
# 使用真实裁判和UART后端，验证两种业务竞争同一份发送额度。
add_executable(referee_budget_test framework/communication/referee_budget_test.c support/uart_tx_hal_model.c
  ../../framework/platform/mc02/bsp/usart/bsp_usart.c ../../framework/platform/mc02/bsp/usart/bsp_usart_tx.c ../../framework/platform/mc02/bsp/usart/usart_tx_port.c
  ../../framework/modules/communication/referee/rm_referee.c ../../framework/modules/communication/referee/referee_UI.c ../../framework/modules/communication/referee/referee_task.c support/referee_ui_platform_port.c)
target_include_directories(referee_budget_test BEFORE PRIVATE fakes/usart_tx ${MC02_TEST_BSP_USART_INCLUDES} fakes/remote fakes/crc_protocol fakes/can_comm)
target_include_directories(referee_budget_test PRIVATE . ${MC02_TEST_MODULES_REFEREE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ../../framework/platform/mc02/cubemx/Core/Inc ../../framework/platform/mc02/startup/include ../../framework/platform/mc02/bsp/i2c/include)
target_link_libraries(referee_budget_test PRIVATE mc02_software_crc Threads::Threads m)
target_compile_options(referee_budget_test PRIVATE -Wall -Wextra -Werror)
target_link_options(referee_budget_test PRIVATE -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=free)
foreach(scenario no-policy policy fixed-interaction arguments fifo threads ui-expire window radar receiver sequence errors wrap-identity cancel-expire busy-isolate)
  add_test(NAME production_referee_budget_${scenario} COMMAND referee_budget_test ${scenario})
  set_tests_properties(production_referee_budget_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
# 裁判接收目标也提供共享发送预算，正常路径始终链接生产计算。
get_property(referee_targets DIRECTORY PROPERTY BUILDSYSTEM_TARGETS)
foreach(target IN LISTS referee_targets)
  get_target_property(target_sources ${target} SOURCES)
  if("${target_sources}" MATCHES "rm_referee[.]c")
    target_sources(${target} PRIVATE ../../framework/modules/communication/referee/referee_tx_budget.c)
  endif()
endforeach()
# OLED使用生产显存及刷新，仅替换I2C并注入格式化失败；不增加生产显存读取入口。
add_executable(oled_bounds_test framework/devices/oled_bounds_test.c ../../framework/modules/display/oled/oled.c)
target_include_directories(oled_bounds_test BEFORE PRIVATE fakes/oled)
target_include_directories(oled_bounds_test PRIVATE . ../../framework/modules/display/oled)
target_compile_options(oled_bounds_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_link_options(oled_bounds_test PRIVATE -Wl,--wrap=vsnprintf -Wl,--wrap=__vsnprintf_chk)
foreach(scenario lines invalid characters strings formatting)
  add_test(NAME production_oled_${scenario} COMMAND oled_bounds_test ${scenario})
  set_tests_properties(production_oled_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
# 目标定义完成后统一施加；DSP厂商源码不在自有目录范围内。
get_property(host_targets DIRECTORY PROPERTY BUILDSYSTEM_TARGETS)
foreach(target IN LISTS host_targets)
  get_target_property(type ${target} TYPE)
  get_target_property(target_sources ${target} SOURCES)
  if(type STREQUAL "EXECUTABLE" AND "${target_sources}" MATCHES "robot_safety[.]c")
    target_sources(${target} PRIVATE ../../framework/runtime/safety/robot_control_policy.c) # 安全管理在任务和查询中复用同一纯C策略。
    # 编译生产平台适配器，继续使用每个目标自己的中断和时钟替身。
    if(NOT "${target_sources}" MATCHES "platform_irq_stm32[.]c")
      target_sources(${target} PRIVATE ../../framework/platform/mc02/bsp/os/platform_irq_stm32.c)
    endif()
    if(NOT "${target_sources}" MATCHES "platform_sync_freertos[.]c")
      target_sources(${target} PRIVATE ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c)
    endif()
  endif()
  # 独立头文件和可移植性编译目标同样需要仓库的格式诊断。
  if(type STREQUAL "EXECUTABLE" OR type STREQUAL "STATIC_LIBRARY" OR type STREQUAL "OBJECT_LIBRARY")
    mc02_apply_format_diagnostics(${target})
  endif()
endforeach()

# MC02-0054：手算轮速、生产依赖启动及实际CMake选择入口。
add_test(NAME production_init_auxiliary_failure_not_fatal COMMAND init_diagnostic_test degraded)
add_executable(chassis_kinematics_test application/chassis/chassis_kinematics_test.c
  ../../framework/modules/kinematics/chassis_kinematics.c ../../framework/modules/kinematics/mecanum.c
  ../../framework/modules/kinematics/omni.c ../../framework/modules/kinematics/unsupported/steering.c
  ../../framework/modules/kinematics/unsupported/wheel_leg.c ../../framework/modules/kinematics/unsupported/half_steering.c)
target_include_directories(chassis_kinematics_test PRIVATE . ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES})
target_link_libraries(chassis_kinematics_test PRIVATE m)
mc02_apply_format_diagnostics(chassis_kinematics_test)
add_test(NAME production_chassis_kinematics COMMAND chassis_kinematics_test)
add_executable(module_plan_test framework/runtime/module_plan_test.c ../../framework/runtime/composition/module_plan.c)
target_include_directories(module_plan_test PRIVATE . ${MC02_TEST_APPLICATION_CONFIG_INCLUDES})
mc02_apply_format_diagnostics(module_plan_test)
add_test(NAME production_vehicle_module_plan COMMAND module_plan_test)
# 编译生产车型配置校验 的底盘／云台角色和两种底盘几何选择，检查功能隔离。
add_library(robot_def_chassis_role_compile OBJECT ../../framework/runtime/config/vehicle_validation.c)
target_include_directories(robot_def_chassis_role_compile BEFORE PRIVATE fakes/robot_def_role)
target_include_directories(robot_def_chassis_role_compile PRIVATE ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES})
target_compile_definitions(robot_def_chassis_role_compile PRIVATE MC02_PROFILE_ROBOT=1
  MC02_FEATURE_CHASSIS=1 MC02_FEATURE_GIMBAL=0 MC02_FEATURE_SHOOTER=0
  MC02_FEATURE_ALARM=0 MC02_FEATURE_UI=0 MC02_CHASSIS_IS_OMNI=1)
target_compile_options(robot_def_chassis_role_compile PRIVATE -Wall -Wextra -Werror)
mc02_apply_format_diagnostics(robot_def_chassis_role_compile)
add_library(robot_def_gimbal_role_compile OBJECT ../../framework/runtime/config/vehicle_validation.c)
target_include_directories(robot_def_gimbal_role_compile BEFORE PRIVATE fakes/robot_def_role)
target_include_directories(robot_def_gimbal_role_compile PRIVATE ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES})
target_compile_definitions(robot_def_gimbal_role_compile PRIVATE MC02_PROFILE_ROBOT=1
  MC02_FEATURE_CHASSIS=0 MC02_FEATURE_GIMBAL=1 MC02_FEATURE_SHOOTER=1
  MC02_FEATURE_ALARM=0 MC02_FEATURE_UI=0)
target_compile_options(robot_def_gimbal_role_compile PRIVATE -Wall -Wextra -Werror)
mc02_apply_format_diagnostics(robot_def_gimbal_role_compile)
add_library(robot_def_mecanum_role_compile OBJECT ../../framework/runtime/config/vehicle_validation.c)
target_include_directories(robot_def_mecanum_role_compile BEFORE PRIVATE fakes/robot_def_role)
target_include_directories(robot_def_mecanum_role_compile PRIVATE ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES})
target_compile_definitions(robot_def_mecanum_role_compile PRIVATE MC02_PROFILE_ROBOT=1
  MC02_FEATURE_CHASSIS=1 MC02_FEATURE_GIMBAL=0 MC02_FEATURE_SHOOTER=0
  MC02_FEATURE_ALARM=0 MC02_FEATURE_UI=0 MC02_CHASSIS_IS_OMNI=0)
target_compile_options(robot_def_mecanum_role_compile PRIVATE -Wall -Wextra -Werror)
mc02_apply_format_diagnostics(robot_def_mecanum_role_compile)
add_executable(robot_def_chassis_config_test vehicle/robot_def_chassis_config_test.c
  ${MC02_HOST_DJI_CONTROL_CONFIG} ../../framework/modules/motor/motor_feedback.c # 用真实 DJI 和公共来源检查核对车型配置。
  ../../framework/runtime/config/vehicle_validation.c ../../framework/modules/kinematics/chassis_kinematics.c
  ../../framework/modules/kinematics/omni.c ../../framework/modules/algorithm/controller.c)
target_include_directories(robot_def_chassis_config_test BEFORE PRIVATE fakes/robot_def_role)
target_include_directories(robot_def_chassis_config_test PRIVATE . ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES})
target_compile_definitions(robot_def_chassis_config_test PRIVATE MC02_PROFILE_ROBOT=1
  MC02_FEATURE_CHASSIS=1 MC02_FEATURE_GIMBAL=0 MC02_FEATURE_SHOOTER=0
  MC02_FEATURE_ALARM=0 MC02_FEATURE_UI=0 MC02_CHASSIS_IS_OMNI=1)
target_compile_definitions(robot_def_chassis_config_test PRIVATE MC02_TASK_MOTOR_SPLIT=1) # 启用正式 DJI 轮组的独立计算拍点校验。
target_link_libraries(robot_def_chassis_config_test PRIVATE m)
mc02_apply_format_diagnostics(robot_def_chassis_config_test)
add_test(NAME production_chassis_config_rejects_invalid_geometry COMMAND robot_def_chassis_config_test)
# 同一车型校验入口也执行麦轮组合，几何只检查编入的麦轮模型。
add_executable(robot_def_mecanum_config_test vehicle/robot_def_chassis_config_test.c
  ${MC02_HOST_DJI_CONTROL_CONFIG} ../../framework/modules/motor/motor_feedback.c # 麦轮复用同一电机和来源检查。
  ../../framework/runtime/config/vehicle_validation.c ../../framework/modules/kinematics/chassis_kinematics.c
  ../../framework/modules/kinematics/mecanum.c ../../framework/modules/algorithm/controller.c)
target_include_directories(robot_def_mecanum_config_test BEFORE PRIVATE fakes/robot_def_role)
target_include_directories(robot_def_mecanum_config_test PRIVATE . ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES})
target_compile_definitions(robot_def_mecanum_config_test PRIVATE MC02_PROFILE_ROBOT=1
  MC02_FEATURE_CHASSIS=1 MC02_FEATURE_GIMBAL=0 MC02_FEATURE_SHOOTER=0
  MC02_FEATURE_ALARM=0 MC02_FEATURE_UI=0 MC02_CHASSIS_IS_OMNI=0)
target_compile_definitions(robot_def_mecanum_config_test PRIVATE MC02_TASK_MOTOR_SPLIT=1) # 麦轮执行同一周期校验。
target_link_libraries(robot_def_mecanum_config_test PRIVATE m)
mc02_apply_format_diagnostics(robot_def_mecanum_config_test)
add_test(NAME production_mecanum_config_rejects_invalid_geometry COMMAND robot_def_mecanum_config_test)
add_test(NAME production_chassis_config_provider COMMAND robot_def_chassis_config_test provider)
add_test(NAME production_mecanum_config_provider COMMAND robot_def_mecanum_config_test provider)
foreach(stage IN ITEMS startup runtime)
  add_test(NAME production_chassis_feedback_range_${stage} COMMAND robot_def_chassis_config_test feedback-range-${stage})
  add_test(NAME production_mecanum_feedback_range_${stage} COMMAND robot_def_mecanum_config_test feedback-range-${stage})
  set_tests_properties(production_chassis_feedback_range_${stage} production_mecanum_feedback_range_${stage}
    PROPERTIES TIMEOUT 10) # 两种轮组都核对启动拒绝和运行时失效结果。
endforeach()
# 车型替身沿用实际电机配置，控制环和值域不再由主机另写一份。
foreach(target IN ITEMS robot_can_requirements_test robot_can_requirements_disabled_test
    robot_def_chassis_role_compile robot_def_gimbal_role_compile robot_def_mecanum_role_compile
    robot_def_chassis_config_test robot_def_mecanum_config_test)
  target_include_directories(${target} PRIVATE ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
endforeach()
foreach(check IN ITEMS mode pid period sources)
  add_test(NAME production_chassis_config_motor_${check} COMMAND robot_def_chassis_config_test motor-${check})
  add_test(NAME production_mecanum_config_motor_${check} COMMAND robot_def_mecanum_config_test motor-${check})
  set_tests_properties(production_chassis_config_motor_${check} production_mecanum_config_motor_${check}
    PROPERTIES TIMEOUT 10)
endforeach()
if(Python3_EXECUTABLE)
  add_test(NAME production_vehicle_build_selection
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../contracts/test_vehicle_selection.py)
endif()
