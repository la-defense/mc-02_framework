# 主机行为回归入口：CMake 配置后构建，再用 CTest 执行；硬件操作不在此处运行。
cmake_minimum_required(VERSION 3.21)
project(mc02_host_tests C)

include(cmake/include_groups.cmake)

# 已配置分支必须使用活动源码，不能因移动目录丢失数据而误用旧夹具。
include(../../framework/build/mc02_product.cmake)
if(MC02_PRODUCT_CONFIGURED AND MC02_PRODUCT_NAME STREQUAL "sentinel")
    set(MC02_HOST_SENTINEL_CONFIG_DIR "${MC02_REPO_ROOT}/${MC02_VEHICLE_CONFIG_SOURCE_DIR}")
else()
    set(MC02_HOST_SENTINEL_CONFIG_DIR "${CMAKE_CURRENT_LIST_DIR}/../fixtures/sentinel_robot")
endif()
if(NOT EXISTS "${MC02_HOST_SENTINEL_CONFIG_DIR}/sentinel_chassis_config.c")
    message(FATAL_ERROR "Missing expected host configuration: ${MC02_HOST_SENTINEL_CONFIG_DIR}")
endif()
message(STATUS "Host configuration: ${MC02_HOST_SENTINEL_CONFIG_DIR}")
# 只有通用遥控输入模块读取这些标定量，不把车型目录撒到所有测试的搜索路径中。
set_source_files_properties(../../application/cmd/robot_cmd.c PROPERTIES
    INCLUDE_DIRECTORIES "${MC02_HOST_SENTINEL_CONFIG_DIR}")
include(../../framework/build/mc02_ccache.cmake)
mc02_enable_ccache()
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
include(../../framework/build/mc02_format_diagnostics.cmake)
mc02_check_format_diagnostics()
# 生产纯数值模块供独立测试和INS／BMI088／HT04调用方共同链接。
add_library(mc02_numeric STATIC ../../framework/modules/algorithm/math_utils.c
  ../../framework/modules/algorithm/vector3.c ../../framework/modules/algorithm/sample_filter.c)
target_include_directories(mc02_numeric PUBLIC ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_features(mc02_numeric PUBLIC c_std_11)
target_compile_options(mc02_numeric PRIVATE -fno-fast-math)
if(UNIX)
  target_link_libraries(mc02_numeric PUBLIC m)
endif()
include(../../framework/build/mc02_dsp.cmake)
mc02_add_dsp(mc02_dsp_host TRUE)

# 按依赖顺序登记测试。各清单都从 tests/host 解析相对路径，保持原来的目标与执行顺序。
include(cmake/inputs_startup.cmake)
include(cmake/shared_sources_and_headers.cmake)
include(cmake/algorithms_peripherals.cmake)
include(cmake/platform_and_health.cmake)
include(cmake/drivers_and_motors.cmake)
include(cmake/attitude_and_communication.cmake)
include(cmake/safety_and_remote.cmake)
include(cmake/chassis_and_commands.cmake)
include(cmake/gimbal_and_shoot.cmake)
include(cmake/profiles_recovery_imu.cmake)
include(cmake/protocol_and_actuators.cmake)
include(cmake/log_and_uart.cmake)
include(cmake/tools_and_vehicle.cmake)
include(cmake/referee_and_integration.cmake)

# 哨兵历史用例仍用主线夹具；麦轮车用自己的量产源和实际接线表。
if(MC02_PRODUCT_CONFIGURED AND MC02_PRODUCT_NAME STREQUAL "mecanum")
    add_subdirectory(../../vehicle/mecanum_robot/tests mecanum)
endif()

# 目录拆分后，清单里的相对路径可能失效。按产品声明核对关键用例，不能只看 CTest 是否全绿。
if(MC02_PRODUCT_CONFIGURED AND MC02_PRODUCT_NAME STREQUAL "sentinel")
    string(JSON mc02_host_profile GET "${MC02_PRODUCT_JSON}" firmware_preset)
    if(NOT TEST production_sentry_manual_pitch)
        message(FATAL_ERROR "Active sentinel product requires production_sentry_manual_pitch")
    endif()
    if(mc02_host_profile STREQUAL "commission-integrated-vision-rel" AND NOT TEST production_sentry_sampled_pitch)
        message(FATAL_ERROR "Vision product requires production_sentry_sampled_pitch")
    endif()
endif()
