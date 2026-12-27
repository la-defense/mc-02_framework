add_library(mc02_kf STATIC ../../framework/modules/algorithm/kalman_filter.c)
target_include_directories(mc02_kf PUBLIC ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_link_libraries(mc02_kf PUBLIC mc02_dsp_host)
if(UNIX)
  target_link_libraries(mc02_kf PUBLIC m)
endif()

# 生产 CRC 仅依赖标准 C；协议与参数测试共同使用同一份实现。
add_library(mc02_software_crc STATIC ../../framework/common/checksum/crc.c)
target_include_directories(mc02_software_crc PUBLIC ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
add_executable(crc_test framework/algorithms/crc_test.c)
target_include_directories(crc_test PRIVATE ${MC02_TEST_BSP_CRASH_INCLUDES})
if(UNIX)
  find_package(Threads REQUIRED)
  target_link_libraries(crc_test PRIVATE Threads::Threads)
  target_compile_definitions(crc_test PRIVATE CRC_TEST_THREADS=1)
endif()


if(UNIX AND NOT APPLE)
  # 查询 H723 固定硬件和当前编译目标能力，避免把未启用的外设当作已使用。
  add_executable(platform_numeric_caps_test platform/platform_numeric_caps_test.c
    ../../framework/platform/mc02/bsp/bindings/board_numeric_caps_mc02.c)
  target_include_directories(platform_numeric_caps_test PRIVATE ${MC02_TEST_BSP_BOARD_INCLUDES} .)
  target_compile_options(platform_numeric_caps_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME production_platform_numeric_caps COMMAND platform_numeric_caps_test)
  set_tests_properties(production_platform_numeric_caps PROPERTIES TIMEOUT 10)
  # 生产车型选择和中断后端共用可控 PRIMASK，覆盖嵌套与核心／辅助故障。
  add_executable(platform_irq_test platform/platform_irq_test.c ../../framework/platform/mc02/bsp/os/platform_irq_stm32.c
    ../../framework/runtime/composition/vehicle_selection.c ../../framework/runtime/composition/module_plan.c)
  target_include_directories(platform_irq_test BEFORE PRIVATE fakes/platform_irq)
  target_include_directories(platform_irq_test PRIVATE ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_APPLICATION_CONFIG_INCLUDES} .)
  target_compile_definitions(platform_irq_test PRIVATE MC02_CONFIG_GENERATED=1) # 使用测试生成的车型选择。
  target_compile_options(platform_irq_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME production_platform_irq_restore_and_vehicle_failure COMMAND platform_irq_test)
  set_tests_properties(production_platform_irq_restore_and_vehicle_failure PROPERTIES TIMEOUT 10)
  # 使用生产同步后端和可嵌套主机锁，验证任务临界区配对及毫秒回绕。
  add_executable(platform_sync_test platform/platform_sync_test.c ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c
    support/host_critical_model.c)
  target_include_directories(platform_sync_test BEFORE PRIVATE fakes/daemon_source)
  target_include_directories(platform_sync_test PRIVATE ${MC02_TEST_BSP_OS_INCLUDES} .)
  target_compile_options(platform_sync_test PRIVATE -Wall -Wextra -Werror)
  target_link_libraries(platform_sync_test PRIVATE Threads::Threads)
  add_test(NAME production_platform_sync_nesting_and_wrap COMMAND platform_sync_test)
  set_tests_properties(production_platform_sync_nesting_and_wrap PROPERTIES TIMEOUT 10)
  # FreeRTOS 统计只在后端转换，测试验证名称边界、数量变化和失败输出不变。
  add_executable(platform_task_stats_test platform/platform_task_stats_test.c
    ../../framework/platform/rtos/freertos/platform_task_stats_freertos.c) # 用生产后端适配器，替身只实现 RTOS 返回数据。
  target_include_directories(platform_task_stats_test BEFORE PRIVATE fakes/platform_task_stats)
  target_include_directories(platform_task_stats_test PRIVATE ${MC02_TEST_BSP_OS_INCLUDES} .)
  target_compile_options(platform_task_stats_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME production_platform_task_stats_snapshot_and_bounds COMMAND platform_task_stats_test)
  set_tests_properties(production_platform_task_stats_snapshot_and_bounds PROPERTIES TIMEOUT 10)
  add_executable(daemon_source_monitor_test framework/runtime/daemon_source_monitor_test.c
    ${MC02_HOST_DAEMON_SOURCES} ../../framework/runtime/monitoring/daemon_event_task.c
    ../../framework/platform/rtos/freertos/platform_os_freertos.c # 用生产适配器调用测试中的 CMSIS 替身。
    support/host_critical_model.c)
  target_include_directories(daemon_source_monitor_test BEFORE PRIVATE fakes/daemon_source)
  target_include_directories(daemon_source_monitor_test PRIVATE ../../framework/runtime/monitoring ../../framework/runtime/monitoring ${MC02_TEST_BSP_OS_INCLUDES} .)
  target_compile_options(daemon_source_monitor_test PRIVATE -Wall -Wextra -Werror)
  target_link_libraries(daemon_source_monitor_test PRIVATE Threads::Threads)
  foreach(scenario IN ITEMS platform-task deadlines wrap fifo-overflow policies expiration consumers-task-retry threads)
    add_test(NAME production_daemon_${scenario} COMMAND daemon_source_monitor_test ${scenario})
    set_tests_properties(production_daemon_${scenario} PROPERTIES TIMEOUT 10)
  endforeach()

  add_executable(usb_diagnostic_test integration/usb/usb_backend_test.c ../../framework/runtime/usb/usb_transport.c
    ../../framework/platform/mc02/bsp/usb/usb_transport_port_stm32.c ../../framework/platform/mc02/bsp/diagnostics/usb_diagnostic.c
    ../../framework/platform/mc02/cubemx/USB_DEVICE/App/usbd_cdc_if.c)
  target_include_directories(usb_diagnostic_test BEFORE PRIVATE fakes/usb_backend)
  target_include_directories(usb_diagnostic_test PRIVATE ${MC02_TEST_BSP_USB_INCLUDES} ../../framework/platform/mc02/cubemx/USB_DEVICE/App)
  target_compile_definitions(usb_diagnostic_test PRIVATE MC02_BENCH_USB_DIAGNOSTICS=1
    MC02_PROFILE_BENCH_SAFE=1 MC02_HEATER_ENABLED=0)
  target_compile_options(usb_diagnostic_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME production_usb_diagnostic_finite_recovery COMMAND usb_diagnostic_test diagnostic)
  set_tests_properties(production_usb_diagnostic_finite_recovery PROPERTIES TIMEOUT 10)

  add_executable(usb_backend_test integration/usb/usb_backend_test.c ../../framework/runtime/usb/usb_transport.c
    ../../framework/platform/mc02/bsp/usb/usb_transport_port_stm32.c ../../framework/platform/mc02/cubemx/USB_DEVICE/App/usbd_cdc_if.c)
  target_include_directories(usb_backend_test BEFORE PRIVATE fakes/usb_backend)
  target_include_directories(usb_backend_test PRIVATE ${MC02_TEST_BSP_USB_INCLUDES} ../../framework/platform/mc02/cubemx/USB_DEVICE/App)
  target_compile_options(usb_backend_test PRIVATE -Wall -Wextra -Werror)
  foreach(scenario completion fifo-failure stop rearm-error)
    add_test(NAME production_usb_backend_${scenario} COMMAND usb_backend_test ${scenario})
    set_tests_properties(production_usb_backend_${scenario} PROPERTIES TIMEOUT 10)
  endforeach()

  add_executable(vision_sp_stream_test framework/communication/vision_sp_stream_test.c
    ../../framework/modules/communication/vision/vision_protocol.c)
  target_include_directories(vision_sp_stream_test PRIVATE ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES})
  target_link_libraries(vision_sp_stream_test PRIVATE mc02_software_crc)
  add_test(NAME production_vision_sp_stream_blocks COMMAND vision_sp_stream_test)
  set_tests_properties(production_vision_sp_stream_blocks PROPERTIES TIMEOUT 10)

  add_executable(vision_protocol_v2_test framework/communication/vision_protocol_v2_test.c
    ../../framework/modules/communication/vision/vision_protocol_v2.c)
  target_include_directories(vision_protocol_v2_test PRIVATE
    ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
  target_link_libraries(vision_protocol_v2_test PRIVATE mc02_software_crc m)
  target_compile_options(vision_protocol_v2_test PRIVATE -Wall -Wextra -Werror -fno-fast-math)
  add_test(NAME production_vision_v2_vectors_and_streaming COMMAND vision_protocol_v2_test)
  set_tests_properties(production_vision_v2_vectors_and_streaming PROPERTIES TIMEOUT 10)

  # MasterProcess、消息中心和V2编解码共同运行；仅替换USB、Daemon与毫秒时钟。
  add_executable(vision_v2_link_test integration/usb/vision_v2_link_test.c
    ../../application/vision/master_process.c
    ../../framework/modules/communication/vision/vision_protocol.c
    ../../framework/modules/communication/vision/vision_protocol_v2.c
    ../../framework/modules/communication/time_sync/time_mapping.c
    ../../application/topics/robot_topics.c
    ${MC02_HOST_MESSAGE_CENTER_SOURCES})
  target_include_directories(vision_v2_link_test BEFORE PRIVATE
    fakes/vision_v2_link fakes/crc_protocol)
  target_include_directories(vision_v2_link_test PRIVATE
    ${MC02_TEST_BSP_USB_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_APPLICATION_INCLUDES} ${MC02_TEST_APPLICATION_TOPICS_INCLUDES} ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES}
    ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_MODULES_REFEREE_INCLUDES} ../../framework/runtime/monitoring ${MC02_TEST_MODULES_ALGORITHM_INCLUDES}
    ../../framework/modules/communication/time_sync)
  target_compile_definitions(vision_v2_link_test PRIVATE VISION_USE_VCP=1
    MC02_VISION_PROTOCOL_V2=1)
  target_compile_options(vision_v2_link_test PRIVATE -Wall -Wextra -Werror
    -fno-fast-math -ffunction-sections -fdata-sections)
  target_link_options(vision_v2_link_test PRIVATE -Wl,--gc-sections)
  target_link_libraries(vision_v2_link_test PRIVATE mc02_software_crc m)
  add_test(NAME production_v2_master_receive_topics_and_reports COMMAND vision_v2_link_test)
  set_tests_properties(production_v2_master_receive_topics_and_reports PROPERTIES TIMEOUT 10)

  # USB核心直接使用生产实现；端点模型与线程只在独立测试进程中存在。
  add_executable(usb_transport_test integration/usb/usb_transport_test.c ../../framework/runtime/usb/usb_transport.c)
  target_include_directories(usb_transport_test PRIVATE ${MC02_TEST_BSP_USB_INCLUDES})
  target_link_libraries(usb_transport_test PRIVATE Threads::Threads)
  target_compile_options(usb_transport_test PRIVATE -Wall -Wextra -Werror)
  target_link_options(usb_transport_test PRIVATE -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=free)
  foreach(scenario arguments queue time-generation sending timeout stop-failure start-error exhaustion retry
      late-completion cancel-resume transfer-error init-failure enumeration wrap transmit-only receive-only stable-gap threads)
    add_test(NAME production_usb_transport_${scenario} COMMAND usb_transport_test ${scenario})
    set_tests_properties(production_usb_transport_${scenario} PROPERTIES TIMEOUT 10)
  endforeach()

  # 继续注入 SPI 失败，确认共享外设相互隔离，不再模拟屏幕像素。
  add_executable(spi_init_isolation_test platform/spi/spi_init_isolation_test.c ../../framework/platform/mc02/cubemx/Core/Src/spi.c)
  target_include_directories(spi_init_isolation_test BEFORE PRIVATE fakes/spi_init)
  target_compile_options(spi_init_isolation_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME production_spi_init_failure_isolation COMMAND spi_init_isolation_test)
  set_tests_properties(production_spi_init_failure_isolation PROPERTIES TIMEOUT 10)
  foreach(profile IN ITEMS bench_safe robot_disabled robot_enabled)
    set(target tim_profile_${profile})
    add_executable(${target} platform/tim_profile_test.c ../../framework/platform/mc02/cubemx/Core/Src/tim.c)
    target_include_directories(${target} BEFORE PRIVATE fakes/tim_profile)
    target_compile_options(${target} PRIVATE -ffunction-sections -fdata-sections)
    target_link_options(${target} PRIVATE -Wl,--gc-sections)
    if(profile STREQUAL "robot_enabled")
      target_compile_definitions(${target} PRIVATE MC02_PROFILE_ROBOT=1 MC02_HEATER_ENABLED=1)
    elseif(profile STREQUAL "bench_safe")
      target_compile_definitions(${target} PRIVATE MC02_PROFILE_BENCH_SAFE=1 MC02_HEATER_ENABLED=0)
    else()
      target_compile_definitions(${target} PRIVATE MC02_PROFILE_ROBOT=1 MC02_HEATER_ENABLED=0)
    endif()
  endforeach()
  # 直接运行生产 TIM 初始化，在三个 HAL 步骤注入失败并检查输出引脚。
  add_executable(tim_checked_test platform/tim_checked_test.c ../../framework/platform/mc02/cubemx/Core/Src/tim.c)
  target_include_directories(tim_checked_test BEFORE PRIVATE fakes/tim_profile .)
  target_compile_options(tim_checked_test PRIVATE -ffunction-sections -fdata-sections -Wall -Wextra -Werror)
  target_link_options(tim_checked_test PRIVATE -Wl,--gc-sections)
  add_test(NAME production_tim_checked_failures COMMAND tim_checked_test)
endif()
