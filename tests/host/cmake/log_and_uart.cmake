# 生产日志核心只替代平台时钟、临界区、任务创建和整条RTT写入。
add_executable(log_test framework/runtime/log_test.c ../../framework/runtime/log/bsp_log.c
  ${MC02_HOST_MESSAGE_CENTER_SOURCES} ../../application/diagnostics/robot_topics_diag.c
  ../../application/diagnostics/chassis_motion_diag.c) # 通过真实串口解析器检查底盘只读应答。
target_include_directories(log_test BEFORE PRIVATE fakes/init_resource)
target_include_directories(log_test PRIVATE . ${MC02_TEST_BSP_LOG_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES}
  ${MC02_TEST_APPLICATION_TOPICS_INCLUDES}
  ${MC02_TEST_APPLICATION_CHASSIS_INCLUDES}) # 使用不依赖电机驱动的底盘反馈声明。
target_include_directories(log_test PRIVATE ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_definitions(log_test PRIVATE LOG_TEST=1 LOG_TEST_WRAP_FORMAT=1 BSP_LOG_TESTING=1
  MC02_LOG_COMPILED_MAX_LEVEL=3 LOG_TOPIC_DIAGNOSTIC_TEST=1)
target_compile_options(log_test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(log_test PRIVATE mc02_software_crc)
if(UNIX)
  target_link_libraries(log_test PRIVATE m)
  find_package(Threads REQUIRED)
  target_link_libraries(log_test PRIVATE Threads::Threads)
  target_compile_definitions(log_test PRIVATE LOG_TEST_THREADS=1)
endif()
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_link_options(log_test PRIVATE -Wl,--wrap=vsnprintf -Wl,--wrap=snprintf
    -Wl,--wrap=__vsnprintf_chk -Wl,--wrap=__snprintf_chk)
endif()
foreach(case IN ITEMS values history sequence queue catalog task levels diagnostic diagnostic-unavailable
    topic-diagnostics chassis-motion ordinary fairness format-overflow threads)
  if(case STREQUAL "threads" AND NOT UNIX)
    continue()
  endif()
  add_test(NAME production_log_${case} COMMAND log_test ${case})
  set_tests_properties(production_log_${case} PROPERTIES TIMEOUT 10)
endforeach()

add_executable(log_cap_test framework/runtime/log_test.c ../../framework/runtime/log/bsp_log.c)
target_include_directories(log_cap_test PRIVATE . ${MC02_TEST_BSP_LOG_INCLUDES} ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_definitions(log_cap_test PRIVATE BSP_LOG_TESTING=1 MC02_LOG_COMPILED_MAX_LEVEL=2)
target_compile_options(log_cap_test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(log_cap_test PRIVATE mc02_software_crc)
if(UNIX)
  target_link_libraries(log_cap_test PRIVATE m)
endif()
add_test(NAME production_log_compile_cap COMMAND log_cap_test levels)
set_tests_properties(production_log_compile_cap PROPERTIES TIMEOUT 10)
add_test(NAME production_log_diagnostic_compile_cap COMMAND log_cap_test diagnostic)
set_tests_properties(production_log_diagnostic_compile_cap PROPERTIES TIMEOUT 10)

add_executable(log_fault_cap_test framework/runtime/log_test.c ../../framework/runtime/log/bsp_log.c)
target_include_directories(log_fault_cap_test PRIVATE . ${MC02_TEST_BSP_LOG_INCLUDES} ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_definitions(log_fault_cap_test PRIVATE BSP_LOG_TESTING=1 MC02_LOG_COMPILED_MAX_LEVEL=1)
target_compile_options(log_fault_cap_test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(log_fault_cap_test PRIVATE mc02_software_crc)
if(UNIX)
  target_link_libraries(log_fault_cap_test PRIVATE m)
endif()
add_test(NAME production_log_fault_cap_levels COMMAND log_fault_cap_test levels)
add_test(NAME production_log_fault_cap_diagnostic COMMAND log_fault_cap_test diagnostic)
set_tests_properties(production_log_fault_cap_levels production_log_fault_cap_diagnostic
  PROPERTIES TIMEOUT 10)

add_executable(log_disabled_test framework/runtime/log_disabled_test.c)
target_include_directories(log_disabled_test PRIVATE ${MC02_TEST_BSP_LOG_INCLUDES} .)
target_compile_definitions(log_disabled_test PRIVATE DISABLE_LOG_SYSTEM=1)
target_compile_options(log_disabled_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_log_disabled COMMAND log_disabled_test)
set_tests_properties(production_log_disabled PROPERTIES TIMEOUT 10)

add_executable(log_stdio_test framework/runtime/log_stdio_test.c ../../framework/runtime/log/bsp_log_stdio.c)
target_compile_options(log_stdio_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_log_stdio COMMAND log_stdio_test)
set_tests_properties(production_log_stdio PROPERTIES TIMEOUT 10)
foreach(optimization IN ITEMS O0 O2)
  foreach(group IN ITEMS legacy ui_oled macros length)
    add_test(NAME production_format_diagnostics_${optimization}_${group}
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/workflow/check_format_diagnostics.py
        --compiler ${CMAKE_C_COMPILER} --optimization=-${optimization} --group ${group}
        --output ${CMAKE_BINARY_DIR}/format-tests-${optimization}-${group})
    set_tests_properties(production_format_diagnostics_${optimization}_${group} PROPERTIES TIMEOUT 10)
  endforeach()
endforeach()
add_test(NAME production_format_compile_commands
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/workflow/check_format_diagnostics.py
    --compile-commands ${CMAKE_BINARY_DIR}/compile_commands.json)
set_tests_properties(production_format_compile_commands PROPERTIES TIMEOUT 10)
# UART队列专项链接生产注册及队列；RX回归只替换硬件接入。
foreach(rx_target remote_control_test remote_control_thread_test usart_snapshot_test remote_bench_test remote_command_integration_test
    pc_vision_integration_test uart_stream_test referee_snapshot_test)
  if(TARGET ${rx_target})
    target_sources(${rx_target} PRIVATE ../../framework/platform/mc02/bsp/usart/bsp_usart_tx.c support/usart_tx_host_port.c)
    target_include_directories(${rx_target} PRIVATE ../../framework/platform/mc02/cubemx/Core/Inc ../../framework/platform/mc02/startup/include ../../framework/platform/mc02/bsp/i2c/include)
  endif()
endforeach()
add_executable(uart_tx_test platform/uart_tx_test.c support/usart_tx_host_port.c
  ../../framework/platform/mc02/bsp/usart/bsp_usart.c ../../framework/platform/mc02/bsp/usart/bsp_usart_tx.c)
target_include_directories(uart_tx_test BEFORE PRIVATE fakes/remote)
target_include_directories(uart_tx_test PRIVATE . ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/platform/mc02/cubemx/Core/Inc ../../framework/platform/mc02/startup/include ../../framework/platform/mc02/bsp/i2c/include)
target_compile_definitions(uart_tx_test PRIVATE USART_TX_THREADS=1 USART_TX_ABORT_MODEL=1 USART_TX_LEASE_MODEL=1)
find_package(Threads REQUIRED)
target_link_libraries(uart_tx_test PRIVATE Threads::Threads)
target_compile_options(uart_tx_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario copy capacity ports busy error timeout isolate wrap cancel rx threads)
  add_test(NAME production_uart_tx_${scenario} COMMAND uart_tx_test ${scenario})
  set_tests_properties(production_uart_tx_${scenario} PROPERTIES TIMEOUT 10)
endforeach()

# UI及协议的纯发送类型已独立，所有相关目标显式获得同一声明。
foreach(protocol_target crc_protocol_test referee_ui_test)
  target_include_directories(${protocol_target} PRIVATE ${MC02_TEST_BSP_USART_INCLUDES})
endforeach()


# 完整H723发送接入：寄存器/IRQ由模型提供，后端条件检查仍运行生产实现。
add_executable(uart_tx_backend_test platform/uart_tx_backend_test.c support/uart_tx_hal_model.c
  ../../framework/platform/mc02/bsp/usart/bsp_usart.c ../../framework/platform/mc02/bsp/usart/bsp_usart_tx.c ../../framework/platform/mc02/bsp/usart/usart_tx_port.c)
target_include_directories(uart_tx_backend_test BEFORE PRIVATE fakes/usart_tx fakes/remote)
target_include_directories(uart_tx_backend_test PRIVATE . ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/platform/mc02/cubemx/Core/Inc ../../framework/platform/mc02/startup/include ../../framework/platform/mc02/bsp/i2c/include)
target_link_libraries(uart_tx_backend_test PRIVATE Threads::Threads)
target_compile_options(uart_tx_backend_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario arguments guard completion race deadline-race error timeout isolate lost-dmat bounded)
  add_test(NAME production_uart_backend_${scenario} COMMAND uart_tx_backend_test ${scenario})
  set_tests_properties(production_uart_backend_${scenario} PROPERTIES TIMEOUT 10)
endforeach()

# UI状态机实际消费真实队列结果，身份从生产接收分帧和CRC发布。
add_executable(uart_ui_integration_test platform/uart_ui_integration_test.c support/uart_tx_hal_model.c
  ../../framework/platform/mc02/bsp/usart/bsp_usart.c ../../framework/platform/mc02/bsp/usart/bsp_usart_tx.c ../../framework/platform/mc02/bsp/usart/usart_tx_port.c
  ../../framework/modules/communication/referee/rm_referee.c ../../framework/modules/communication/referee/referee_UI.c ../../framework/modules/communication/referee/referee_task.c support/referee_ui_platform_port.c)
target_include_directories(uart_ui_integration_test BEFORE PRIVATE fakes/usart_tx ${MC02_TEST_BSP_USART_INCLUDES}
  fakes/remote fakes/crc_protocol fakes/can_comm)
target_include_directories(uart_ui_integration_test PRIVATE . ${MC02_TEST_MODULES_REFEREE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES}
  ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ../../framework/platform/mc02/cubemx/Core/Inc ../../framework/platform/mc02/startup/include ../../framework/platform/mc02/bsp/i2c/include)
target_link_libraries(uart_ui_integration_test PRIVATE mc02_software_crc Threads::Threads m)
target_compile_options(uart_ui_integration_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario identity-before-start old-generation cadence failure latest queue-full partial-init reinit-inflight readonly link-recovery irq-restore)
  add_test(NAME production_uart_ui_${scenario} COMMAND uart_ui_integration_test ${scenario})
  set_tests_properties(production_uart_ui_${scenario} PROPERTIES TIMEOUT 10)
endforeach()

# 任务创建和运行入口均为生产实现；只以有限循环替代主机上的RTOS调度。
add_executable(uart_tx_worker_test platform/uart_tx_worker_test.c support/uart_tx_hal_model.c
  ../../framework/platform/mc02/bsp/usart/bsp_usart.c ../../framework/platform/mc02/bsp/usart/bsp_usart_tx.c ../../framework/platform/mc02/bsp/usart/usart_tx_port.c
  ../../framework/platform/mc02/bsp/usart/usart_tx_task.c)
target_include_directories(uart_tx_worker_test BEFORE PRIVATE fakes/usart_tx fakes/remote)
target_include_directories(uart_tx_worker_test PRIVATE . ${MC02_TEST_BSP_USART_INCLUDES} ../../framework/platform/mc02/cubemx/Core/Inc ../../framework/platform/mc02/startup/include ../../framework/platform/mc02/bsp/i2c/include ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/runtime/monitoring)
target_link_libraries(uart_tx_worker_test PRIVATE Threads::Threads)
target_compile_options(uart_tx_worker_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_uart_tx_worker_creation_and_loop COMMAND uart_tx_worker_test)
set_tests_properties(production_uart_tx_worker_creation_and_loop PROPERTIES TIMEOUT 10)

add_executable(uart_tx_callers_test platform/uart_tx_callers_test.c support/uart_tx_hal_model.c
  ../../framework/platform/mc02/bsp/usart/bsp_usart.c ../../framework/platform/mc02/bsp/usart/bsp_usart_tx.c ../../framework/platform/mc02/bsp/usart/usart_tx_port.c
  ../../framework/modules/motor/servo/servo_motor.c ../../framework/modules/communication/hc05/HC05.c
  ../../application/vision/master_process.c ../../framework/modules/communication/vision/vision_protocol.c
  ../../application/vision/vision_control.c)
target_include_directories(uart_tx_callers_test BEFORE PRIVATE fakes/usart_tx ${MC02_TEST_BSP_USART_INCLUDES}
  fakes/remote fakes/crc_protocol fakes/can_comm)
target_include_directories(uart_tx_callers_test PRIVATE . ../../framework/platform/mc02/cubemx/Core/Inc ../../framework/platform/mc02/startup/include ../../framework/platform/mc02/bsp/i2c/include ../../framework/modules/motor/servo
  ../../framework/modules/communication/hc05 ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES})
target_compile_definitions(uart_tx_callers_test PRIVATE VISION_USE_UART=1)
target_link_libraries(uart_tx_callers_test PRIVATE Threads::Threads mc02_software_crc m)
target_compile_options(uart_tx_callers_test PRIVATE -Wall -Wextra -Werror)
foreach(scenario servo hc05 vision)
  add_test(NAME production_uart_caller_${scenario} COMMAND uart_tx_callers_test ${scenario})
  set_tests_properties(production_uart_caller_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
# 所有HAL模型目标都拦截分配器，启动登记后检查队列及通知没有分配/释放。
foreach(model_target uart_tx_backend_test uart_ui_integration_test uart_tx_worker_test uart_tx_callers_test)
  target_link_options(${model_target} PRIVATE -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=free)
endforeach()
