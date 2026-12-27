# 每个消息中心测试都编译自己的平台适配器，使其使用该测试配置的锁和时钟替身。
set(MC02_HOST_MESSAGE_CENTER_SOURCES
  ../../framework/runtime/messaging/message_center.c # 实际话题实现。
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c) # 该目标所选的任务临界区和计时替身。
# Daemon 同样使用当前目标选择的同步后端；与消息中心同时使用时 CMake 共用同一源码。
set(MC02_HOST_DAEMON_SOURCES
  ../../framework/runtime/monitoring/daemon.c # 来源状态与期限计算。
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c) # 各测试选择自己的锁与时钟替身。
# 遥控输入测试编译生产适配器，仍由目标原有替身控制屏蔽状态和时钟。
set(MC02_HOST_REMOTE_SOURCES
  ../../framework/modules/remote/remote_control.c # 遥控输入及租约处理。
  ../../framework/platform/mc02/bsp/os/platform_irq_stm32.c # 保存并恢复测试目标的中断状态。
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c # 使用测试目标的时钟与任务锁。
  ../../framework/platform/mc02/bsp/bindings/board_uart_stm32.c # 生产 UART 绑定使用该目标的测试句柄。
  ../../framework/platform/mc02/bsp/bindings/platform_uart_stm32.c # 逻辑 UART 接收适配复用测试设备。
  support/remote_uart_handles.c) # 提供遥控测试未单独声明的其余 UART 句柄。
set(MC02_HOST_DJI_CONTROL_CONFIG ../../framework/modules/motor/dji/dji_motor_control_config.c) # 预检和电机测试共用驱动的来源检查。
# 电机测试按目标原有的 CAN 替身编译同一份板级绑定。
set(MC02_HOST_DJI_SOURCES
  ../../framework/modules/motor/dji/dji_motor.c # 生产电机驱动。
  ${MC02_HOST_DJI_CONTROL_CONFIG}
  ../../framework/platform/mc02/bsp/os/platform_irq_stm32.c # 电机反馈最终复核保存与恢复中断状态。
  ../../framework/platform/mc02/bsp/bindings/board_can_stm32.c # 逻辑 CAN 到测试总线的绑定。
  ../../framework/platform/mc02/bsp/can/platform_can_rx_stm32.c # 真实逻辑 CAN 接收适配。
  ../../framework/platform/mc02/bsp/adapters/platform_probe_stm32.c # 周期计数到秒的换算适配。
  ../../framework/platform/mc02/bsp/adapters/platform_time_us_stm32.c) # 沿用测试的微秒时间来源。
set(MC02_HOST_LK_SOURCES ../../framework/modules/motor/lk/LK9025.c ../../framework/platform/mc02/bsp/bindings/board_can_stm32.c) # LK 及逻辑 CAN 绑定。
set(MC02_HOST_HT_SOURCES ../../framework/modules/motor/ht/HT04.c) # HT 使用逻辑 CAN 端点替身。
set(MC02_HOST_DM_SOURCES ../../framework/platform/mc02/bsp/motor/dm/dmmotor.c ../../framework/modules/motor/dm/dm_protocol.c
  ../../framework/platform/mc02/bsp/bindings/board_can_stm32.c) # DM逐实例换算及逻辑CAN绑定。
# 裁判裸板诊断使用框架时钟和任务锁替身，验证完成通知的竞争窗口。
add_executable(referee_bench_platform_test framework/communication/referee_bench_platform_test.c
  ../../application/diagnostics/bench/referee_bench.c) # 使用生产诊断状态机和主机时间替身。
target_include_directories(referee_bench_platform_test PRIVATE ${MC02_TEST_MODULES_REFEREE_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES})
target_compile_definitions(referee_bench_platform_test PRIVATE MC02_BENCH_REFEREE_DIAGNOSTICS=1 MC02_PROFILE_BENCH_SAFE=1)
target_compile_options(referee_bench_platform_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_referee_bench_platform COMMAND referee_bench_platform_test)

# 使用生产平台信号适配和 CMSIS 替身检查参数及返回值。
add_executable(platform_signal_test platform/platform_signal_test.c ../../framework/platform/rtos/freertos/platform_signal_freertos.c)
target_include_directories(platform_signal_test BEFORE PRIVATE fakes/signal ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(platform_signal_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME production_platform_signal_adapter COMMAND platform_signal_test)

# 原来与源文件同目录的接口现已独立；只给对应的实现补充搜索路径。
set_property(SOURCE
  ../../framework/platform/mc02/bsp/os/platform_irq_stm32.c
  ../../framework/platform/mc02/bsp/os/platform_sync_freertos.c
  ../../framework/platform/rtos/freertos/platform_os_freertos.c
  ../../framework/platform/rtos/freertos/platform_scheduler_freertos.c
  ../../framework/runtime/tasks/platform_periodic.c
  APPEND PROPERTY INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api")
set_property(SOURCE
  ../../framework/platform/mc02/bsp/motor/dm/dmmotor.c
  ../../framework/platform/mc02/bsp/can/platform_can_rx_stm32.c
  ../../framework/platform/mc02/bsp/can/platform_can_periodic_stm32.c
  APPEND PROPERTY INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/mc02/bsp/bindings")
# 消息中心单独取得平台公共头，其他主机测试不继承额外路径。
set_property(SOURCE ../../framework/runtime/messaging/message_center.c APPEND PROPERTY
  INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api")
# Daemon 只需框架同步头，不依赖厂商或 RTOS 的头路径。
set_property(SOURCE ../../framework/runtime/monitoring/daemon.c APPEND PROPERTY
  INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api")
# 裁判 UI 使用框架中断和时间接口，不再从串口头间接获取芯片声明。
set_property(SOURCE ../../framework/modules/communication/referee/referee_task.c ../../framework/modules/communication/referee/referee_UI.c ../../framework/modules/communication/referee/rm_referee.c APPEND PROPERTY
  INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api")
# 安全管理只调用框架同步接口，由每个测试目标提供对应的时钟和中断模型。
set_property(SOURCE ../../framework/runtime/safety/robot_safety.c APPEND PROPERTY
  INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api")
# 板间接收及对时服务只通过框架接口获取时间与任务临界区。
set_property(SOURCE ../../framework/modules/communication/can/can_topic_link.c ../../application/topics/robot_can_bridge.c APPEND PROPERTY
  INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api")
# 上位机通信使用框架任务锁和原有毫秒时钟。
set_property(SOURCE ../../application/vision/master_process.c APPEND PROPERTY
  INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api")
add_library(mc02_robot_safety_portable OBJECT ../../framework/runtime/safety/robot_safety.c)
target_include_directories(mc02_robot_safety_portable PRIVATE ../../framework/runtime/safety ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES}
  ${MC02_TEST_BSP_RESET_RECOVERY_INCLUDES}) # 安全模块通过公开接口保存跨复位标志。
target_compile_options(mc02_robot_safety_portable PRIVATE -Wall -Wextra -Werror)
# 双板底盘路径也不得依赖厂商头或 RTOS 头。
add_library(mc02_robot_safety_chassis_portable OBJECT ../../framework/runtime/safety/robot_safety.c)
target_include_directories(mc02_robot_safety_chassis_portable PRIVATE ../../framework/runtime/safety ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES}
  ${MC02_TEST_BSP_RESET_RECOVERY_INCLUDES}) # 双板底盘采用同一接口。
target_compile_definitions(mc02_robot_safety_chassis_portable PRIVATE CHASSIS_BOARD=1)
target_compile_options(mc02_robot_safety_chassis_portable PRIVATE -Wall -Wextra -Werror)
add_library(mc02_referee_ui_portable OBJECT ../../framework/modules/communication/referee/referee_task.c)
target_include_directories(mc02_referee_ui_portable PRIVATE ${MC02_TEST_MODULES_REFEREE_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(mc02_referee_ui_portable PRIVATE -Wall -Wextra -Werror)
# 裁判图形编码与发送事件不依赖厂商或调度器头。
add_library(mc02_referee_graphics_portable OBJECT ../../framework/modules/communication/referee/referee_UI.c)
target_include_directories(mc02_referee_graphics_portable PRIVATE ${MC02_TEST_MODULES_REFEREE_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(mc02_referee_graphics_portable PRIVATE -Wall -Wextra -Werror)
# 裁判解析器只持有逻辑 UART 和框架同步类型。
add_library(mc02_referee_parser_portable OBJECT ../../framework/modules/communication/referee/rm_referee.c)
target_include_directories(mc02_referee_parser_portable PRIVATE ${MC02_TEST_MODULES_REFEREE_INCLUDES} ../../framework/runtime/monitoring
  ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES})
target_compile_options(mc02_referee_parser_portable PRIVATE -Wall -Wextra -Werror)
# 遥控源码通过框架头访问时间和中断屏蔽；其硬件串口依赖仍单独处理。
set_property(SOURCE ../../framework/modules/remote/remote_control.c APPEND PROPERTY
  INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api")
set_property(SOURCE ../../application/diagnostics/bench/remote_bench.c APPEND PROPERTY
  INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api") # 诊断任务复用框架时钟。
# 电机驱动只在注册适配处引用板级头；现有 CAN 发送接口仍待迁移。
set_property(SOURCE ../../framework/modules/motor/dji/dji_motor.c ../../framework/modules/motor/lk/LK9025.c
  ../../framework/modules/motor/ht/HT04.c ../../framework/platform/mc02/bsp/motor/dm/dmmotor.c APPEND PROPERTY
  INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/../../framework/platform/api")
add_library(mc02_daemon_portable OBJECT ../../framework/runtime/monitoring/daemon.c)
target_include_directories(mc02_daemon_portable PRIVATE ../../framework/runtime/monitoring ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(mc02_daemon_portable PRIVATE -Wall -Wextra -Werror)
# 只提供电机与算法公共头，验证配置不继承 HAL 或 RTOS 头路径。
add_library(mc02_motor_config_portable OBJECT contracts/motor_config_public_header.c)
target_include_directories(mc02_motor_config_portable PRIVATE ${MC02_TEST_MODULES_MOTOR_INCLUDES} ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_options(mc02_motor_config_portable PRIVATE -Wall -Wextra -Werror)
# CAN 帧和队列状态不需要芯片句柄或调度器头。
add_library(mc02_can_tx_header_portable OBJECT contracts/can_tx_public_header.c)
target_compile_options(mc02_can_tx_header_portable PRIVATE -Wall -Wextra -Werror)
# 板间对时计算只使用逻辑 CAN、时间映射和软件 CRC 的公共头。
add_library(mc02_can_time_sync_portable OBJECT ../../framework/modules/communication/can/can_time_sync.c)
target_include_directories(mc02_can_time_sync_portable PRIVATE ${MC02_TEST_MODULES_CAN_COMM_INCLUDES} ../../framework/modules/communication/time_sync ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_options(mc02_can_time_sync_portable PRIVATE -Wall -Wextra -Werror)
# 话题分片与消息桥接只依赖框架消息和逻辑 CAN 接口。
add_library(mc02_can_topic_portable OBJECT ../../framework/modules/communication/can/can_topic_wire.c ../../framework/modules/communication/can/can_topic_transport.c ../../framework/modules/communication/can/can_topic_bridge.c ../../framework/modules/communication/can/can_topic_link.c ../../framework/modules/communication/time_sync/time_mapping.c)
target_include_directories(mc02_can_topic_portable PRIVATE ${MC02_TEST_MODULES_CAN_COMM_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ../../framework/modules/communication/time_sync ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(mc02_can_topic_portable PRIVATE -Wall -Wextra -Werror)
# 遥控公开头不需要 HAL 或 RTOS 头。
add_library(mc02_remote_header_portable OBJECT contracts/remote_public_header.c)
target_include_directories(mc02_remote_header_portable PRIVATE ${MC02_TEST_MODULES_REMOTE_INCLUDES})
target_compile_options(mc02_remote_header_portable PRIVATE -Wall -Wextra -Werror)
# 遥控解析和在线状态只依赖逻辑 UART、来源监控及框架安全接口。
add_library(mc02_remote_control_portable OBJECT ../../framework/modules/remote/remote_control.c)
target_include_directories(mc02_remote_control_portable PRIVATE ${MC02_TEST_MODULES_REMOTE_INCLUDES} ../../framework/runtime/monitoring
  ../../framework/runtime/safety ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES})
target_compile_options(mc02_remote_control_portable PRIVATE -Wall -Wextra -Werror)
# SP／V2 与 USB／UART 的四种组合均只提供框架头路径。
foreach(protocol IN ITEMS sp v2)
  foreach(transport IN ITEMS usb uart)
    set(target "mc02_vision_${protocol}_${transport}_portable")
    add_library(${target} OBJECT ../../application/vision/master_process.c)
    target_include_directories(${target} PRIVATE ${MC02_TEST_MODULES_MASTER_MACHINE_INCLUDES} ../../framework/runtime/monitoring
      ${MC02_TEST_MODULES_ALGORITHM_INCLUDES} ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_MODULES_REFEREE_INCLUDES} ../../framework/modules/communication/time_sync
      ${MC02_TEST_BSP_USART_INCLUDES} ${MC02_TEST_BSP_USB_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES} ${MC02_TEST_BSP_LOG_INCLUDES})
    target_compile_options(${target} PRIVATE -Wall -Wextra -Werror)
    if(protocol STREQUAL "v2")
      target_compile_definitions(${target} PRIVATE MC02_VISION_PROTOCOL_V2=1)
    endif()
    if(transport STREQUAL "uart")
      target_compile_definitions(${target} PRIVATE VISION_USE_UART=1)
    else()
      target_compile_definitions(${target} PRIVATE VISION_USE_VCP=1)
    endif()
  endforeach()
endforeach()
# 仅提供框架头，验证消息中心本身不依赖 HAL／FreeRTOS 头路径。
add_library(mc02_message_center_portable OBJECT ../../framework/runtime/messaging/message_center.c)
target_include_directories(mc02_message_center_portable PRIVATE ${MC02_TEST_MODULES_MESSAGE_CENTER_INCLUDES} ${MC02_TEST_BSP_OS_INCLUDES})
target_compile_options(mc02_message_center_portable PRIVATE -Wall -Wextra -Werror)
# 不继承厂商头路径，确保公共数值头可被独立业务编译。
add_library(mc02_numeric_public_headers OBJECT contracts/numeric_public_headers.c)
target_include_directories(mc02_numeric_public_headers PRIVATE ${MC02_TEST_MODULES_ALGORITHM_INCLUDES})
target_compile_options(mc02_numeric_public_headers PRIVATE -Wall -Wextra -Werror)
# 每份平台公开头都单独成为一个翻译单元，不能依靠其他头提前声明类型。
set(MC02_PLATFORM_PUBLIC_HEADERS
  framework/platform/api/can_tx.h
  framework/platform/api/chassis_supercap_legacy.h
  framework/platform/api/usart_rx.h
  framework/platform/api/usart_tx.h
  framework/platform/api/usb/usb_transport_port.h
  framework/platform/api/platform_analog.h # 逻辑 PWM 和 ADC 输入。
  framework/platform/api/platform_buzzer.h # 板载蜂鸣器输出。
  framework/platform/mc02/bsp/startup/platform_clock_startup.h # 主时钟启动与失败处理。
  framework/platform/mc02/bsp/startup/platform_feature_startup.h # 当前板载功能所需外设的启动入口。
  framework/platform/api/platform_numeric_caps.h # 浮点与数学加速能力。
  framework/platform/api/platform_power.h # 板级受控电源逻辑接口。
  framework/platform/api/platform_resources.h # 各类逻辑资源编号。
  framework/platform/api/platform_rgb.h # 板载 RGB 输出。
  framework/platform/api/platform_can.h # 逻辑 CAN 收发。
  framework/platform/api/platform_probe.h # 短时耗时测量。
  framework/platform/api/platform_can_diagnostic.h # CAN 诊断入口。
  framework/runtime/startup/platform_clock_guard.h # 主时钟启动的固定期限。
  framework/platform/api/platform_dispatch.h # 接收和定时派发。
  framework/platform/api/platform_irq.h # 中断屏蔽状态保存和恢复。
  framework/platform/api/platform_maintenance.h # 存储等维护期入口。
  framework/platform/api/platform_os.h # 任务创建和等待。
  framework/platform/api/platform_periodic.h # 固定周期、时限结果和等待。
  framework/platform/api/platform_safety.h # 安全输出平台入口。
  framework/platform/api/platform_signal.h # 任务信号通知。
  framework/runtime/startup/platform_startup_wait.h # 早期启动的有界等待。
  framework/platform/api/platform_sync.h # 临界区和毫秒时钟。
  framework/platform/api/platform_task_stats.h # 任务统计副本。
  framework/platform/mc02/bsp/pwm/legacy/platform_pwm_legacy.h # 旧 PWM 设备适配。
  framework/platform/api/platform_spi_blocking.h # 逻辑 SPI 阻塞事务。
  framework/platform/api/platform_uart.h # 逻辑串口收发。
  framework/modules/algorithm/dsp_matrix.h # 公共矩阵运算。
  framework/modules/algorithm/fast_trig.h) # 公共三角函数。
# 新平台公开头必须显式登记，避免增加接口后未进入独立编译检查。
get_filename_component(MC02_PLATFORM_SOURCE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
file(GLOB_RECURSE MC02_DISCOVERED_PLATFORM_HEADERS CONFIGURE_DEPENDS
  "${MC02_PLATFORM_SOURCE_ROOT}/framework/platform/api/*.h"
  "${MC02_PLATFORM_SOURCE_ROOT}/framework/platform/mc02/bsp/platform_*.h"
  "${MC02_PLATFORM_SOURCE_ROOT}/framework/runtime/platform_*.h")
foreach(header IN LISTS MC02_DISCOVERED_PLATFORM_HEADERS)
  if(header MATCHES "(_stm32|_freertos)\\.h$")
    continue() # 芯片和 RTOS 私有后端不属于业务公开接口。
  endif()
  file(RELATIVE_PATH header_relative "${MC02_PLATFORM_SOURCE_ROOT}" "${header}")
  if(NOT header_relative IN_LIST MC02_PLATFORM_PUBLIC_HEADERS)
    message(FATAL_ERROR "Platform public header is not checked: ${header_relative}")
  endif()
endforeach()
set(MC02_PLATFORM_HEADER_PROBES)
foreach(header IN LISTS MC02_PLATFORM_PUBLIC_HEADERS)
  string(REPLACE "/" "_" probe_name "${header}") # 路径转为唯一的生成文件名。
  set(probe "${CMAKE_CURRENT_BINARY_DIR}/public-header-${probe_name}.c")
  file(WRITE "${probe}" "#include \"${CMAKE_CURRENT_SOURCE_DIR}/../../${header}\"\n")
  list(APPEND MC02_PLATFORM_HEADER_PROBES "${probe}")
endforeach()
add_library(mc02_platform_public_headers OBJECT ${MC02_PLATFORM_HEADER_PROBES})
target_include_directories(mc02_platform_public_headers PRIVATE ../../framework/runtime/usb)
set_target_properties(mc02_platform_public_headers PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED YES C_EXTENSIONS NO)
target_compile_options(mc02_platform_public_headers PRIVATE -Wall -Wextra -Werror)
