# 双裸板独立入口，只链接通信、消息中心、计时和两个最小硬件后端。
cmake_minimum_required(VERSION 3.20)
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)
project(dual_can_bench C ASM)
get_filename_component(ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
set(BENCH_BOARD "" CACHE STRING "mc02-h723 或 dji-c-f407")
set(COMMON "${ROOT}/application/dual_can_bench/main.c" "${ROOT}/modules/can_comm/dual_can_bench.c"
    "${ROOT}/modules/can_comm/can_topic_wire.c" "${ROOT}/modules/time_sync/time_mapping.c" "${ROOT}/modules/algorithm/crc.c"
    "${ROOT}/application/dual_can_bench/topic_bridge.c" "${ROOT}/application/dual_can_bench/time_service.c"
    "${ROOT}/bsp/dual_can_bench/bench_can_rx.c" "${ROOT}/bsp/dual_can_bench/bench_runtime_freertos.c"
    "${ROOT}/bsp/os/platform_os_freertos.c" "${ROOT}/bsp/os/platform_scheduler_freertos.c"
    "${ROOT}/bsp/dual_can_bench/platform_can_bench.c" "${ROOT}/bsp/can/can_tx_queue.c"
    "${ROOT}/modules/can_comm/can_topic_bridge.c" "${ROOT}/modules/can_comm/can_topic_transport.c"
    "${ROOT}/modules/can_comm/can_time_sync.c"
    "${ROOT}/modules/message_center/message_center.c")
if(BENCH_BOARD STREQUAL "mc02-h723")
    set(CPU -mcpu=cortex-m7 -mfpu=fpv5-d16)
    set(CHIP STM32H723xx)
    set(ROLE 1)
    set(BENCH_RAM_ORIGIN 0x24000000)
    set(HAL "${ROOT}/Drivers/STM32H7xx_HAL_Driver")
    set(DEVICE "${ROOT}/Drivers/CMSIS/Device/ST/STM32H7xx/Include")
    set(BOARD "${ROOT}/bsp/dual_can_bench/stm32h7")
    set(STARTUP "${ROOT}/startup_stm32h723xx.s" "${ROOT}/Core/Src/system_stm32h7xx.c")
    set(ADAPTER "${BOARD}/bench_board_stm32h723.c")
    set(PREFIX stm32h7xx_hal)
    set(HAL_NAMES "" _cortex _flash _flash_ex _gpio _pwr _pwr_ex _rcc _rcc_ex _fdcan)
elseif(BENCH_BOARD STREQUAL "dji-c-f407")
    set(CPU -mcpu=cortex-m4 -mfpu=fpv4-sp-d16)
    set(CHIP STM32F407xx)
    set(ROLE 2)
    set(BENCH_RAM_ORIGIN 0x20000000)
    set(VENDOR "${ROOT}/platform/stm32f407/vendor")
    set(HAL "${VENDOR}/HAL")
    set(DEVICE "${VENDOR}/CMSIS/Include")
    set(BOARD "${ROOT}/bsp/dual_can_bench/stm32f4")
    set(STARTUP "${VENDOR}/startup_stm32f407xx.s" "${VENDOR}/CMSIS/Source/system_stm32f4xx.c")
    set(ADAPTER "${BOARD}/bench_board_stm32f407.c")
    set(PREFIX stm32f4xx_hal)
    set(HAL_NAMES "" _cortex _flash _flash_ex _gpio _pwr _rcc _rcc_ex _can)
else()
    message(FATAL_ERROR "BENCH_BOARD must be mc02-h723 or dji-c-f407; no fallback")
endif()
set(VENDOR_SOURCES "${HAL}/Src/${PREFIX}.c")
foreach(name IN LISTS HAL_NAMES)
    if(NOT name STREQUAL "")
        list(APPEND VENDOR_SOURCES "${HAL}/Src/${PREFIX}${name}.c")
    endif()
endforeach()
# 复用仓库已使用的FreeRTOS 10.3.1内核与Cortex-M浮点端口，不修改第三方源码。
set(RTOS "${ROOT}/Middlewares/Third_Party/FreeRTOS/Source")
list(APPEND COMMON "${RTOS}/tasks.c" "${RTOS}/list.c" "${RTOS}/queue.c" "${RTOS}/event_groups.c"
    "${RTOS}/portable/MemMang/heap_4.c" "${RTOS}/portable/GCC/ARM_CM4F/port.c" "${RTOS}/CMSIS_RTOS/cmsis_os.c")
set(INPUTS ${COMMON} ${ADAPTER} ${STARTUP} ${VENDOR_SOURCES} "${CMAKE_CURRENT_LIST_FILE}" "${CMAKE_CURRENT_LIST_DIR}/linker.ld.in")
file(GLOB CONF "${BOARD}/*.h" "${ROOT}/bsp/dual_can_bench/*.h" "${ROOT}/modules/can_comm/dual_can_bench.h")
# 把公开协议、桥接和芯片头文件也计入身份，防止仅改头文件后沿用旧来源编号。
file(GLOB_RECURSE HEADER_INPUTS
    "${ROOT}/application/dual_can_bench/*.h" "${ROOT}/modules/can_comm/*.h"
    "${ROOT}/modules/time_sync/*.h" "${ROOT}/modules/message_center/*.h"
    "${ROOT}/modules/algorithm/*.h" "${ROOT}/bsp/can/*.h" "${ROOT}/bsp/os/*.h"
    "${ROOT}/bsp/board/*.h" "${HAL}/Inc/*.h" "${DEVICE}/*.h"
    "${ROOT}/Drivers/CMSIS/Include/*.h" "${RTOS}/include/*.h"
    "${RTOS}/portable/GCC/ARM_CM4F/*.h" "${RTOS}/CMSIS_RTOS/*.h")
list(APPEND INPUTS ${CONF} ${HEADER_INPUTS})
set(HASH_INPUT "${BENCH_BOARD};${CMAKE_C_COMPILER_VERSION};${CPU};Og")
foreach(source IN LISTS INPUTS)
    file(SHA256 "${source}" HASH)
    string(APPEND HASH_INPUT "${HASH}")
endforeach()
string(SHA256 SOURCE_HASH "${HASH_INPUT}")
string(SUBSTRING "${SOURCE_HASH}" 0 8 FIRMWARE_TAG)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${INPUTS})
configure_file(linker.ld.in "${CMAKE_BINARY_DIR}/linker.ld" @ONLY)
add_executable(dual_can_${BENCH_BOARD} ${COMMON} ${ADAPTER} ${STARTUP} ${VENDOR_SOURCES})
set(TARGET dual_can_${BENCH_BOARD})
set_target_properties(${TARGET} PROPERTIES SUFFIX .elf)
target_include_directories(${TARGET} PRIVATE "${BOARD}" "${ROOT}/bsp/dual_can_bench" "${HAL}/Inc" "${DEVICE}"
    "${ROOT}/Drivers/CMSIS/Include" "${ROOT}/modules/can_comm" "${ROOT}/modules/time_sync" "${ROOT}/modules/algorithm"
    "${ROOT}/modules/message_center" "${ROOT}/bsp/os" "${RTOS}/include"
    "${RTOS}/portable/GCC/ARM_CM4F" "${RTOS}/CMSIS_RTOS")
target_compile_definitions(${TARGET} PRIVATE USE_HAL_DRIVER ${CHIP} BENCH_ROLE=${ROLE}
    BENCH_BOARD_NAME="${BENCH_BOARD}" BENCH_SOURCE_HASH="${SOURCE_HASH}" BENCH_FIRMWARE_TAG=0x${FIRMWARE_TAG}u)
target_compile_options(${TARGET} PRIVATE ${CPU} -mthumb -mfloat-abi=hard -Og -g3 -Wall -Wextra -Werror=implicit-function-declaration -ffunction-sections -fdata-sections -fno-common)
target_link_options(${TARGET} PRIVATE ${CPU} -mthumb -mfloat-abi=hard -nostartfiles --specs=nano.specs --specs=nosys.specs
    "-T${CMAKE_BINARY_DIR}/linker.ld" -Wl,--gc-sections "-Wl,-Map=${CMAKE_BINARY_DIR}/${TARGET}.map")
add_custom_command(TARGET ${TARGET} POST_BUILD COMMAND arm-none-eabi-size $<TARGET_FILE:${TARGET}>
    COMMAND arm-none-eabi-objcopy -O binary $<TARGET_FILE:${TARGET}> "${CMAKE_BINARY_DIR}/${TARGET}.bin")
file(WRITE "${CMAKE_BINARY_DIR}/identity.json" "{\"board\":\"${BENCH_BOARD}\",\"source_hash\":\"${SOURCE_HASH}\",\"firmware_tag\":\"${FIRMWARE_TAG}\",\"actuators\":false}\n")
