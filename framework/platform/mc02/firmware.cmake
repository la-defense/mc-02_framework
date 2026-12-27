# 只服务 MC-02。其他板型即使有通用对象编译档也不能沿用 H723 的启动文件。
set(mc02_target_file "${CMAKE_CURRENT_LIST_DIR}/target.json")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${mc02_target_file}")
file(READ "${mc02_target_file}" target_profile)
foreach(field board part device cpu fpu abi)
    string(JSON target_${field} GET "${target_profile}" ${field})
endforeach()
if(NOT MC02_PRODUCT_BOARD STREQUAL "mc02" OR NOT target_board STREQUAL MC02_PRODUCT_BOARD OR
   NOT target_part STREQUAL "STM32H723VG" OR NOT target_device STREQUAL "STM32H723xx" OR
   NOT target_cpu STREQUAL "cortex-m7" OR NOT target_abi STREQUAL "hard" OR NOT target_fpu STREQUAL "fpv5-d16")
    message(FATAL_ERROR "本工程的启动、链接与 ABI 仅适配 MC-02 / STM32H723VG")
endif()
set(MCU_FLAGS -mcpu=${target_cpu} -mthumb -mfloat-abi=${target_abi} -mfpu=${target_fpu})
set(LINKER_SCRIPT "${CMAKE_SOURCE_DIR}/framework/platform/mc02/linker/STM32H723VGTx_FLASH.ld")
set(MC02_LINKER_OPTIONS)
execute_process(COMMAND "${CMAKE_LINKER}" --help OUTPUT_VARIABLE MC02_LINKER_HELP ERROR_VARIABLE MC02_LINKER_HELP_ERROR)
if("${MC02_LINKER_HELP}${MC02_LINKER_HELP_ERROR}" MATCHES "--no-warn-rwx-segments")
    list(APPEND MC02_LINKER_OPTIONS -Wl,--no-warn-rwx-segments)
endif()

option(ENABLE_PRINTF_FLOAT "链接 newlib 的 _printf_float，让 %f/%e/%g 能正常格式化" ON)
add_compile_options(-pipe ${MCU_FLAGS} -Wall -fmessage-length=0 -ffunction-sections -fdata-sections -fno-common)
if(CMAKE_BUILD_TYPE STREQUAL "Release" OR CMAKE_BUILD_TYPE STREQUAL "RelWithDebInfo")
    add_compile_options(-O2)
    if(CMAKE_BUILD_TYPE STREQUAL "RelWithDebInfo")
        add_compile_options(-g)
    endif()
elseif(CMAKE_BUILD_TYPE STREQUAL "MinSizeRel")
    add_compile_options(-Os)
else()
    add_compile_options(-Og -g -gdwarf-2)
endif()

# WSL 中的 DWARF 源路径转换为 Windows 工作区路径，供 VSCode 和 Ozone 打开源码。
execute_process(COMMAND wslpath -w "${CMAKE_SOURCE_DIR}" OUTPUT_VARIABLE MC02_DEBUG_SOURCE_ROOT OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(MC02_DEBUG_SOURCE_ROOT)
    string(REPLACE "\\" "/" MC02_DEBUG_SOURCE_ROOT "${MC02_DEBUG_SOURCE_ROOT}")
else()
    set(MC02_DEBUG_SOURCE_ROOT "${CMAKE_SOURCE_DIR}")
endif()
# 调试器使用工作区路径，固件里的 __FILE__ 只保存仓库相对位置。
add_compile_options("-fdebug-prefix-map=${CMAKE_SOURCE_DIR}=${MC02_DEBUG_SOURCE_ROOT}"
    "-fmacro-prefix-map=${CMAKE_SOURCE_DIR}/=")

add_link_options(-pipe ${MCU_FLAGS} -T${LINKER_SCRIPT} ${MC02_LINKER_OPTIONS} -lm -lc -Wl,--gc-sections -Wl,--build-id=sha1 -specs=nano.specs
    -Wl,-Map=${PROJECT_BINARY_DIR}/${MC02_OUTPUT_BASENAME}.map -Wl,--cref -Wl,--print-memory-usage)
if(ENABLE_PRINTF_FLOAT)
    add_link_options(-u _printf_float)
endif()

add_compile_definitions(USE_HAL_DRIVER ${target_device})

set(MC02_PLATFORM_INCLUDE_DIRS
    framework/platform/mc02/cubemx/Core/Inc
    framework/platform/mc02/startup/include
    framework/platform/mc02/bsp/i2c/include
    framework/platform/mc02/cubemx/USB_DEVICE/App
    framework/platform/mc02/cubemx/USB_DEVICE/Target
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Inc
    framework/platform/mc02/cubemx/Drivers/STM32H7xx_HAL_Driver/Inc/Legacy
    framework/platform/mc02/cubemx/Middlewares/Third_Party/FreeRTOS/Source/include
    framework/platform/mc02/cubemx/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS
    framework/platform/mc02/cubemx/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F
    framework/platform/mc02/cubemx/Middlewares/ST/STM32_USB_Device_Library/Core/Inc
    framework/platform/mc02/cubemx/Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
    framework/platform/mc02/cubemx/Drivers/CMSIS/Device/ST/STM32H7xx/Include
    framework/platform/mc02/cubemx/Drivers/CMSIS/Include
    framework/platform/mc02/cubemx/Middlewares/Third_Party/SEGGER/RTT
    framework/platform/mc02/cubemx/Middlewares/Third_Party/SEGGER/Config)
