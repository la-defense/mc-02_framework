# 仅本车型：不从 H7 的缓存或旧产品选择板型、角色和执行策略。
if(NOT MC02_PRODUCT_BOARD STREQUAL "rm-c" OR NOT MC02_PRODUCT_ROLE STREQUAL "single"
    OR DEFINED MC02_BOARD OR DEFINED MC02_BOARD_ROLE OR DEFINED MC02_BUILD_PROFILE
    OR DEFINED MC02_PROFILE OR DEFINED MC02_COMMISSIONING_TARGET OR DEFINED MC02_VEHICLE
    OR DEFINED MC02_VISION_PROTOCOL OR DEFINED MC02_VISION_TRANSPORT
    OR NOT C_PROFILE MATCHES "^(observe|vision)$" OR NOT MI_PRESET STREQUAL "c-${C_PROFILE}")
    message(FATAL_ERROR "请选择 c-observe 或 c-vision，禁止覆盖本车板型和执行模式")
endif()
include("${CMAKE_CURRENT_LIST_DIR}/core.cmake")
include("${MC02}/framework/build/mc02_format_diagnostics.cmake")
mc02_check_format_diagnostics()
if(NOT CMAKE_CROSSCOMPILING OR NOT CMAKE_C_COMPILER MATCHES "arm-none-eabi-gcc")
    message(FATAL_ERROR "请使用随附的 Cortex-M4F 交叉编译预设")
endif()
set(device "${MC02}/third_party/mecanum/STM32F4xx")
set(linker "${CMAKE_CURRENT_LIST_DIR}/f407ig.ld")
set(usb "${MC02}/third_party/mecanum/tinyusb/src")
set(dwc "${usb}/portable/synopsys/dwc2")
set(board "${CAR_DIR}/board")
set(name "c-${C_PROFILE}")
add_executable(${name} ${CAR_SOURCES}
    ${board}/main.c ${board}/board.c ${board}/imu.c ${board}/diagnostic.c
    ${board}/usb.c ${board}/usb_descriptors.c
    ${usb}/tusb.c ${usb}/common/tusb_fifo.c ${usb}/device/usbd.c ${usb}/class/cdc/cdc_device.c
    ${dwc}/dcd_dwc2.c ${dwc}/dwc2_common.c
    ${device}/Source/Templates/system_stm32f4xx.c
    ${device}/Source/Templates/gcc/startup_stm32f407xx.s)
if(C_PROFILE STREQUAL "vision")
    target_sources(${name} PRIVATE ${board}/transmit.c)
    target_compile_definitions(${name} PRIVATE ENABLE_JOINT=1)
else()
    target_compile_definitions(${name} PRIVATE ENABLE_JOINT=0)
endif()
set_target_properties(${name} PROPERTIES SUFFIX ".elf" LINK_DEPENDS "${linker}" C_STANDARD 11 C_STANDARD_REQUIRED YES)
mc02_apply_format_diagnostics(${name})
target_include_directories(${name} PRIVATE ${CAR_HEADERS} ${board} ${usb} ${device}/Include
    ${MC02}/framework/platform/mc02/cubemx/Drivers/CMSIS/Include)
target_compile_definitions(${name} PRIVATE STM32F407xx HSE_VALUE=12000000U)
target_compile_options(${name} PRIVATE -ffunction-sections -fdata-sections
    "$<$<COMPILE_LANGUAGE:C>:-Wall;-Wextra;-Werror;-fno-common;-fno-fast-math;-fstack-usage>"
    # GCC 对启动汇编的路径处理不同，单独映射调试路径，避免换目录后 Build ID 改变。
    "-ffile-prefix-map=${MC02}=/mc02" "-fdebug-prefix-map=${MC02}=/mc02"
    "-fdebug-prefix-map=${CMAKE_BINARY_DIR}=/build")
if(CMAKE_HOST_WIN32)
    # Windows 版汇编器会把中文绝对路径写入行号表。只省去 ST 启动汇编的行号，
    # 保留向量、复位符号以及全部 C 文件的调试信息，便于跨目录核对镜像。
    target_compile_options(${name} PRIVATE "$<$<COMPILE_LANGUAGE:ASM>:-g0>")
endif()
target_link_options(${name} PRIVATE "-T${linker}" -nostartfiles --specs=nano.specs --specs=nosys.specs
    "-Wl,-Map=${name}.map,--gc-sections,--build-id=sha1,--print-memory-usage")
target_link_libraries(${name} PRIVATE m)
find_program(SIZE_TOOL arm-none-eabi-size REQUIRED)
find_program(OBJCOPY_TOOL arm-none-eabi-objcopy REQUIRED)
add_custom_command(TARGET ${name} POST_BUILD
    # 两个 Ninja 预设都在本构建目录生成 ELF。只传文件名，避免工具误读中文绝对路径。
    COMMAND ${SIZE_TOOL} $<TARGET_FILE_NAME:${name}>
    COMMAND ${OBJCOPY_TOOL} --gap-fill 0xff -O binary $<TARGET_FILE_NAME:${name}> ${name}.bin
    COMMAND ${OBJCOPY_TOOL} --gap-fill 0xff -O ihex $<TARGET_FILE_NAME:${name}> ${name}.hex
    BYPRODUCTS ${name}.bin ${name}.hex VERBATIM)
