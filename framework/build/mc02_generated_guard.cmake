# 直接用图形工具覆盖工程时，即使已有 Ninja 缓存，也必须在下次编译前发现。
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(mc02_codegen_check "${CMAKE_SOURCE_DIR}/tools/workflow/regenerate_mc02.py")
file(GLOB_RECURSE mc02_generated_inputs CONFIGURE_DEPENDS
    "${CMAKE_SOURCE_DIR}/framework/platform/mc02/cubemx/Core/*"
    "${CMAKE_SOURCE_DIR}/framework/platform/mc02/cubemx/USB_DEVICE/*"
    "${CMAKE_SOURCE_DIR}/framework/platform/mc02/regeneration/*")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    ${mc02_generated_inputs} "${mc02_codegen_check}"
    "${CMAKE_SOURCE_DIR}/framework/platform/mc02/cubemx/Basic_Framework_MC02.ioc"
    "${CMAKE_SOURCE_DIR}/framework/platform/mc02/startup/board_entry.c"
    "${CMAKE_SOURCE_DIR}/framework/platform/mc02/startup/scheduler.c"
    "${CMAKE_SOURCE_DIR}/framework/platform/mc02/startup/include/FreeRTOSConfig.h"
    "${CMAKE_SOURCE_DIR}/framework/runtime/usb/usb_transport.h")
execute_process(COMMAND "${Python3_EXECUTABLE}" "${mc02_codegen_check}"
    RESULT_VARIABLE mc02_codegen_status)
if(NOT mc02_codegen_status STREQUAL "0")
    message(FATAL_ERROR "MC-02 外设或上电检查失败，拒绝构建；请查阅板型目录的重新生成说明")
endif()
