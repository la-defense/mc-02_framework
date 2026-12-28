cmake_minimum_required(VERSION 3.21)

# 产品身份随源码版本保存；未配置分支不读取哨兵默认值，也不生成可烧固件。
include(framework/build/mc02_product.cmake)
if(NOT MC02_PRODUCT_CONFIGURED)
    message(FATAL_ERROR "MC02 product is unconfigured: no firmware is available on this branch. Use tests/host for framework tests, or select a configured product branch; see docs/workflow/specs/branch-layout.md")
endif()

# 麦轮车的两条总线和云台共用一块 F407，不进入 MC-02 的 H723 启动和链接配置。
if(MC02_PRODUCT_NAME STREQUAL "mecanum")
    project(Mecanum_Infantry LANGUAGES C ASM)
    include(vehicle/mecanum_robot/cmake/firmware.cmake)
    return()
endif()

# 固件只通过选定板型的 ARM 工具链和显式源码清单构建；主机测试使用 tests/host 工程。
project(Basic_Framework_MC02 C ASM)

include(framework/build/mc02_generated_guard.cmake)
include(framework/build/mc02_ccache.cmake)
mc02_enable_ccache()

include(framework/build/mc02_format_diagnostics.cmake)
mc02_check_format_diagnostics()
include(framework/build/mc02_dsp.cmake)

# 配置 → 选源 → 板级编译/链接参数 → 隔离目标，不能为未配置产品兜底。
include(framework/build/mc02_options.cmake)
include(framework/build/mc02_firmware.cmake)
include(framework/platform/mc02/firmware.cmake)
include(framework/build/mc02_targets.cmake)
