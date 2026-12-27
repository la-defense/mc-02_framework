# 先检查车型、核心资料和模块依赖，再决定实际参与构建的源码。
include(framework/build/mc02_configure_vehicle.cmake)
if(MC02_COMMISSIONING_INTEGRATED_VISION AND
   (MC02_FEATURE_SHOOTER OR NOT MC02_FEATURE_MOTOR_CONTROL OR NOT MC02_FEATURE_VISION OR
    NOT MC02_FEATURE_COMMAND OR NOT MC02_FEATURE_REMOTE OR NOT MC02_FEATURE_GIMBAL OR NOT MC02_FEATURE_CHASSIS))
    message(FATAL_ERROR "综合视觉跟踪版须包含遥控、视觉、命令、底盘和云台驱动，禁止发射模块")
endif()
if(MC02_BENCH_SMC_OBSERVER AND
   (NOT MC02_FEATURE_VISION OR MC02_FEATURE_COMMAND OR MC02_FEATURE_REMOTE OR MC02_FEATURE_CHASSIS OR
    MC02_FEATURE_GIMBAL OR MC02_FEATURE_SHOOTER OR MC02_FEATURE_MOTOR_CONTROL))
    message(FATAL_ERROR "滑模试算只允许接收视觉数据，不允许遥控、动作或发射模块")
endif()
set(MC02_PLATFORM_TIM5_PERIODIC FALSE) # 资源选择仅由已校验的车型功能和裸板诊断决定。
if(MC02_BENCH_TIM5_DIAGNOSTICS OR MC02_FEATURE_CHASSIS)
    # 只接管未交给 CubeMX 的 TIM5；底盘运行时仍要按车型周期选择是否申请通道。
    file(STRINGS "${CMAKE_SOURCE_DIR}/framework/platform/mc02/cubemx/Basic_Framework_MC02.ioc" tim5_claims
        REGEX "^Mcu[.]IP[0-9]+=TIM5$|^NVIC[.]TIM5_IRQn=|^TIM5[.]|^SH[.]S_TIM5_|[.]Signal=(S_)?TIM5_")
    if(tim5_claims)
        message(FATAL_ERROR "框架周期唤醒与 CubeMX 中的 TIM5 配置冲突")
    endif()
    set(MC02_PLATFORM_TIM5_PERIODIC TRUE) # 由车型模块选择或裸板自测引入 H723 硬件后端。
    add_compile_definitions(MC02_PLATFORM_TIM5_PERIODIC=1) # 声明该后端同时可供平台和任务使用。
endif()
# 源码清单读取已经解析并校验过的配置，确保协议和板级角色只编译所选实现。
include(framework/build/mc02_firmware_sources.cmake)
if(MC02_COMMISSIONING_INTEGRATED_VISION)
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_commissioning_integrated_vision")
elseif(MC02_COMMISSIONING_VISION_GIMBAL)
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_commissioning_vision_gimbal")
elseif(MC02_COMMISSIONING_INTEGRATED)
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_commissioning_integrated")
elseif(MC02_COMMISSIONING_SHOOTER)
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_commissioning_shooter")
elseif(MC02_COMMISSIONING_FRICTION)
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_commissioning_friction")
elseif(MC02_COMMISSIONING_LOADER)
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_commissioning_loader")
elseif(MC02_COMMISSIONING_VEHICLE)
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_commissioning_vehicle")
elseif(MC02_COMMISSIONING_CHASSIS)
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_commissioning_chassis") # 受限运动与只读观察分别命名。
elseif(MC02_COMMISSIONING_GIMBAL)
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_commissioning_gimbal")
elseif(MC02_PROFILE STREQUAL "commissioning")
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_commissioning_observe") # 产物名称不能与裸板或生产固件混淆。
elseif(MC02_PROFILE STREQUAL "bench_safe")
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_bench_safe")
elseif(MC02_BOARD_ROLE STREQUAL "single")
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_robot")
elseif(MC02_BOARD_ROLE STREQUAL "chassis")
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_chassis_robot")
else()
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_gimbal_robot")
endif()
if(MC02_BENCH_RC_DIAGNOSTICS)
    if(MC02_PROFILE STREQUAL "commissioning")
        set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_commissioning_observe_rcdiag") # 遥控观察固件也保留独立名称。
    else()
        set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_rcdiag_bench_safe")
    endif()
elseif(MC02_BENCH_REFEREE_DIAGNOSTICS)
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_refdiag_bench_safe")
elseif(MC02_BENCH_CRASH_DIAGNOSTICS)
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_crashdiag_bench_safe")
elseif(MC02_BENCH_SMC_OBSERVER)
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_smc_observer_bench_safe") # 与只读协议版、整车版分开。
elseif(MC02_BENCH_PROTOCOL_OBSERVER)
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_protocol_observer_bench_safe")
elseif(MC02_BENCH_USB_DIAGNOSTICS)
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_usbtest_bench_safe")
elseif(MC02_BENCH_TIM5_DIAGNOSTICS)
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_timertest_bench_safe") # 调试器可明确区分一次性计时诊断产物。
elseif(MC02_BENCH_MOTOR_IDENT_DIAGNOSTICS)
    set(MC02_OUTPUT_BASENAME "${PROJECT_NAME}_ident_bench_safe") # 只读电机识别固件，与裸板和观察固件分开命名。
endif()

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "构建类型" FORCE)
endif()
