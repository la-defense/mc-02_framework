# 独立使用时只测这台车；总回归也通过同一目标编译生产代码。
cmake_minimum_required(VERSION 3.21)
if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    project(dji_c_replay C)
    enable_testing()
endif()
include(../cmake/core.cmake)
include(${MC02}/framework/build/mc02_format_diagnostics.cmake)
add_executable(cboard_replay replay.c ${CAR_SOURCES} ../board/diagnostic.c)
target_include_directories(cboard_replay PRIVATE ${CAR_HEADERS} ../board)
target_compile_features(cboard_replay PRIVATE c_std_11)
target_compile_options(cboard_replay PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_compile_definitions(cboard_replay PRIVATE ENABLE_JOINT=1)
if(UNIX)
    target_link_libraries(cboard_replay PRIVATE m)
endif()
foreach(case ports dr16 calibration direction base joint flipped arm stop disconnect freshness timing
             travel corruption limits diagnostics stress tracking dial switchback isolated
             modes observe spstream spreject spage takeover reconnect spin yawwrap coupled axisbench moving)
    add_test(NAME dji_c_${case} COMMAND cboard_replay ${case})
    set_tests_properties(dji_c_${case} PROPERTIES TIMEOUT 20)
endforeach()

# PC 只替代 DWC2 控制器和传感器输入，仍使用生产 CDC 设备层及同一批控制源。
set(usb "${MC02}/third_party/mecanum/tinyusb/src")
add_library(mi_peer STATIC usb_peer.c ../board/usb.c ../board/usb_descriptors.c ${CAR_SOURCES}
    ${usb}/tusb.c ${usb}/common/tusb_fifo.c ${usb}/device/usbd.c ${usb}/class/cdc/cdc_device.c)
target_compile_features(mi_peer PRIVATE c_std_11)
target_include_directories(mi_peer PRIVATE ${CAR_HEADERS} ../board ${usb})
target_compile_options(mi_peer PRIVATE -Wall -Wextra -Werror -fno-fast-math)
target_compile_definitions(mi_peer PRIVATE ENABLE_JOINT=1 MI_NATIVE_USB_TEST=1)
# 同一源在上层框架和本目录分别编译，CMake 的源选项按目录生效。
# 明确给本目录的每一份自有 C 源加格式诊断，不把选项传给 TinyUSB。
set_property(SOURCE ${CAR_SOURCES} replay.c usb_peer.c usb_test.c ../board/diagnostic.c
    ../board/usb.c ../board/usb_descriptors.c APPEND PROPERTY COMPILE_OPTIONS ${MC02_FORMAT_FLAGS})
if(UNIX)
    target_link_libraries(mi_peer PUBLIC m)
endif()
add_executable(mi_usb_replay usb_test.c)
target_link_libraries(mi_usb_replay PRIVATE mi_peer)
add_test(NAME dji_c_cdc COMMAND mi_usb_replay)
set_tests_properties(dji_c_cdc PROPERTIES TIMEOUT 10)

# 外部源码只读，须显式传入包含哨兵中立握手的工作树。没有它时不把普通回放算作互通。
set(MI_RESTAR_DIR "" CACHE PATH "restar-25-roi 工作树")
if(MI_RESTAR_DIR)
    enable_language(CXX)
    find_package(Eigen3 REQUIRED)
    find_package(yaml-cpp REQUIRED)
    find_package(OpenCV REQUIRED COMPONENTS core calib3d imgproc)
    find_package(fmt REQUIRED)
    find_package(Threads REQUIRED)
    add_executable(mi_restar restar/roundtrip.cpp ${MI_RESTAR_DIR}/io/gimbal/gimbal.cpp
        ${MI_RESTAR_DIR}/tasks/auto_aim/solver.cpp ${MI_RESTAR_DIR}/tools/crc.cpp
        ${MI_RESTAR_DIR}/tools/logger.cpp ${MI_RESTAR_DIR}/tools/math_tools.cpp)
    target_include_directories(mi_restar BEFORE PRIVATE restar . ${MI_RESTAR_DIR} ${OpenCV_INCLUDE_DIRS})
    target_compile_features(mi_restar PRIVATE cxx_std_17)
    target_compile_options(mi_restar PRIVATE -ffunction-sections -fdata-sections)
    target_link_options(mi_restar PRIVATE -Wl,--gc-sections)
    target_link_libraries(mi_restar PRIVATE mi_peer Eigen3::Eigen yaml-cpp ${OpenCV_LIBS} fmt::fmt Threads::Threads)
    add_test(NAME dji_c_restar COMMAND mi_restar "${MI_RESTAR_DIR}/configs/sentry.yaml")
    add_test(NAME dji_c_restar_dtr COMMAND mi_restar "${MI_RESTAR_DIR}/configs/sentry.yaml" --dtr)
    set_tests_properties(dji_c_restar dji_c_restar_dtr PROPERTIES TIMEOUT 10 RUN_SERIAL TRUE)
endif()
