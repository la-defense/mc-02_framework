# 产品和主机回放共用同一批生产源文件。禁止从历史工程或测试替身取得算法。
get_filename_component(CAR_DIR "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
get_filename_component(MC02 "${CAR_DIR}/../.." ABSOLUTE)
set(CAR_SOURCES
    ${CAR_DIR}/src/wire.c
    ${CAR_DIR}/src/calibration.c
    ${CAR_DIR}/src/control.c
    ${CAR_DIR}/src/supervisor.c
    ${CAR_DIR}/src/vision.c
    ${MC02}/application/cmd/vehicle/integrated_rc_mode.c
    ${MC02}/application/vision/vision_control.c
    ${MC02}/framework/modules/communication/vision/vision_protocol.c
    ${MC02}/framework/common/checksum/crc.c
    ${MC02}/framework/modules/kinematics/mecanum.c
    ${MC02}/framework/modules/kinematics/chassis_kinematics.c
    ${MC02}/framework/modules/algorithm/controller.c
    ${MC02}/framework/modules/algorithm/vector3.c
    ${MC02}/framework/modules/input/std_cmd.c)
set(CAR_HEADERS
    ${CAR_DIR}/include
    ${MC02}/framework/modules/kinematics
    ${MC02}/framework/modules/algorithm
    ${MC02}/framework/modules/input
    ${MC02}/framework/modules/remote
    ${MC02}/framework/modules/sensors/bmi088
    ${MC02}/framework/modules/communication/vision
    ${MC02}/framework/common/checksum
    ${MC02}/application/cmd/vehicle
    ${MC02}/application/vision)
