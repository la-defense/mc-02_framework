/** @file imu_mount.c
 * @brief 本车安装约定。保持原来的单位比例与零偏角，不代替开机标定。
 */
#include "imu_mount.h"

const IMU_Param_t vehicle_imu_mount = {
    .flag = 1u, // 第一次修正时重算旋转矩阵。
    .scale = {1.0f, 1.0f, 1.0f},
    .Yaw = 0.0f,
    .Pitch = 0.0f,
    .Roll = 0.0f,
};

float VehicleImuPitchRate(const float gyro_rad_s[3])
{
    return gyro_rad_s[X]; // 保持本分支原来的上行轴选择。
}
