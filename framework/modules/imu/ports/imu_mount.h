/** @file imu_mount.h
 * @brief 本次装配的安装修正。数据由车型提供，姿态任务只复制一次。
 */
#ifndef INS_MOUNT_H
#define INS_MOUNT_H

#include "ins_task.h"

extern const IMU_Param_t vehicle_imu_mount; ///< 比例、安装偏角和首次重算标记。

/** @brief 按本车安装方向读取俯仰角速度；不改变单位、符号或传感器状态。
 * @param[in] gyro_rad_s 当前有效样本的机体系三轴角速度，单位 rad/s。
 * @return 对应俯仰轴的角速度，单位 rad/s。
 */
float VehicleImuPitchRate(const float gyro_rad_s[3]);

#endif /* INS_MOUNT_H */
