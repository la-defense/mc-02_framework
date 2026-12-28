/** @file sentry_attitude_rates.h
 * @brief 哨兵综合视觉版共用的角速度换算，供状态上行和双偏航控制读取同一物理量。
 */
#ifndef SENTRY_ATTITUDE_RATES_H
#define SENTRY_ATTITUDE_RATES_H

#include "ins_task.h"
#include <math.h>
#include <stddef.h>
#include <stdint.h>

/**
 * @brief 按 Z-Y-X 欧拉顺序把机体角速度投影到固件使用的偏航和俯仰方向。
 * @param[in] ins 调用方已核对来源和时效的同一拍姿态，四元数顺序为 w、x、y、z。
 * @param[out] yaw_rate 绕世界竖轴的偏航角变化率，rad/s。
 * @param[out] pitch_rate 按所选姿态后端定义的俯仰角变化率，rad/s。
 * @return 成功返回 1。空指针、姿态异常、靠近欧拉奇点或角速度无效时返回 0，不改输出。
 */
static inline uint8_t SentryAttitudeRates(const INS_Control_Snapshot_s *ins,
                                          float *yaw_rate, float *pitch_rate)
{
    if (ins == NULL || yaw_rate == NULL || pitch_rate == NULL) return 0u;
    const float w = ins->q[0], x = ins->q[1], y = ins->q[2], z = ins->q[3];
    const float n = w*w + x*x + y*y + z*z;
    if (!isfinite(n) || fabsf(n - 1.0f) > 0.02f) return 0u; // 四元数长度偏差约 1% 以上时跳过。
    const float r32 = 2.0f * (y*z + w*x) / n; // cos(中间角) × sin(X 角)。
    const float r33 = (w*w - x*x - y*y + z*z) / n; // cos(中间角) × cos(X 角)。
    const float horizontal = r32*r32 + r33*r33; // 中间角的余弦平方。
    if (horizontal < 0.01f) return 0u; // 接近 ±90° 时无法可靠区分 X 和 Z 角的变化。
    const float *gyro = ins->gyro_rad_s;
    const float yaw_dot = (r32 * gyro[Y] + r33 * gyro[Z]) / horizontal; // 不对跨圈的偏航角做差分。
#if MC02_IMU_BACKEND_FUSION
    const float pitch_dot = (r33 * gyro[Y] - r32 * gyro[Z]) / sqrtf(horizontal); // Fusion 取中间 Y 角。
#else
    const float r31 = 2.0f * (x*z - w*y) / n; // 负的中间角正弦。
    const float pitch_dot = gyro[X] - r31 * yaw_dot; // QuaternionEKF 的 Pitch 是 X 角。
#endif
    if (!isfinite(yaw_dot) || !isfinite(pitch_dot)) return 0u;
    *yaw_rate = yaw_dot;
    *pitch_rate = pitch_dot;
    return 1u;
}

#endif
