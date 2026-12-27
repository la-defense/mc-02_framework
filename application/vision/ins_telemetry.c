/** @file ins_telemetry.c
 * @brief 由应用决定如何把姿态和原始加速度交给上位机，不在 IMU 任务内拼业务字段。
 */
#include "../../framework/build/build_selection.h"
#if MC02_FEATURE_VISION
#include "ins_telemetry.h"
#include "imu_mount.h"
#include <master_process.h> // 主机测试可显式替换传输端，不能因源文件同目录绕过替身。
#include "robot_safety.h"
#include "../../framework/contracts/general_def.h"
#include <stddef.h>
#include <string.h>

#if defined(MC02_VISION_PROTOCOL_V2)
void InsPublishAcceleration(const float acceleration[3], uint32_t sequence, uint32_t time_ms)
{
    VisionIMUSample_t sample = {0};
    if (acceleration != NULL)
    {
        sample.valid = 1u;
        sample.sample_sequence = sequence;
        sample.sample_time_ms = time_ms;
        memcpy(sample.acceleration_m_s2, acceleration, sizeof(sample.acceleration_m_s2));
    }
    (void)VisionUpdateIMUSample(&sample); // 坏样本也要发布失效标记。
}
#endif

#if !defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
void InsPublishAttitude(const INS_t *attitude)
{
    if (attitude == NULL)
    {
        VisionUpdateTx(0u, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                       VISION_BULLET_SPEED_DEFAULT, 0u);
        return;
    }
#if defined(MC02_PROFILE_COMMISSIONING_VISION_GIMBAL)
    const uint8_t ready = RobotSafetyGetState() == ROBOT_READY ? 1u : 0u;
#else
    const uint8_t ready = RobotSafetyIsReady() ? 1u : 0u;
#endif
    // 只报告已有状态，不在这里授予运动许可。角度转弧度，角速度已经是 rad/s。
    const float to_rad = 1.0f / RAD_2_DEGREE;
    VisionUpdateTx(ready, attitude->q[0], attitude->q[1], attitude->q[2], attitude->q[3],
                   attitude->Yaw * to_rad, attitude->Gyro[Z],
                   attitude->Pitch * to_rad, VehicleImuPitchRate(attitude->Gyro),
                   VISION_BULLET_SPEED_DEFAULT, 0u);
}
#endif
#endif
