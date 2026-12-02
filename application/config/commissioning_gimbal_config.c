/** @file commissioning_gimbal_config.c
 * @brief 受限云台调试参数的唯一来源。
 */
#include "commissioning_gimbal_config.h"

#include <math.h>

static const RobotCommissioningGimbalConfig_s gimbal_config = {
    .yaw_rate_dps = 120.0f,  // 按现场要求将总瞄准角最大速率提高一倍。
    .pitch_rate_dps = 75.0f, // 继续按现场要求提速，低于速度环输入1.5rad/s上限。
    .pitch_accel_dps2 = 300.0f, // 满速约0.25秒建立，缓和四连杆下放与换向。
    .stick_deadband = 30,    // 遥控原始量程的 30/660。
    .max_dt_ms = 100u,       // 超过该间隔不积分，等待新输入。
};

const RobotCommissioningGimbalConfig_s *RobotCommissioningGimbalConfig(void)
{
    return &gimbal_config;
}

uint8_t RobotCommissioningGimbalConfigValid(void)
{
    return (uint8_t)(isfinite(gimbal_config.yaw_rate_dps) && gimbal_config.yaw_rate_dps > 0.0f &&
                     isfinite(gimbal_config.pitch_rate_dps) && gimbal_config.pitch_rate_dps > 0.0f &&
                     isfinite(gimbal_config.pitch_accel_dps2) && gimbal_config.pitch_accel_dps2 > 0.0f &&
                     gimbal_config.stick_deadband >= 0 &&
                     gimbal_config.max_dt_ms > 0u && gimbal_config.max_dt_ms <= 1000u);
}
