/** @file commissioning_gimbal_config.c
 * @brief 受限云台调试参数的唯一来源。
 */
#include "commissioning_gimbal_config.h"

#include <math.h>

static const RobotCommissioningGimbalConfig_s gimbal_config = {
    .yaw_rate_dps = 60.0f,   // 总瞄准角最大速率。
    .pitch_rate_dps = 15.0f, // 低速上下与保持已验证，现场继续核对三倍人工速率。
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
                     gimbal_config.stick_deadband >= 0 &&
                     gimbal_config.max_dt_ms > 0u && gimbal_config.max_dt_ms <= 1000u);
}
