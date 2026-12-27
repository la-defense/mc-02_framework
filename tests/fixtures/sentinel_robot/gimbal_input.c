/** @file gimbal_input.c
 * @brief 主机测试样本，禁止用于固件：调试输入的速率、死区及时间限制。
 */
#include "commissioning_gimbal_config.h"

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
