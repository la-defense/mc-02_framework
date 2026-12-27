/** @file commissioning_gimbal_config.h
 * @brief 受限云台手柄点动的速率、死区和命令期限。
 */
#ifndef MC02_COMMISSIONING_GIMBAL_CONFIG_H
#define MC02_COMMISSIONING_GIMBAL_CONFIG_H

#include <stdint.h>

/** @brief 云台调试人工输入参数；由本次链接的配置提供。 */
typedef struct
{
    float yaw_rate_dps;      ///< 左摇杆满幅对应的总瞄准角速率，单位度/秒。
    float pitch_rate_dps;    ///< 左摇杆竖直满幅对应的 pitch 物理角速率。
    float pitch_accel_dps2; ///< 人工pitch目标角速度变化率，单位度/秒平方。
    int16_t stick_deadband;  ///< 摇杆原始量程死区。
    uint32_t max_dt_ms;      ///< 两次积分的最大间隔，单位 ms。
} RobotCommissioningGimbalConfig_s;

/** @brief 读取只读配置。 */
const RobotCommissioningGimbalConfig_s *RobotCommissioningGimbalConfig(void);

/** @brief 校验速率、pitch加速度、死区和最大间隔。 */
uint8_t RobotCommissioningGimbalConfigValid(void);

#endif /* MC02_COMMISSIONING_GIMBAL_CONFIG_H */
