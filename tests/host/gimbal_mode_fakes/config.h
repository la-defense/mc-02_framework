/** @file config.h
 * @brief 云台主机测试使用的最小车型配置结构，不连接板级配置和真实电机。
 */
#ifndef MC02_GIMBAL_MODE_TEST_CONFIG_H
#define MC02_GIMBAL_MODE_TEST_CONFIG_H

#include "motor_def.h"
#include "controller.h"
#include "../../../application/gimbal/gimbal_smc.h"

typedef enum
{
    SINGLE_GIMBAL = 0,
    MINI_GIMBAL,
    DUAL_GIMBAL,
} Gimbal_Type_e;

typedef struct
{
    float mini_yaw_offset;
    float yaw_offset;
    float pitch_max_angle;
    float pitch_min_angle;
} Gimbal_Measure_s;

typedef struct
{
    float torque_limit;
    float gravity_gain;
    float gravity_offset;
    PID_Init_Config_s angle_pid;
    PID_Init_Config_s speed_pid;
    uint32_t feedback_max_age_ms;
    uint8_t smc_enabled;
    GimbalSmcConfig_t smc;
} Gimbal_Pitch_Control_s;

typedef struct
{
    Gimbal_Type_e gimbal_type;
    Gimbal_Measure_s gimbal_offset;
    Motor_Init_Config_s yaw_motor_config;
    Motor_Init_Config_s mini_yaw_motor_config;
    Motor_Init_Config_s pitch_motor_config;
    Gimbal_Pitch_Control_s pitch_control;
    int8_t yaw_sign;
    int8_t pitch_sign;
    uint8_t directions_confirmed;
    float mini_yaw_center_deg;
    float mini_yaw_min_deg; ///< 相对机械中位的小yaw软件下限，单位度。
    float mini_yaw_max_deg; ///< 相对机械中位的小yaw软件上限，单位度。
    int8_t mini_yaw_sign;
    int8_t big_yaw_sign;
    uint8_t mini_yaw_smc_enabled; ///< 1使用小yaw滑模，0保留既有双环PID。
    uint8_t big_yaw_smc_enabled;
    GimbalSmcConfig_t big_yaw_smc;
    float big_follow_max_dps;
    float big_follow_start_deg;
    float big_follow_stop_deg;
} Gimbal_Config_s;

const Gimbal_Config_s *GimbalConfigFeed(void);

#endif
