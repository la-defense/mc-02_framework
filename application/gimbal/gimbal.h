/** @file gimbal.h
* @brief 云台应用入口：初始化资源，周期接收控制消息，并提供 LCD 所需的电机信息。
 */
#ifndef GIMBAL_H
#define GIMBAL_H

#include "dji_motor.h"
#include "../robot_control_tasks.h"

typedef struct
{
    DJIMotorSummary_t yaw;
    DJIMotorSummary_t pitch;
} Gimbal_Motor_Summary_t;

/** @brief 复制yaw、pitch的当前电机信息，供 LCD 使用。
* @param[out] summary 输出对象，NULL 时不处理；先清零，未注册电机项保持为 0。
 */
void Gimbal_GetMotorSummary(Gimbal_Motor_Summary_t *summary);

/** @brief 读取导航所需的实际角度。初始化后在普通任务调用，不使能电机。
 * @param[out] pitch_rad 按安装方向修正的 IMU 俯仰角，抬头为正，单位 rad。
 * @param[out] yaw_rad 大 yaw 编码器相对车头角，左转为正，范围 [-π, π]。
 * @param[out] source_ms 大 yaw 原始反馈时刻，单位 ms。
 * @return 成功返回 1；空指针、数据失效时返回 0，不改写输出。
 */
uint8_t GimbalReadNavigationJoint(float *pitch_rad, float *yaw_rad, uint32_t *source_ms);

#endif // GIMBAL_H
