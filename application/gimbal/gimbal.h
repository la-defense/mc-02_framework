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

#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
/** @brief 云台停机前一拍的只读诊断；DAP 先读 head，再读对应槽位。
 * @note reason：1 命令缺失，2 明确失能，3 目标非法，4 回中准备失败，
 *       5 三轴 yaw 反馈失败，6 电机参考拒绝，7 pitch 姿态失效，
 *       8 pitch 电调反馈过期，9 外部停机。角度均为 IMU 原始方向的度。
 *       flags 的低 8 位是上一拍模式；第 8 位是视觉跟踪，第 16 位是回中完成，
 *       第 24 位表示本次停机时读到有效 IMU 姿态，第 25 位表示读到安全状态，
 *       第 26 位表示读到 DM 反馈；年龄为 UINT32_MAX 时表示没有对应数据。
 */
typedef struct
{
    uint32_t ms, reason, current_generation, last_generation, safety_generation, flags;
    uint32_t imu_age_ms, dm_age_ms;
    float last_pitch_deg, measured_pitch_deg;
} GimbalStopTrace_s;
#define GIMBAL_STOP_TRACE_CAPACITY 32u // 只保留最近 32 次停机，避免挤占云台任务使用的 RAM。
extern volatile GimbalStopTrace_s gimbal_stop_trace[GIMBAL_STOP_TRACE_CAPACITY];
extern volatile uint32_t gimbal_stop_trace_head;
#endif

/** @brief 复制yaw、pitch的当前电机信息，供 LCD 使用。
* @param[out] summary 输出对象，NULL 时不处理；先清零，未注册电机项保持为 0。
 */
void Gimbal_GetMotorSummary(Gimbal_Motor_Summary_t *summary);

#endif // GIMBAL_H
