/** @file gimbal_pitch.h
 * @brief 达妙 pitch 轴的外部 IMU 角度闭环：目标角、角速度反馈和力矩输出。
 * @note 只在云台任务上下文调用；输出仍为 DM 协议力矩量，物理量纲待标定。
 */
#ifndef GIMBAL_PITCH_H
#define GIMBAL_PITCH_H

#include <stdint.h>
#include "controller.h"
#include "gimbal_smc.h"

#define GIMBAL_PITCH_RECOVERY_MARGIN_DEG 5.0f /**< 仅回中位流程可低于普通软件下限的角度。 */

/** @brief pitch 闭环参数；角度单位度，力矩为 DM 协议量。 */
typedef struct
{
    float min_deg;                 ///< 目标下限，单位度。
    float max_deg;                 ///< 目标上限，单位度。
    float torque_limit;            ///< 输出力矩绝对值上限，DM 协议量。
    float gravity_gain;            ///< 重力前馈增益，按 sin(pitch) 缩放，单位协议量。
    float gravity_offset;          ///< 重力前馈常值偏置，单位协议量。
    PID_Init_Config_s angle_pid;   ///< 角度环，输入 rad，输出 rad/s。
    PID_Init_Config_s speed_pid;   ///< 角速度环，输入 rad/s，输出协议力矩。
    uint32_t feedback_max_age_ms;  ///< IMU 样本允许的最大年龄，单位 ms。
    uint8_t smc_enabled;            ///< 1 在回中完成后用滑模，0 全程保留 PID。
    GimbalSmcConfig_t smc;         ///< 滑模修正力矩配置，另加重力配平后仍受 torque_limit 限制。
} GimbalPitchConfig_s;

/** @brief 初始化 pitch 闭环；配置非法或 PID 初始化失败时返回 0。 */
uint8_t GimbalPitchInit(const GimbalPitchConfig_s *config);

/** @brief 设置目标角，内部按配置上下限钳位；非有限值被忽略。 */
void GimbalPitchSetTargetDeg(float target_deg);

/** @brief 抬升到中位期间设置 pitch 目标；仅允许正常限位下方 5° 到上限之间的有限角度。
 * @return 目标可用时返回 1，否则保持原目标并返回 0。
 */
uint8_t GimbalPitchSetRecoveryTargetDeg(float target_deg);

/** @brief 使能或停止 pitch 输出；停止时清零 PID 历史。 */
void GimbalPitchSetEnabled(uint8_t enabled);

/** @brief 用一帧 IMU 反馈计算力矩。
 * @param[in] pitch_rad IMU pitch 角，单位 rad。
 * @param[in] rate_rad_s IMU pitch 角速度，单位 rad/s。
 * @param[in] sample_ms IMU 样本时刻，单位 ms。
 * @param[in] now_ms 当前时刻，单位 ms。
 * @return 本帧协议力矩；同毫秒且反馈有效时保持上次成功输出。未使能、数据失效、过期或长间隔返回0。
 */
float GimbalPitchUpdate(float pitch_rad, float rate_rad_s, uint32_t sample_ms, uint32_t now_ms);

/** @brief 停止输出并清除历史，不改变目标角。 */
void GimbalPitchStop(void);

#endif /* GIMBAL_PITCH_H */
