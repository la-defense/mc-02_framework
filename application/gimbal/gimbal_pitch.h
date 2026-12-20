/** @file gimbal_pitch.h
 * @brief 达妙 pitch 轴的外部 IMU 角度闭环：可选 PID 或滑模，输出协议力矩。
 * @note 只在云台任务上下文调用；输出仍为 DM 协议力矩量，物理量纲待标定。
 */
#ifndef GIMBAL_PITCH_H
#define GIMBAL_PITCH_H

#include <stdint.h>
#include "controller.h"
#include "gimbal_smc.h"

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
    uint8_t smc_enabled;           ///< 1 使用滑模力矩计算，0 保留串级 PID。
} GimbalPitchConfig_s;

#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED) || defined(MC02_PROFILE_COMMISSIONING_VISION_GIMBAL)
#define GIMBAL_PITCH_TRACE_MAGIC 0x50544331u
#define GIMBAL_PITCH_TRACE_VERSION 1u
#define GIMBAL_PITCH_TRACE_CAPACITY 192u

/** @brief 整车调试时每个新控制拍保存的 pitch 输入与输出；角度为 rad，力矩为 DM 协议量。 */
typedef struct
{
    uint32_t now_ms;                 ///< 本次控制计算的本机时刻。
    uint32_t sample_ms;              ///< IMU 样本的原始时刻。
    float target_rad;                ///< 物理抬头为正的目标角。
    float angle_rad;                 ///< 物理抬头为正的 IMU 角。
    float rate_rad_s;                ///< 与角度同向的 IMU 角速度。
    float filtered_rate_rad_s;      ///< 滑模使用的一阶滤波角速度。
    float smc_output_raw;           ///< 尚未叠加重力配平的滑模输出。
    float torque_raw;               ///< 加配平并限幅后的 DM 力矩参考。
} GimbalPitchTraceSample_s;

/** @brief 失能后读取的 pitch 记录；state 0 记录中、2 已冻结。
 * @note 只在失能后由探针读取，按 write_index 和 sample_count 恢复环形顺序。
 * trigger_reason 2 为停止时冻结，3 为目标移动结束或持续 1 秒后冻结。
 * reason 2 的 trigger_index 为 UINT32_MAX；reason 3 指向冻结时的最后一拍。
 */
typedef struct
{
    uint32_t magic, version, capacity, sample_count;
    uint32_t write_index, state, trigger_index, trigger_reason, post_remaining;
    GimbalPitchTraceSample_s sample[GIMBAL_PITCH_TRACE_CAPACITY];
} GimbalPitchTrace_s;

extern volatile GimbalPitchTrace_s gimbal_pitch_trace_diag;
#endif

/** @brief 初始化 pitch 闭环；配置非法或控制器初始化失败时返回 0。 */
uint8_t GimbalPitchInit(const GimbalPitchConfig_s *config);

/** @brief 设置连续规划的目标角；等效于 GimbalPitchSetReferenceDeg(target_deg, 0u)。
 * @param[in] target_deg 物理角，单位度；按配置限制范围，忽略非有限值。
 */
void GimbalPitchSetTargetDeg(float target_deg);

/** @brief 同时设置角度和输入类型，不改变使能状态。
 * @param[in] target_deg 物理角，单位度，抬头为正；内部按配置限制范围。
 * @param[in] sampled 1 表示离散角度样本，不从中估算加速度；0 表示连续规划的角度。
 * @return 成功返回 1；未初始化、角度非有限或类型无效返回 0，不覆盖原目标。调用方应停止本次输出。
 */
uint8_t GimbalPitchSetReferenceDeg(float target_deg, uint8_t sampled);

/** @brief 使能或停止 pitch 输出；停止时清零控制器历史。 */
void GimbalPitchSetEnabled(uint8_t enabled);

/** @brief 用一帧 IMU 反馈计算力矩。
 * @param[in] pitch_rad IMU pitch 角，单位 rad。
 * @param[in] rate_rad_s IMU pitch 角速度，单位 rad/s。
 * @param[in] sample_ms IMU 样本时刻，单位 ms。
 * @param[in] now_ms 当前时刻，单位 ms。
 * @return 本帧协议力矩；同毫秒且反馈有效时保持上次成功输出。未使能、数据失效、过期或长间隔返回0。
 */
float GimbalPitchUpdate(float pitch_rad, float rate_rad_s, uint32_t sample_ms, uint32_t now_ms);

/** @brief 计算本拍 pitch 力矩，外部导数只在本次调用中使用。
 * @param[in] pitch_rad 抬头为正的实测角，单位 rad。
 * @param[in] rate_rad_s 同向实测角速度，单位 rad/s。
 * @param[in] sample_ms 原始 IMU 样本时刻，单位 ms。
 * @param[in] now_ms 本机时刻，单位 ms。
 * @param[in] trajectory 新鲜离散目标的同向导数；NULL 沿用角度算法。PID 不使用此参数。
 * @return 含配平且已限幅的协议力矩，首拍和失效时为零，同毫秒保持上拍结果。
 */
float GimbalPitchUpdateTrajectory(float pitch_rad, float rate_rad_s, uint32_t sample_ms,
    uint32_t now_ms, const GimbalSmcTrajectory_t *trajectory);

/** @brief 停止输出并清除历史，不改变目标角。 */
void GimbalPitchStop(void);

#endif /* GIMBAL_PITCH_H */
