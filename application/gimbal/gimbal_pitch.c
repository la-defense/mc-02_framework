/** @file gimbal_pitch.c
 * @brief 用外部 IMU 的 pitch 角和角速度驱动达妙力矩，可选串级 PID 或边界层滑模。
 */
#include "gimbal_pitch.h"

#include <math.h>
#include <stddef.h>

#define GIMBAL_PITCH_DEG_TO_RAD 0.017453292519943295f

static GimbalPitchConfig_s pitch_config;
static PIDInstance pitch_angle_pid;
static PIDInstance pitch_speed_pid;
static GimbalSmcState_t pitch_smc_state; // 与 PID 使用同一目标和 IMU 反馈，失能时清历史。
static GimbalSmcConfig_t pitch_smc_config;
static float pitch_target_rad;
static uint8_t pitch_enabled;
static uint8_t pitch_prepared;
static uint8_t pitch_has_sample;
static uint32_t pitch_last_calc_ms;
static float pitch_last_torque; // 同一毫秒重复调用时保持最近一次成功计算的力矩。
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL)
volatile uint32_t gimbal_pitch_same_ms_hold_diag; // 记录避免零力矩脉冲的次数，失能后保留便于只读核对。
#endif

static uint8_t ConfigValid(const GimbalPitchConfig_s *config)
{
    return config != NULL && isfinite(config->min_deg) && isfinite(config->max_deg) &&
           config->min_deg < config->max_deg &&
           isfinite(config->torque_limit) && config->torque_limit > 0.0f &&
           isfinite(config->gravity_gain) && isfinite(config->gravity_offset) &&
           config->feedback_max_age_ms > 0u && config->smc_enabled <= 1u;
}

uint8_t GimbalPitchInit(const GimbalPitchConfig_s *config)
{
    pitch_prepared = 0u;
    pitch_enabled = 0u;
    pitch_has_sample = 0u;
    pitch_last_calc_ms = 0u;
    pitch_target_rad = 0.0f;
    pitch_last_torque = 0.0f;
    GimbalSmcReset(&pitch_smc_state);
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL)
    gimbal_pitch_same_ms_hold_diag = 0u;
#endif
    if (!ConfigValid(config))
        return 0u;
    pitch_config = *config;
    // DM 输出单位为协议力矩，以下增益是初始调试值；幅值继续由车型配置限制。
    pitch_smc_config = (GimbalSmcConfig_t){
        .lambda = 5.0f, .reach_gain = 5.0f, .switch_accel = 0.2f,
        .boundary_rate = 0.1f, .drive_gain = 1.0f,
        .angle_deadband_rad = 0.25f * GIMBAL_PITCH_DEG_TO_RAD,
        .target_rate_max = 1.0f, .target_accel_max = 10.0f,
        .rate_filter_s = 0.008f, .output_slew_raw_s = 30.0f,
        .output_max = config->torque_limit, .max_dt_ms = 20u};
    if (config->smc_enabled && !GimbalSmcConfigValid(&pitch_smc_config))
        return 0u;
    if (PIDInit(&pitch_angle_pid, &pitch_config.angle_pid) != PID_OK ||
        PIDInit(&pitch_speed_pid, &pitch_config.speed_pid) != PID_OK)
        return 0u;
    pitch_prepared = 1u;
    return 1u;
}

void GimbalPitchSetTargetDeg(float target_deg)
{
    if (!pitch_prepared || !isfinite(target_deg))
        return;
    if (target_deg < pitch_config.min_deg)
        target_deg = pitch_config.min_deg;
    if (target_deg > pitch_config.max_deg)
        target_deg = pitch_config.max_deg;
    pitch_target_rad = target_deg * GIMBAL_PITCH_DEG_TO_RAD;
}

void GimbalPitchSetEnabled(uint8_t enabled)
{
    if (!pitch_prepared)
        return;
    if (pitch_enabled == (enabled != 0u ? 1u : 0u))
        return; // 应用每拍报告使能；只有状态变化时才清除 PID 和首帧标记。
    pitch_enabled = enabled != 0u ? 1u : 0u;
    pitch_has_sample = 0u;
    pitch_last_calc_ms = 0u;
    pitch_last_torque = 0.0f;
    GimbalSmcReset(&pitch_smc_state);
    (void)PIDReset(&pitch_angle_pid);
    (void)PIDReset(&pitch_speed_pid);
}

float GimbalPitchUpdate(float pitch_rad, float rate_rad_s, uint32_t sample_ms, uint32_t now_ms)
{
    if (!pitch_prepared || !pitch_enabled)
        return 0.0f;
    if (!isfinite(pitch_rad) || !isfinite(rate_rad_s) ||
        (uint32_t)(now_ms - sample_ms) > pitch_config.feedback_max_age_ms)
    {
        GimbalPitchStop();
        return 0.0f;
    }
    if (!pitch_has_sample)
    {
        pitch_last_calc_ms = now_ms;
        pitch_has_sample = 1u;
        if (pitch_config.smc_enabled)
        {
            float ignored = 0.0f;
            if (!GimbalSmcUpdate(&pitch_smc_state, &pitch_smc_config,
                    pitch_target_rad, pitch_rad, rate_rad_s, now_ms, &ignored))
            {
                GimbalPitchStop();
                return 0.0f;
            }
        }
        return 0.0f; // 第一帧只建立计算基准，下一拍开始闭环。
    }
    const uint32_t elapsed_ms = now_ms - pitch_last_calc_ms;
    if (elapsed_ms == 0u)
    {
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL)
        if (pitch_last_torque != 0.0f && gimbal_pitch_same_ms_hold_diag < UINT32_MAX)
            ++gimbal_pitch_same_ms_hold_diag; // 区分真正保持非零力矩与启动首帧。
#endif
        return pitch_last_torque; // 反馈已在前面检查；没有新的时间步时不制造零力矩脉冲。
    }
    pitch_last_calc_ms = now_ms;
    pitch_last_torque = 0.0f; // 本次后续计算若失败，同毫秒重入也不能重放更早的力矩。
    if (elapsed_ms > 50u)
    {
        GimbalSmcReset(&pitch_smc_state);
        pitch_has_sample = 0u;
        (void)PIDReset(&pitch_angle_pid);
        (void)PIDReset(&pitch_speed_pid);
        return 0.0f; // 长间隔属于异常，清除历史后从新反馈重新建立闭环。
    }
    const float dt_s = (float)elapsed_ms * 0.001f;

    float torque = 0.0f;
    if (pitch_config.smc_enabled)
    {
        if (!GimbalSmcUpdate(&pitch_smc_state, &pitch_smc_config,
                pitch_target_rad, pitch_rad, rate_rad_s, now_ms, &torque))
        {
            pitch_has_sample = 0u; // 数值或时序失效后，下一帧重新建立时间基准。
            return 0.0f;
        }
    }
    else
    {
        float rate_ref = 0.0f;
        if (PIDCalculate(&pitch_angle_pid, pitch_rad, pitch_target_rad, dt_s, &rate_ref) != PID_OK ||
            PIDCalculate(&pitch_speed_pid, rate_rad_s, rate_ref, dt_s, &torque) != PID_OK)
            return 0.0f;
    }

    torque += pitch_config.gravity_gain * sinf(pitch_rad) + pitch_config.gravity_offset;
    if (!isfinite(torque))
        return 0.0f;
    if (torque > pitch_config.torque_limit)
        torque = pitch_config.torque_limit;
    if (torque < -pitch_config.torque_limit)
        torque = -pitch_config.torque_limit;
    pitch_last_torque = torque; // 只保存有限且已限制到允许范围的成功输出。
    return torque;
}

void GimbalPitchStop(void)
{
    pitch_enabled = 0u;
    pitch_has_sample = 0u;
    pitch_last_calc_ms = 0u;
    pitch_last_torque = 0.0f;
    GimbalSmcReset(&pitch_smc_state);
    if (!pitch_prepared)
        return;
    (void)PIDReset(&pitch_angle_pid);
    (void)PIDReset(&pitch_speed_pid);
}
