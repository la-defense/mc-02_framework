/** @file gimbal_pitch.c
 * @brief 用外部 IMU 的 pitch 角和角速度驱动达妙 pitch 力矩，角度与速度串级闭环。
 */
#include "gimbal_pitch.h"

#include <math.h>
#include <stddef.h>

#define GIMBAL_PITCH_DEG_TO_RAD 0.017453292519943295f

static GimbalPitchConfig_s pitch_config;
static PIDInstance pitch_angle_pid;
static PIDInstance pitch_speed_pid;
static float pitch_target_rad;
volatile uint32_t pitch_dbg_stage;
volatile float pitch_dbg_rate_ref;
volatile float pitch_dbg_raw_torque;
static uint8_t pitch_enabled;
static uint8_t pitch_prepared;
static uint8_t pitch_has_sample;
static uint32_t pitch_last_calc_ms;

static uint8_t ConfigValid(const GimbalPitchConfig_s *config)
{
    return config != NULL && isfinite(config->min_deg) && isfinite(config->max_deg) &&
           config->min_deg < config->max_deg &&
           isfinite(config->torque_limit) && config->torque_limit > 0.0f &&
           isfinite(config->gravity_gain) && isfinite(config->gravity_offset) &&
           config->feedback_max_age_ms > 0u;
}

uint8_t GimbalPitchInit(const GimbalPitchConfig_s *config)
{
    pitch_prepared = 0u;
    pitch_enabled = 0u;
    pitch_has_sample = 0u;
    pitch_last_calc_ms = 0u;
    pitch_target_rad = 0.0f;
    if (!ConfigValid(config))
        return 0u;
    pitch_config = *config;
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
    (void)PIDReset(&pitch_angle_pid);
    (void)PIDReset(&pitch_speed_pid);
}

float GimbalPitchUpdate(float pitch_rad, float rate_rad_s, uint32_t sample_ms, uint32_t now_ms)
{
    pitch_dbg_stage = 1u;
    if (!pitch_prepared || !pitch_enabled)
        return 0.0f;
    pitch_dbg_stage = 2u;
    if (!isfinite(pitch_rad) || !isfinite(rate_rad_s) ||
        (uint32_t)(now_ms - sample_ms) > pitch_config.feedback_max_age_ms)
    {
        GimbalPitchStop();
        return 0.0f;
    }
    pitch_dbg_stage = 3u;
    if (!pitch_has_sample)
    {
        pitch_last_calc_ms = now_ms;
        pitch_has_sample = 1u;
        pitch_dbg_stage = 4u;
        return 0.0f; // 第一帧只建立计算基准，下一拍开始闭环。
    }
    const uint32_t elapsed_ms = now_ms - pitch_last_calc_ms;
    if (elapsed_ms == 0u || elapsed_ms > 50u)
    {
        pitch_last_calc_ms = now_ms;
        pitch_dbg_stage = 5u;
        return 0.0f; // 间隔异常时丢弃本帧并重新计时。
    }
    pitch_last_calc_ms = now_ms;
    const float dt_s = (float)elapsed_ms * 0.001f;

    float rate_ref = 0.0f;
    if (PIDCalculate(&pitch_angle_pid, pitch_rad, pitch_target_rad, dt_s, &rate_ref) != PID_OK)
        return 0.0f;
    pitch_dbg_rate_ref = rate_ref;
    pitch_dbg_stage = 6u;
    float torque = 0.0f;
    if (PIDCalculate(&pitch_speed_pid, rate_rad_s, rate_ref, dt_s, &torque) != PID_OK)
        return 0.0f;
    pitch_dbg_raw_torque = torque;
    pitch_dbg_stage = 7u;

    torque += pitch_config.gravity_gain * sinf(pitch_rad) + pitch_config.gravity_offset;
    if (!isfinite(torque))
        return 0.0f;
    if (torque > pitch_config.torque_limit)
        torque = pitch_config.torque_limit;
    if (torque < -pitch_config.torque_limit)
        torque = -pitch_config.torque_limit;
    return torque;
}

void GimbalPitchStop(void)
{
    pitch_enabled = 0u;
    pitch_has_sample = 0u;
    pitch_last_calc_ms = 0u;
    if (!pitch_prepared)
        return;
    (void)PIDReset(&pitch_angle_pid);
    (void)PIDReset(&pitch_speed_pid);
}
