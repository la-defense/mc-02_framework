/** @file gimbal_pitch.c
 * @brief 用外部 IMU 的 pitch 角和角速度驱动达妙力矩，可选串级 PID 或边界层滑模。
 */
#include "gimbal_pitch.h"
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
#include "sentry_pitch_record.h"
#endif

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
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED) || defined(MC02_PROFILE_COMMISSIONING_VISION_GIMBAL)
#define GIMBAL_PITCH_TRACE_MOVE_RAD_S 0.02f
#define GIMBAL_PITCH_TRACE_SETTLE_MS 50u
#define GIMBAL_PITCH_TRACE_MOVE_MAX_MS 1000u
_Static_assert(sizeof(GimbalPitchTraceSample_s) == 32u, "pitch trace sample layout changed");
volatile GimbalPitchTrace_s gimbal_pitch_trace_diag
    __attribute__((section(".imu_trace.pitch"), aligned(32))); // DTCM 只写诊断区；不占控制任务的普通 RAM。
static uint8_t pitch_trace_motion_seen;
static uint32_t pitch_trace_motion_first_ms, pitch_trace_motion_last_ms;

static void PitchTraceFreeze(void)
{
    if (gimbal_pitch_trace_diag.magic != GIMBAL_PITCH_TRACE_MAGIC ||
        gimbal_pitch_trace_diag.state == 2u || gimbal_pitch_trace_diag.sample_count == 0u)
        return; // 没采到有效控制拍时不把空记录标成完成。
    gimbal_pitch_trace_diag.trigger_reason = 2u; // 失能或故障时保留最后 192 个计算拍。
    gimbal_pitch_trace_diag.state = 2u; // 最后写冻结标志，失能后可只读回收。
}

static void PitchTraceRecord(float angle_rad, float rate_rad_s, uint32_t sample_ms,
                             uint32_t now_ms, float smc_output_raw, float torque_raw)
{
    if (!pitch_config.smc_enabled || gimbal_pitch_trace_diag.magic != GIMBAL_PITCH_TRACE_MAGIC ||
        gimbal_pitch_trace_diag.state == 2u)
        return; // PID 路径不生成滑模记录；已经冻结的首段不会被后来使能覆盖。
    const uint32_t index = gimbal_pitch_trace_diag.write_index;
    volatile GimbalPitchTraceSample_s *row = &gimbal_pitch_trace_diag.sample[index];
    row->now_ms = now_ms;
    row->sample_ms = sample_ms;
    row->target_rad = pitch_target_rad;
    row->angle_rad = angle_rad;
    row->rate_rad_s = rate_rad_s;
    row->filtered_rate_rad_s = pitch_smc_state.speed;
    row->smc_output_raw = smc_output_raw;
    row->torque_raw = torque_raw;
    gimbal_pitch_trace_diag.write_index = (index + 1u) % GIMBAL_PITCH_TRACE_CAPACITY;
    if (gimbal_pitch_trace_diag.sample_count < GIMBAL_PITCH_TRACE_CAPACITY)
        ++gimbal_pitch_trace_diag.sample_count; // 环满后只覆盖最早的一拍，直到用户失能。
    if (fabsf(pitch_smc_state.target_rate) >= GIMBAL_PITCH_TRACE_MOVE_RAD_S)
    {
        if (!pitch_trace_motion_seen)
        {
            pitch_trace_motion_seen = 1u;
            pitch_trace_motion_first_ms = now_ms; // 第一次目标移动才开始计时，排除启动偏差。
        }
        pitch_trace_motion_last_ms = now_ms;
    }
    if (pitch_trace_motion_seen &&
        ((uint32_t)(now_ms - pitch_trace_motion_last_ms) >= GIMBAL_PITCH_TRACE_SETTLE_MS ||
         (uint32_t)(now_ms - pitch_trace_motion_first_ms) >= GIMBAL_PITCH_TRACE_MOVE_MAX_MS))
    {
        gimbal_pitch_trace_diag.trigger_index = index;
        gimbal_pitch_trace_diag.trigger_reason = 3u;
        gimbal_pitch_trace_diag.state = 2u; // 移动刚结束或持续太久时保留最近约 384 ms。
    }
}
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
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED) || defined(MC02_PROFILE_COMMISSIONING_VISION_GIMBAL)
    gimbal_pitch_trace_diag.magic = GIMBAL_PITCH_TRACE_MAGIC;
    gimbal_pitch_trace_diag.version = GIMBAL_PITCH_TRACE_VERSION;
    gimbal_pitch_trace_diag.capacity = GIMBAL_PITCH_TRACE_CAPACITY;
    gimbal_pitch_trace_diag.sample_count = 0u;
    gimbal_pitch_trace_diag.write_index = 0u;
    gimbal_pitch_trace_diag.state = 0u;
    gimbal_pitch_trace_diag.trigger_index = UINT32_MAX;
    gimbal_pitch_trace_diag.trigger_reason = 0u;
    gimbal_pitch_trace_diag.post_remaining = 0u;
    pitch_trace_motion_seen = 0u;
    pitch_trace_motion_first_ms = pitch_trace_motion_last_ms = 0u;
#endif
    if (!ConfigValid(config))
        return 0u;
    pitch_config = *config;
    // 0.1 比例短时平稳但跟随偏慢；0.2 经用户低幅移动确认可接受，其他项仍保留对照。
    pitch_smc_config = (GimbalSmcConfig_t){
        .lambda = 5.0f, .reach_gain = 5.0f, .switch_accel = 0.2f,
        .boundary_rate = 0.1f, .drive_gain = 0.2f,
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
    (void)GimbalPitchSetReferenceDeg(target_deg, 0u);
}

uint8_t GimbalPitchSetReferenceDeg(float target_deg, uint8_t sampled)
{
    if (!pitch_prepared || !isfinite(target_deg) || sampled > 1u)
        return 0u;
    if (target_deg < pitch_config.min_deg)
        target_deg = pitch_config.min_deg;
    if (target_deg > pitch_config.max_deg)
        target_deg = pitch_config.max_deg;
    pitch_target_rad = target_deg * GIMBAL_PITCH_DEG_TO_RAD;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    // 视觉保持时提高小偏差下的纠偏。不重置上拍输出，交还手动时仍从原来的参考限速。
    pitch_smc_config.lambda = sampled ? 8.0f : 5.0f;
    pitch_smc_config.reach_gain = sampled ? 8.0f : 5.0f;
#endif
    pitch_smc_config.sampled_target = sampled; // 和本拍角度配套；同毫秒的重复调用不推进滑模历史。
    return 1u;
}

void GimbalPitchSetEnabled(uint8_t enabled)
{
    if (!pitch_prepared)
        return;
    if (pitch_enabled == (enabled != 0u ? 1u : 0u))
        return; // 应用每拍报告使能；只有状态变化时才清除 PID 和首帧标记。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED) || defined(MC02_PROFILE_COMMISSIONING_VISION_GIMBAL)
    if (enabled == 0u)
        PitchTraceFreeze(); // 失能前保存最后一段，不清掉刚出现的抖动。
#endif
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
    return GimbalPitchUpdateTrajectory(pitch_rad, rate_rad_s, sample_ms, now_ms, NULL);
}

float GimbalPitchUpdateTrajectory(float pitch_rad, float rate_rad_s, uint32_t sample_ms,
    uint32_t now_ms, const GimbalSmcTrajectory_t *trajectory)
{
    if (!pitch_prepared || !pitch_enabled)
        return 0.0f;
    if (!isfinite(pitch_rad) || !isfinite(rate_rad_s) ||
        (uint32_t)(now_ms - sample_ms) > pitch_config.feedback_max_age_ms)
    {
        GimbalPitchStop();
        return 0.0f;
    }
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    // 这里的目标已经过控制器自身限位。不能用命令发布前的副本替代它。
    sentry_pitch_stage.goal_deg = pitch_target_rad / GIMBAL_PITCH_DEG_TO_RAD;
#endif
    if (!pitch_has_sample)
    {
        pitch_last_calc_ms = now_ms;
        pitch_has_sample = 1u;
        if (pitch_config.smc_enabled)
        {
            float ignored = 0.0f;
            if (!GimbalSmcUpdateTrajectory(&pitch_smc_state, &pitch_smc_config,
                    pitch_target_rad, pitch_rad, rate_rad_s, now_ms, trajectory, &ignored))
            {
                GimbalPitchStop();
                return 0.0f;
            }
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED) || defined(MC02_PROFILE_COMMISSIONING_VISION_GIMBAL)
            PitchTraceRecord(pitch_rad, rate_rad_s, sample_ms, now_ms, 0.0f, 0.0f);
#endif
        }
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
        sentry_pitch_stage.flags |= SP_INITIAL;
#endif
        return 0.0f; // 第一帧只建立计算基准，下一拍开始闭环。
    }
    const uint32_t elapsed_ms = now_ms - pitch_last_calc_ms;
    if (elapsed_ms == 0u)
    {
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL)
        if (pitch_last_torque != 0.0f && gimbal_pitch_same_ms_hold_diag < UINT32_MAX)
            ++gimbal_pitch_same_ms_hold_diag; // 区分真正保持非零力矩与启动首帧。
#endif
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
        sentry_pitch_stage.flags |= SP_HELD;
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
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
        GimbalSmcTrajectory_t limited;
        if (trajectory && pitch_smc_config.sampled_target)
        {
            // 负载过重时，配平和回正已占用大部分力矩。4° 内保留原轨迹，8° 起只取一成。
            // 比例不降至零，避免共享控制器把速度来源改回两次目标角的差分。
            const float error_deg = fabsf(pitch_rad - pitch_target_rad) / GIMBAL_PITCH_DEG_TO_RAD;
            const float fraction = fminf(1.0f, fmaxf(0.0f, (error_deg - 4.0f) / 4.0f));
            limited = *trajectory;
            limited.rate_gain *= 1.0f - 0.9f * fraction;
            limited.accel_gain *= 1.0f - 0.9f * fraction;
            trajectory = &limited;
        }
#endif
        if (!GimbalSmcUpdateTrajectory(&pitch_smc_state, &pitch_smc_config,
                pitch_target_rad, pitch_rad, rate_rad_s, now_ms, trajectory, &torque))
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

#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED) || defined(MC02_PROFILE_COMMISSIONING_VISION_GIMBAL)
    const float control_output = torque; // 诊断时区分滑模计算与后加的重力配平。
#endif
    torque += pitch_config.gravity_gain * sinf(pitch_rad) + pitch_config.gravity_offset;
    if (!isfinite(torque))
        return 0.0f;
    if (torque > pitch_config.torque_limit)
        torque = pitch_config.torque_limit;
    if (torque < -pitch_config.torque_limit)
        torque = -pitch_config.torque_limit;
    pitch_last_torque = torque; // 只保存有限且已限制到允许范围的成功输出。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    sentry_pitch_stage.flags |= SP_UPDATED;
#endif
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED) || defined(MC02_PROFILE_COMMISSIONING_VISION_GIMBAL)
    PitchTraceRecord(pitch_rad, rate_rad_s, sample_ms, now_ms, control_output, torque);
#endif
    return torque;
}

void GimbalPitchStop(void)
{
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED) || defined(MC02_PROFILE_COMMISSIONING_VISION_GIMBAL)
    PitchTraceFreeze(); // 故障停止同样留下已经取得的控制拍。
#endif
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
