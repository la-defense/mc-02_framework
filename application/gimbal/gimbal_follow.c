/** @file gimbal_follow.c
 * @brief 双 yaw 追中的纯计算；不读写电机和 IMU。
 */
#include "gimbal_follow.h"

#include <math.h>
#include <stddef.h>

static uint8_t FollowInputsValid(float current_deg, float command_deg, float dt_s,
    float max_rate_dps, float start_deadband_deg, float stop_deadband_deg)
{
    return isfinite(current_deg) && isfinite(command_deg) && isfinite(dt_s) && dt_s > 0.0f &&
           isfinite(max_rate_dps) && max_rate_dps > 0.0f &&
           isfinite(start_deadband_deg) && start_deadband_deg >= 0.0f &&
           isfinite(stop_deadband_deg) && stop_deadband_deg >= 0.0f &&
           stop_deadband_deg <= start_deadband_deg;
}

float GimbalFollowBigStep(GimbalFollowState_t *state, float current_deg, float command_deg,
    float dt_s, float max_rate_dps, float start_deadband_deg, float stop_deadband_deg)
{
    if (state == NULL || !FollowInputsValid(current_deg, command_deg, dt_s, max_rate_dps,
                                            start_deadband_deg, stop_deadband_deg))
        return current_deg;

    const float error = command_deg - current_deg;
    const float magnitude = fabsf(error);
    if (state->active == 0u)
    {
        if (magnitude <= start_deadband_deg)
            return current_deg; // 死区内不追。
        state->active = 1u;
    }
    if (magnitude <= stop_deadband_deg)
    {
        state->active = 0u; // 进入停止门限后回到死区。
        return current_deg;
    }

    // 距停止门限越近，追中速度越小；0.25秒的收敛时间避免起停时突然全速。
    const float remaining = magnitude - stop_deadband_deg;
    float rate_dps = remaining / 0.25f; // 每秒消除四倍剩余角差。
    if (rate_dps > max_rate_dps)
        rate_dps = max_rate_dps; // 大角差时仍允许达到人工命令对应的最大速度。
    float step = rate_dps * dt_s;
    if (step > remaining)
        step = remaining; // 一拍最多到停止门限，避免跨过边界再反向追赶。
    const float target_deg = current_deg + (error > 0.0f ? step : -step); // 保留原转动方向。
    if (target_deg == current_deg)
        state->active = 0u; // 剩余步长已小到无法表达时结束追中，恢复启动与停止门限之间的回差。
    return target_deg;
}

float GimbalFollowSmallTarget(float command_deg, float big_deg,
    float min_rel_deg, float max_rel_deg)
{
    if (!isfinite(command_deg) || !isfinite(big_deg) ||
        !isfinite(min_rel_deg) || !isfinite(max_rel_deg) || min_rel_deg > max_rel_deg)
        return 0.0f;
    float relative = command_deg - big_deg;
    if (relative < min_rel_deg)
        relative = min_rel_deg;
    if (relative > max_rel_deg)
        relative = max_rel_deg;
    return relative;
}

float GimbalManualRateStep(float current_dps, float requested_dps, float max_accel_dps2, float dt_s)
{
    if (!isfinite(current_dps) || !isfinite(requested_dps) || !isfinite(max_accel_dps2) ||
        max_accel_dps2 <= 0.0f || !isfinite(dt_s) || dt_s <= 0.0f)
        return 0.0f; // 时间或配置不合法时不继续积分目标角。
    const float step = max_accel_dps2 * dt_s; // 这一拍允许的速度变化。
    const float difference = requested_dps - current_dps; // 正负号给出加速或减速方向。
    if (difference > step)
        return current_dps + step; // 大幅加速分散到后续多拍。
    if (difference < -step)
        return current_dps - step; // 回中和反向也按相同变化率减速。
    return requested_dps; // 已接近要求时直接到达，避免来回越过目标速度。
}
