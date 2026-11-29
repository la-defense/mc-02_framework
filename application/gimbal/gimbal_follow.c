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

    float step = max_rate_dps * dt_s;
    if (step > magnitude)
        step = magnitude;
    return current_deg + (error > 0.0f ? step : -step);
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
