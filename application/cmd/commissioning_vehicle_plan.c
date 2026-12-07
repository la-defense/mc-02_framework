/** @file commissioning_vehicle_plan.c
 * @brief 整车摇杆目标、底盘跟随及两轴速度变化计算；全部输入由调用方提供。
 */
#include "commissioning_vehicle_plan.h"
#include "gimbal_follow.h"
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#define VEHICLE_DEG_TO_RAD 0.017453292519943295f

static float Bound(float value, float low, float high)
{
    return fminf(fmaxf(value, low), high);
}

uint8_t VehicleManualConfigValid(const VehicleManualConfig_s *c)
{
    return c != NULL && isfinite(c->gimbal.yaw_rate_dps) && c->gimbal.yaw_rate_dps > 0.0f &&
        isfinite(c->gimbal.pitch_rate_dps) && c->gimbal.pitch_rate_dps > 0.0f &&
        isfinite(c->gimbal.pitch_accel_dps2) && c->gimbal.pitch_accel_dps2 > 0.0f &&
        c->gimbal.stick_deadband >= 0 && c->gimbal.stick_deadband < 660 &&
        c->gimbal.max_dt_ms > 0u && c->gimbal.max_dt_ms <= 100u &&
        isfinite(c->pitch_min_deg) && isfinite(c->pitch_max_deg) &&
        c->pitch_min_deg >= -90.0f && c->pitch_max_deg <= 90.0f && c->pitch_min_deg < c->pitch_max_deg &&
        isfinite(c->big_center_deg) && c->big_center_deg >= 0.0f && c->big_center_deg < 360.0f &&
        (c->big_sign == 1 || c->big_sign == -1) &&
        isfinite(c->linear_accel_m_s2) && c->linear_accel_m_s2 > 0.0f &&
        isfinite(c->angular_accel_rad_s2) && c->angular_accel_rad_s2 > 0.0f &&
        isfinite(c->follow_kp) && c->follow_kp > 0.0f &&
        isfinite(c->follow_max_dps) && c->follow_max_dps > 0.0f &&
        isfinite(c->follow_deadband_deg) && c->follow_deadband_deg >= 0.0f &&
        isfinite(c->yaw_slow_deg) && isfinite(c->yaw_stop_deg) &&
        c->follow_deadband_deg < c->yaw_slow_deg && c->yaw_slow_deg < c->yaw_stop_deg && c->yaw_stop_deg < 180.0f;
}

static uint8_t OutputFinite(const VehicleManualOutput_s *o)
{
    return isfinite(o->vx_m_s) && isfinite(o->vy_m_s) && isfinite(o->wz_rad_s) &&
        isfinite(o->yaw_deg) && isfinite(o->pitch_deg);
}

uint8_t VehicleManualPlanStep(VehicleManualState_s *state, const VehicleManualConfig_s *c,
    const VehicleManualInput_s *in, VehicleManualOutput_s *out)
{
    if (state == NULL || out == NULL || in == NULL || !VehicleManualConfigValid(c) ||
        !isfinite(in->vx_m_s) || !isfinite(in->vy_m_s) || !isfinite(in->yaw_deg) ||
        !isfinite(in->pitch_deg) || !isfinite(in->big_raw_deg) || in->big_raw_deg < 0.0f ||
        in->big_raw_deg >= 360.0f || in->yaw_stick < -660 || in->yaw_stick > 660 ||
        in->pitch_stick < -660 || in->pitch_stick > 660 ||
        (unsigned)in->mode>VEHICLE_PLAN_GIMBAL_ONLY || !isfinite(in->requested_wz_rad_s) ||
        fabsf(in->requested_wz_rad_s)>10.0f || !isfinite(in->heading_relative_deg) ||
        in->hold_pitch_at_center > 1u)
        return 0u; // 不让非法输入留下半拍规划结果。
    VehicleManualState_s next = *state; // 成功后才提交本拍状态。
    if (!next.ready || next.generation != in->generation)
    {
        next = (VehicleManualState_s){.ready = 1u, .last_ms = in->now_ms, .generation = in->generation};
        next.output.yaw_deg = in->yaw_deg; // 使能时先保持当前朝向。
        next.pitch_centering = in->hold_pitch_at_center;
        next.output.pitch_deg = in->hold_pitch_at_center ? 0.0f : Bound(in->pitch_deg, c->pitch_min_deg, c->pitch_max_deg);
        // 首次使能从下止点回中时，不能预存 -35° 的旧目标，供斜坡结束后突然执行。
    }
    else
    {
        const uint32_t elapsed = in->now_ms - next.last_ms; // 正常毫秒回绕仍得到真实间隔。
        if (elapsed > c->gimbal.max_dt_ms || !OutputFinite(&next.output) || !isfinite(next.pitch_rate_dps))
            return 0u; // 长时间停顿后由调用方撤销目标，不能跳过等待继续积分。
        const float dt = (float)elapsed * 0.001f;
        const float relative = c->big_sign * remainderf(in->big_raw_deg - c->big_center_deg, 360.0f);
        const float magnitude = fabsf(relative); // 单圈跨界后仍按相对车头的最短角差跟随。
        const float follow_error = fmaxf(magnitude - c->follow_deadband_deg, 0.0f);
        const float follow_dps = fminf(c->follow_kp * follow_error, c->follow_max_dps);
        const float requested_wz = in->mode==VEHICLE_PLAN_FOLLOW ?
            copysignf(follow_dps * VEHICLE_DEG_TO_RAD, relative) :
            in->mode==VEHICLE_PLAN_GIMBAL_ONLY ? 0.0f : in->requested_wz_rad_s; // 独立云台不等底盘追随。
        const float angular_step = c->angular_accel_rad_s2 * dt;
        next.output.wz_rad_s += Bound(requested_wz - next.output.wz_rad_s, -angular_step, angular_step);
        const float angle=in->mode==VEHICLE_PLAN_SPIN ? in->heading_relative_deg*VEHICLE_DEG_TO_RAD : 0.0f;
        const float vx=in->mode==VEHICLE_PLAN_GIMBAL_ONLY ? 0.0f :
            in->vx_m_s*cosf(angle)-in->vy_m_s*sinf(angle); // 独立云台档没有底盘平移目标。
        const float vy=in->mode==VEHICLE_PLAN_GIMBAL_ONLY ? 0.0f :
            in->vx_m_s*sinf(angle)+in->vy_m_s*cosf(angle); // 其他档仍按枪口方向换算。
        const float dx = vx - next.output.vx_m_s;
        const float dy = vy - next.output.vy_m_s;
        const float distance = hypotf(dx, dy); // 平移两个方向共用一个加速度上限。
        const float linear_step = c->linear_accel_m_s2 * dt;
        const float scale = distance > linear_step ? linear_step / distance : 1.0f;
        next.output.vx_m_s += dx * scale;
        next.output.vy_m_s += dy * scale;
        float yaw_rate = abs(in->yaw_stick) < c->gimbal.stick_deadband ? 0.0f :
            (float)in->yaw_stick / 660.0f * c->gimbal.yaw_rate_dps;
        if (in->mode==VEHICLE_PLAN_FOLLOW && yaw_rate * relative > 0.0f)
            yaw_rate *= Bound((c->yaw_stop_deg - magnitude) / (c->yaw_stop_deg - c->yaw_slow_deg), 0.0f, 1.0f);
            // 偏角过大时只减小继续向外的瞄准速度，向内回转仍立即放行。
        if (in->mode==VEHICLE_PLAN_CHASSIS) yaw_rate=0.0f; // 左水平已用于底盘自转，不再积累云台目标。
        next.output.yaw_deg += yaw_rate * dt;
        if (in->hold_pitch_at_center || next.pitch_centering)
        {
            next.output.pitch_deg = 0.0f; // 回中期间及完成的第一拍都保持中位，不累积摇杆输入。
            next.pitch_rate_dps = 0.0f;
            next.pitch_centering = in->hold_pitch_at_center;
        }
        else
        {
            const int16_t pitch_stick=abs(in->yaw_stick)>=300 &&
                abs(in->pitch_stick)*3<abs(in->yaw_stick) ? 0 : in->pitch_stick;
            // 水平杆占主导时，忽略小于其三分之一的竖直串扰；明确的斜向输入仍可抬头。
            const float pitch_rate = abs(pitch_stick) < c->gimbal.stick_deadband ? 0.0f :
                (float)pitch_stick / 660.0f * c->gimbal.pitch_rate_dps;
            if (elapsed != 0u)
                next.pitch_rate_dps = GimbalManualRateStep(next.pitch_rate_dps, pitch_rate, c->gimbal.pitch_accel_dps2, dt);
            const float pitch = next.output.pitch_deg + next.pitch_rate_dps * dt;
            next.output.pitch_deg = Bound(pitch, c->pitch_min_deg, c->pitch_max_deg);
            if (next.output.pitch_deg != pitch)
                next.pitch_rate_dps = 0.0f; // 到界后清除朝外的目标速度，反向无需先消耗它。
        }
        next.last_ms = in->now_ms;
    }
    if (!OutputFinite(&next.output)) return 0u; // 数值失败也不提交旧状态的副作用。
    *out = next.output;
    *state = next;
    return 1u;
}
