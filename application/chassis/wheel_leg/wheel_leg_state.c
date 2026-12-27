/** @file wheel_leg_state.c
 * @brief 从单腿瞬时运动求腿长、摆角及其变化速度，不做相邻采样差分。
 */
#include "wheel_leg_state.h"
#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>

#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Wheel leg state requires finite-value checks"
#endif

// 四髋反馈表的 VMAX。只约束已解码的电机速度，不限制按几何换算出的整腿摆速。
static const double feedback_vmax_rad_s = 45.0;

WheelLegStateStatus_t WheelLegStateFromAngles(const WheelLegAngles_t *angles,
    const WheelLegAngleRates_t *rates, WheelLegState_t *state)
{
    if (state == NULL)
        return WHEEL_LEG_STATE_ARGUMENT;
    *state = (WheelLegState_t){0}; // 不让上次成功的结果留在失败样本里。
    if (rates == NULL || !isfinite(rates->alpha_rate_rad_s) || !isfinite(rates->beta_rate_rad_s))
        return WHEEL_LEG_STATE_ARGUMENT;

    WheelLegPose_t pose;
    const WheelLegKinematicsStatus_t rc = WheelLegForward(angles, &pose); // 正解同时给出两列导数。
    if (rc == WHEEL_LEG_KIN_SINGULAR)
        return WHEEL_LEG_STATE_SINGULAR; // 共线时正解将雅可比清零，不可据此推断速度为零。
    if (rc != WHEEL_LEG_KIN_OK || !(pose.length_m > 0.0))
        return WHEEL_LEG_STATE_ARGUMENT;

    const double wa = rates->alpha_rate_rad_s;
    const double wb = rates->beta_rate_rad_s;
    const double vx = pose.jacobian[0][0] * wa + pose.jacobian[0][1] * wb; // 轮心向前速度。
    const double vz = pose.jacobian[1][0] * wa + pose.jacobian[1][1] * wb; // 轮心向上速度。
    const double ux = pose.x_m / pose.length_m; // 沿髋轴指向轮心的单位向量。
    const double uz = pose.z_m / pose.length_m;
    const double radial = ux * vx + uz * vz;     // 径向投影，伸长为正。
    const double tangent = -uz * vx + ux * vz;  // 正下时，向前的速度对应正摆速。
    if (!isfinite(radial) || !isfinite(tangent) || fabs(tangent) > DBL_MAX * pose.length_m)
        return WHEEL_LEG_STATE_ARGUMENT; // 极大的有限输入也可能使除法结果溢出。

    const double swing_rate = tangent / pose.length_m; // 切向线速度除以半径，跨 ±π 时仍连续。
    if (!isfinite(swing_rate))
        return WHEEL_LEG_STATE_ARGUMENT;
    *state = (WheelLegState_t){pose.length_m, pose.swing_rad, radial, swing_rate};
    return WHEEL_LEG_STATE_OK;
}

static bool SampleValid(const WheelLegHipSample_t *sample)
{
    return sample != NULL && sample->sample_us != 0 && isfinite(sample->velocity_rad_s) &&
           fabs(sample->velocity_rad_s) <= feedback_vmax_rad_s;
}

WheelLegStateStatus_t WheelLegStateFromFeedback(const WheelLegHipSample_t *first,
    const WheelLegHipSample_t *second, const WheelLegSampleWindow_t *window, WheelLegState_t *state)
{
    if (state == NULL)
        return WHEEL_LEG_STATE_ARGUMENT;
    *state = (WheelLegState_t){0};
    if (!SampleValid(first) || !SampleValid(second) || window == NULL || window->now_us == 0 ||
        window->max_age_us == 0 || window->max_skew_us > window->max_age_us)
        return WHEEL_LEG_STATE_ARGUMENT;

    WheelLegAngles_t angles;
    if (WheelLegAnglesFromPositions(&first->position, &second->position, &angles) != WHEEL_LEG_KIN_OK)
        return WHEEL_LEG_STATE_ARGUMENT; // 复用正解入口的编号配对、符号和位置量程检查。

    const uint64_t t1 = first->sample_us;
    const uint64_t t2 = second->sample_us;
    const uint64_t newer = t1 > t2 ? t1 : t2;
    const uint64_t older = t1 > t2 ? t2 : t1;
    if (newer > window->now_us)
        return WHEEL_LEG_STATE_FUTURE; // 做无符号减法前排除来自未来的时间戳。
    if (window->now_us - older > window->max_age_us)
        return WHEEL_LEG_STATE_STALE; // 只看较新一路会漏掉另一台停更。
    if (newer - older > window->max_skew_us)
        return WHEEL_LEG_STATE_SKEW; // 两路各自够新，也可能相差过久。

    const bool back_first = first->position.motor_id == 3 || first->position.motor_id == 4;
    const WheelLegHipSample_t *back = back_first ? first : second; // 后侧带大腿。
    const WheelLegHipSample_t *front = back_first ? second : first; // 前侧带小腿。
    const WheelLegAngleRates_t rates = {
        back->position.sign * back->velocity_rad_s,   // 正下参考是常数，求速度只乘方向。
        front->position.sign * front->velocity_rad_s  // 小腿已是绝对角速度，不再加大腿速度。
    };
    return WheelLegStateFromAngles(&angles, &rates, state);
}
