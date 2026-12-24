/** @file wheel_leg_kinematics.c
 * @brief 用两段绝对杆角解算 Infantry 的轮心。几何与 Python 对照程序使用同一组 CAD 轴距。
 */
#include "wheel_leg_kinematics.h"
#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>

// 不能让编译器假定所有输入都有限，否则 NaN 和无穷值可能绕过检查。
#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Wheel leg kinematics requires finite-value checks"
#endif

static const double thigh_m = 0.210;  // 髋轴 H 到膝轴 K。
static const double shank_m = 0.250;  // 膝轴 K 到轮轴 W。
static const double turn_rad = 6.28318530717958647693;
// 与 Python 使用相同的双精度间隔。单精度会把 1 - 1e-12 直接舍入为 1。
static const double collinear_cos = 1.0 - 1e-12;

// 零位和反馈都必须是同一显示量程内的角，不以位置回绕来修补不合法数值。
static bool PositionValid(const WheelLegPosition_t *p)
{
    return p != NULL && (p->sign == 1 || p->sign == -1) &&
           isfinite(p->position_rad) && fabs(p->position_rad) <= 12.5 &&
           isfinite(p->p0_rad) && fabs(p->p0_rad) <= 12.5;
}

WheelLegKinematicsStatus_t WheelLegAnglesFromPositions(const WheelLegPosition_t *first,
    const WheelLegPosition_t *second, WheelLegAngles_t *angles)
{
    if (angles == NULL)
        return WHEEL_LEG_KIN_ARGUMENT;
    *angles = (WheelLegAngles_t){0}; // 任一路错误都不留下另一条杆的旧角度。
    if (!PositionValid(first) || !PositionValid(second))
        return WHEEL_LEG_KIN_ARGUMENT;

    const bool front_first = first->motor_id == 1 || first->motor_id == 2;
    const WheelLegPosition_t *front = front_first ? first : second; // 前侧带小腿。
    const WheelLegPosition_t *back = front_first ? second : first; // 后侧带大腿。
    const bool left = back->motor_id == 4 && front->motor_id == 1;
    const bool right = back->motor_id == 3 && front->motor_id == 2;
    if (!left && !right)
        return WHEEL_LEG_KIN_ARGUMENT; // 拒绝重复编号、跨侧和未知编号。

    angles->alpha_rad = back->sign * (back->position_rad - back->p0_rad);
    angles->beta_rad = front->sign * (front->position_rad - front->p0_rad);
    return WHEEL_LEG_KIN_OK;
}

WheelLegKinematicsStatus_t WheelLegForward(const WheelLegAngles_t *angles, WheelLegPose_t *pose)
{
    if (pose == NULL)
        return WHEEL_LEG_KIN_ARGUMENT;
    *pose = (WheelLegPose_t){0};
    if (angles == NULL || !isfinite(angles->alpha_rad) || !isfinite(angles->beta_rad))
        return WHEEL_LEG_KIN_ARGUMENT;
    const double delta = angles->beta_rad - angles->alpha_rad;
    if (!isfinite(delta))
        return WHEEL_LEG_KIN_ARGUMENT; // 两个极大且异号的有限数相减也可能溢出。

    const double hk_x = thigh_m * sin(angles->alpha_rad);  // 大腿向前的分量。
    const double hk_z = -thigh_m * cos(angles->alpha_rad); // 正下时 z 为负。
    const double kw_x = shank_m * sin(angles->beta_rad);  // 小腿本身的前向投影。
    const double kw_z = -shank_m * cos(angles->beta_rad);
    pose->x_m = hk_x + kw_x; // H→K 与 K→W 首尾相接。
    pose->z_m = hk_z + kw_z;
    pose->length_m = hypot(pose->x_m, pose->z_m);
    pose->swing_rad = atan2(pose->x_m, -pose->z_m); // 从正下量，不从水平轴量。

    if (fabs(cos(delta)) >= collinear_cos)
        return WHEEL_LEG_KIN_SINGULAR; // 伸直和反折都能算出轮心，但两列导数不再独立。

    // 每段投影 (x,z) 对自身绝对角求导就是 (-z,x)，不需要再算一次三角函数。
    pose->jacobian[0][0] = -hk_z;
    pose->jacobian[0][1] = -kw_z;
    pose->jacobian[1][0] = hk_x;
    pose->jacobian[1][1] = kw_x;
    return WHEEL_LEG_KIN_OK;
}

WheelLegKinematicsStatus_t WheelLegInverse(double x_m, double z_m, int branch, WheelLegAngles_t *angles)
{
    if (angles == NULL)
        return WHEEL_LEG_KIN_ARGUMENT;
    *angles = (WheelLegAngles_t){0};
    if (!isfinite(x_m) || !isfinite(z_m) || (branch != 1 && branch != -1))
        return WHEEL_LEG_KIN_ARGUMENT;

    const double length = hypot(x_m, z_m);
    // 十进制的 0.04、0.46 与轴距加减的末位可能不同。留出舍入余量，让边界交给下面的共线检查。
    const double slack = 8.0 * DBL_EPSILON * (thigh_m + shank_m);
    if (length < fabs(thigh_m - shank_m) - slack || length > thigh_m + shank_m + slack)
        return WHEEL_LEG_KIN_UNREACHABLE;
    const double cosine = (length*length - thigh_m*thigh_m - shank_m*shank_m)
                          / (2.0 * thigh_m * shank_m); // 由腿长求 cos(β−α)。
    if (fabs(cosine) >= collinear_cos)
        return WHEEL_LEG_KIN_SINGULAR; // 不把接近共线的解强行压到 acos 的端点。

    const double delta = branch * acos(cosine); // 同一个轮心有两个几何解。
    const double swing = atan2(x_m, -z_m);
    // 以大腿为临时零方向，反求虚拟腿相对大腿转过的角度。
    const double offset = atan2(shank_m * sin(delta), thigh_m + shank_m * cosine);
    const double alpha = swing - offset;
    angles->alpha_rad = remainder(alpha, turn_rad); // 只在输出方向时折回 ±π。
    angles->beta_rad = remainder(alpha + delta, turn_rad);
    return WHEEL_LEG_KIN_OK;
}
