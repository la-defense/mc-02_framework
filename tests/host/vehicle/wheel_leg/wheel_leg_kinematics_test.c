/** @file wheel_leg_kinematics_test.c
 * @brief 用独立手算和错误输入核对单腿几何。Release 下同样检查每个返回值，不连接硬件。
 */
#include "wheel_leg_kinematics.h"
#include "wheel_leg.h"
#include "../../test_check.h"
#include <float.h>
#include <math.h>
#include <stddef.h>

static const double pi = 3.14159265358979323846;

// 以下各式用 m 和 rad，手算值不取自待测实现。
static void Near(double actual, double expected)
{
    TEST_CHECK(isfinite(actual) && fabs(actual - expected) < 1e-12);
}

static void CheckEmptyAngles(WheelLegAngles_t q)
{
    TEST_CHECK(q.alpha_rad == 0.0 && q.beta_rad == 0.0);
}

static void CheckEmptyJacobian(const WheelLegPose_t *p)
{
    for (unsigned i = 0; i < 2; ++i)
        for (unsigned j = 0; j < 2; ++j)
            TEST_CHECK(p->jacobian[i][j] == 0.0);
}

static void TestMapping(void)
{
    // 这里只用人为指定的参考读数。左右电机方向相反，但杆角应相同。
    WheelLegPosition_t lb = {4, -1, -0.5 - pi/6, -0.5};
    WheelLegPosition_t lf = {1, -1, -1.0 + pi/6, -1.0};
    WheelLegPosition_t rb = {3,  1,  1.5 + pi/6,  1.5};
    WheelLegPosition_t rf = {2,  1,  2.0 - pi/6,  2.0};
    WheelLegAngles_t q;
    TEST_CHECK(WheelLegAnglesFromPositions(&lf, &lb, &q) == WHEEL_LEG_KIN_OK);
    Near(q.alpha_rad, pi/6);
    Near(q.beta_rad, -pi/6);
    TEST_CHECK(WheelLegAnglesFromPositions(&rb, &rf, &q) == WHEEL_LEG_KIN_OK);
    Near(q.alpha_rad, pi/6);
    Near(q.beta_rad, -pi/6);

    // 量程端点允许读取，原始连续角不能在这里被折回一圈。
    rb.position_rad = 12.5;
    rf.position_rad = -12.5;
    TEST_CHECK(WheelLegAnglesFromPositions(&rf, &rb, &q) == WHEEL_LEG_KIN_OK);
    Near(q.alpha_rad, 11.0);
    Near(q.beta_rad, -14.5);
    TEST_CHECK(WheelLegAnglesFromPositions(&lf, &rb, &q) == WHEEL_LEG_KIN_ARGUMENT);
    CheckEmptyAngles(q);
    TEST_CHECK(WheelLegAnglesFromPositions(&lf, &lf, &q) == WHEEL_LEG_KIN_ARGUMENT);
    TEST_CHECK(WheelLegAnglesFromPositions(NULL, &lf, &q) == WHEEL_LEG_KIN_ARGUMENT);
    TEST_CHECK(WheelLegAnglesFromPositions(&lb, NULL, &q) == WHEEL_LEG_KIN_ARGUMENT);
    TEST_CHECK(WheelLegAnglesFromPositions(&lb, &lf, NULL) == WHEEL_LEG_KIN_ARGUMENT);

    const WheelLegPosition_t invalid[] = {
        {0, 1, 0, 0}, {5, 1, 0, 0}, {4, 0, 0, 0}, {4, 2, 0, 0},
        {4, -1, NAN, 0}, {4, -1, 0, INFINITY}, {4, -1, -12.501, 0}, {4, -1, 0, 12.501}
    };
    for (size_t i = 0; i < sizeof(invalid)/sizeof(invalid[0]); ++i)
    {
        q = (WheelLegAngles_t){1, 2}; // 先放旧值，防止失败路径遗漏清零。
        TEST_CHECK(WheelLegAnglesFromPositions(&lf, &invalid[i], &q) == WHEEL_LEG_KIN_ARGUMENT);
        CheckEmptyAngles(q);
    }
}

static void TestIndependentAngles(void)
{
    const WheelLegAngles_t q = {pi/6, -pi/6};
    WheelLegPose_t p;
    TEST_CHECK(WheelLegForward(&q, &p) == WHEEL_LEG_KIN_OK);
    // 大腿前伸 105 mm，小腿后伸 125 mm，不能把小腿当成相对膝角。
    Near(p.x_m, -0.020);
    Near(p.z_m, -0.230 * sqrt(3.0));
    Near(p.length_m, sqrt(0.1591));
    Near(p.swing_rad, atan2(-0.020, 0.230 * sqrt(3.0)));
    Near(p.jacobian[0][0], 0.105 * sqrt(3.0));
    Near(p.jacobian[0][1], 0.125 * sqrt(3.0));
    Near(p.jacobian[1][0], 0.105);
    Near(p.jacobian[1][1], -0.125);
    for (int branch = -1; branch <= 1; branch += 2)
    {
        WheelLegAngles_t inv;
        TEST_CHECK(WheelLegInverse(0, -0.30, branch, &inv) == WHEEL_LEG_KIN_OK);
        TEST_CHECK(branch * sin(inv.beta_rad - inv.alpha_rad) > 0);
        TEST_CHECK(WheelLegForward(&inv, &p) == WHEEL_LEG_KIN_OK);
        Near(p.x_m, 0);
        Near(p.z_m, -0.30);
        inv.alpha_rad += 0.4; // 两杆同向转动，改变摆角而不改变腿长。
        inv.beta_rad += 0.4;
        TEST_CHECK(WheelLegForward(&inv, &p) == WHEEL_LEG_KIN_OK);
        Near(p.swing_rad, 0.4);
        Near(p.length_m, 0.30);
    }
}

static void TestRejection(void)
{
    WheelLegPose_t p;
    WheelLegAngles_t q = {0.0, 1.0};
    TEST_CHECK(WheelLegForward(&q, NULL) == WHEEL_LEG_KIN_ARGUMENT);
    TEST_CHECK(WheelLegForward(&q, &p) == WHEEL_LEG_KIN_OK);
    TEST_CHECK(WheelLegForward(NULL, &p) == WHEEL_LEG_KIN_ARGUMENT);
    TEST_CHECK(!p.x_m && !p.z_m && !p.length_m && !p.swing_rad);
    CheckEmptyJacobian(&p);
    TEST_CHECK(WheelLegInverse(0, -0.3, 1, NULL) == WHEEL_LEG_KIN_ARGUMENT);
    const double bad[] = {NAN, INFINITY, -INFINITY};
    for (unsigned i = 0; i < 3; ++i)
    {
        q = (WheelLegAngles_t){bad[i], 1.0};
        TEST_CHECK(WheelLegForward(&q, &p) == WHEEL_LEG_KIN_ARGUMENT);
        TEST_CHECK(!p.x_m && !p.z_m && !p.length_m && !p.swing_rad);
        CheckEmptyJacobian(&p);
        TEST_CHECK(WheelLegInverse(0.1, bad[i], 1, &q) == WHEEL_LEG_KIN_ARGUMENT);
        CheckEmptyAngles(q);
    }
    TEST_CHECK(WheelLegInverse(0, -0.30, 0, &q) == WHEEL_LEG_KIN_ARGUMENT);
    TEST_CHECK(WheelLegInverse(0, -0.30, 2, &q) == WHEEL_LEG_KIN_ARGUMENT);
    TEST_CHECK(WheelLegInverse(0, 0, 1, &q) == WHEEL_LEG_KIN_UNREACHABLE);
    TEST_CHECK(WheelLegInverse(DBL_MAX, DBL_MAX, 1, &q) == WHEEL_LEG_KIN_UNREACHABLE);
    TEST_CHECK(WheelLegInverse(0.461, 0, -1, &q) == WHEEL_LEG_KIN_UNREACHABLE);
    TEST_CHECK(WheelLegInverse(0, 0.039, -1, &q) == WHEEL_LEG_KIN_UNREACHABLE);
    // 用十进制轴距直接给边界点，不能只测从正解算出的坐标。
    TEST_CHECK(WheelLegInverse(0.04, 0, 1, &q) == WHEEL_LEG_KIN_SINGULAR);
    TEST_CHECK(WheelLegInverse(0, -0.46, -1, &q) == WHEEL_LEG_KIN_SINGULAR);
    TEST_CHECK(WheelLegInverse(0, -0.460000001, 1, &q) == WHEEL_LEG_KIN_UNREACHABLE);
    TEST_CHECK(WheelLegInverse(0, -0.039999999, 1, &q) == WHEEL_LEG_KIN_UNREACHABLE);
    CheckEmptyAngles(q);

    // 完全伸直和反折都不能选定分支。共线时只允许查看几何，不给可用的雅可比。
    for (int folded = 0; folded <= 1; ++folded)
    {
        q = (WheelLegAngles_t){0, 0.5};
        TEST_CHECK(WheelLegForward(&q, &p) == WHEEL_LEG_KIN_OK);
        q.beta_rad = folded ? pi : 0;
        TEST_CHECK(WheelLegForward(&q, &p) == WHEEL_LEG_KIN_SINGULAR);
        Near(p.length_m, folded ? 0.04 : 0.46);
        CheckEmptyJacobian(&p);
        q = (WheelLegAngles_t){1, 2};
        TEST_CHECK(WheelLegInverse(p.x_m, p.z_m, 1, &q) == WHEEL_LEG_KIN_SINGULAR);
        CheckEmptyAngles(q);
    }
}

int main(void)
{
    TestMapping();
    TestIndependentAngles();
    TestRejection();
    // 单腿位置计算不替代四轮速度分配；原车型入口要继续拒绝，并清掉所有轮速。
    const ChassisTwist_t cmd = {1, 2, 3};
    ChassisWheelSpeeds_t wheels = {{1, 2, 3, 4}};
    TEST_CHECK(WheelLegCalculate(&cmd, &wheels) == CHASSIS_KINEMATICS_UNSUPPORTED);
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i)
        TEST_CHECK(wheels.rad_s[i] == 0.0f);
    return 0;
}
