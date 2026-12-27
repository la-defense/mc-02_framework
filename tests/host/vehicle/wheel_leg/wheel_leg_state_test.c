/** @file wheel_leg_state_test.c
 * @brief 用手算、同速旋转、跨 ±π 和时间边界核对状态解算。只使用合成输入。
 */
#include "wheel_leg_state.h"
#include "../../test_check.h"
#include <float.h>
#include <math.h>
#include <stddef.h>

static const double pi = 3.14159265358979323846;

static void Near(double actual, double expected)
{
    TEST_CHECK(isfinite(actual) && fabs(actual - expected) < 1e-12);
}

static void CheckCleared(const WheelLegState_t *s)
{
    TEST_CHECK(s->length_m == 0 && s->swing_rad == 0);
    TEST_CHECK(s->length_rate_m_s == 0 && s->swing_rate_rad_s == 0);
}

static void CheckHand(const WheelLegState_t *s)
{
    // 大腿向下、小腿向前；两段角速度 +2、−1 rad/s，轮心速度为 (+0.42,−0.25) m/s。
    const double length = sqrt(0.21*0.21 + 0.25*0.25);
    Near(s->length_m, length);
    Near(s->swing_rad, atan2(0.25, 0.21));
    Near(s->length_rate_m_s, 0.1575 / length);
    Near(s->swing_rate_rad_s, 0.0257 / (length*length));
}

static void TestRates(void)
{
    WheelLegState_t s;
    WheelLegAngles_t q = {0, pi/2};
    WheelLegAngleRates_t w = {2, -1};
    TEST_CHECK(WheelLegStateFromAngles(&q, &w, &s) == WHEEL_LEG_STATE_OK);
    CheckHand(&s);
    w = (WheelLegAngleRates_t){0, 0};
    TEST_CHECK(WheelLegStateFromAngles(&q, &w, &s) == WHEEL_LEG_STATE_OK);
    Near(s.length_rate_m_s, 0);
    Near(s.swing_rate_rad_s, 0);

    // 整腿一起转动时，腿长不变。跨过角度显示边界也不能出现伪速度。
    const double pivot = pi - atan2(0.25, 0.21);
    w = (WheelLegAngleRates_t){1.5, 1.5};
    for (int direction = -1; direction <= 1; direction += 2)
    {
        q.alpha_rad = pivot + direction * 1e-5;
        q.beta_rad = q.alpha_rad + pi/2;
        TEST_CHECK(WheelLegStateFromAngles(&q, &w, &s) == WHEEL_LEG_STATE_OK);
        TEST_CHECK(direction * s.swing_rad < -3.14);
        Near(s.length_rate_m_s, 0);
        Near(s.swing_rate_rad_s, 1.5);
    }
    // 反向等速并不意味着摆角速度为零，两段杆长不同。
    q = (WheelLegAngles_t){0, pi/2};
    w = (WheelLegAngleRates_t){-1, 1};
    TEST_CHECK(WheelLegStateFromAngles(&q, &w, &s) == WHEEL_LEG_STATE_OK);
    TEST_CHECK(s.length_rate_m_s < 0 && s.swing_rate_rad_s > 0);
}

static void TestInvalidMotion(void)
{
    WheelLegAngles_t q = {0, pi/2};
    WheelLegAngleRates_t w = {0, 1};
    WheelLegState_t s = {1, 2, 3, 4};
    TEST_CHECK(WheelLegStateFromAngles(&q, &w, NULL) == WHEEL_LEG_STATE_ARGUMENT);
    TEST_CHECK(WheelLegStateFromAngles(NULL, &w, &s) == WHEEL_LEG_STATE_ARGUMENT);
    CheckCleared(&s);
    TEST_CHECK(WheelLegStateFromAngles(&q, NULL, &s) == WHEEL_LEG_STATE_ARGUMENT);
    const double bad[] = {NAN, INFINITY, -INFINITY};
    for (size_t i = 0; i < sizeof(bad)/sizeof(bad[0]); ++i)
    {
        const WheelLegAngles_t malformed = {bad[i], 0};
        const WheelLegAngleRates_t invalid = {1, bad[i]};
        TEST_CHECK(WheelLegStateFromAngles(&malformed, &w, &s) == WHEEL_LEG_STATE_ARGUMENT);
        s = (WheelLegState_t){1, 2, 3, 4};
        TEST_CHECK(WheelLegStateFromAngles(&q, &invalid, &s) == WHEEL_LEG_STATE_ARGUMENT);
        CheckCleared(&s);
    }
    const double collinear[] = {0, pi, 1e-7, -pi + 1e-7};
    for (size_t i = 0; i < sizeof(collinear)/sizeof(collinear[0]); ++i)
    {
        q.beta_rad = collinear[i];
        s = (WheelLegState_t){1, 2, 3, 4};
        TEST_CHECK(WheelLegStateFromAngles(&q, &w, &s) == WHEEL_LEG_STATE_SINGULAR);
        CheckCleared(&s);
    }
    q.beta_rad = pi - 0.01;
    w.beta_rate_rad_s = DBL_MAX; // 输入有限，但折叠时摆角速度可能溢出。
    TEST_CHECK(WheelLegStateFromAngles(&q, &w, &s) == WHEEL_LEG_STATE_ARGUMENT);
    CheckCleared(&s);
}

static void Reject(const WheelLegHipSample_t *a, const WheelLegHipSample_t *b,
                   const WheelLegSampleWindow_t *win, WheelLegStateStatus_t expected)
{
    WheelLegState_t out = {1, 2, 3, 4};
    TEST_CHECK(WheelLegStateFromFeedback(a, b, win, &out) == expected);
    CheckCleared(&out);
}

static void TestFeedback(void)
{
    // 人工构造的时间窗，不是实车超时配置。两个时间跨过 32 位回绕点。
    const uint64_t now = UINT64_C(4294968246);
    WheelLegSampleWindow_t win = {now, 1000, 100};
    WheelLegHipSample_t lf = {{1, -1, -1-pi/2, -1}, 1, now-900};
    WheelLegHipSample_t lb = {{4, -1, 0.5, 0.5}, -2, now-1000};
    WheelLegHipSample_t rf = {{2, 1, 2+pi/2, 2}, -1, now-900};
    WheelLegHipSample_t rb = {{3, 1, 1, 1}, 2, now-1000};
    WheelLegState_t s;
    TEST_CHECK(WheelLegStateFromFeedback(&lf, &lb, &win, &s) == WHEEL_LEG_STATE_OK);
    CheckHand(&s);
    TEST_CHECK(WheelLegStateFromFeedback(&rb, &rf, &win, &s) == WHEEL_LEG_STATE_OK);
    CheckHand(&s);
    TEST_CHECK(WheelLegStateFromFeedback(&rf, &rb, &win, &s) == WHEEL_LEG_STATE_OK);
    CheckHand(&s);
    TEST_CHECK(WheelLegStateFromFeedback(&lf, &lb, &win, NULL) == WHEEL_LEG_STATE_ARGUMENT);
    Reject(NULL, &lf, &win, WHEEL_LEG_STATE_ARGUMENT);
    Reject(&lb, NULL, &win, WHEEL_LEG_STATE_ARGUMENT);
    Reject(&lb, &lf, NULL, WHEEL_LEG_STATE_ARGUMENT);
    Reject(&rf, &lb, &win, WHEEL_LEG_STATE_ARGUMENT);
    Reject(&lf, &lf, &win, WHEEL_LEG_STATE_ARGUMENT);

    WheelLegHipSample_t bad = rb;
    bad.position.sign = 0;
    Reject(&rf, &bad, &win, WHEEL_LEG_STATE_ARGUMENT);
    bad = rb;
    bad.position.p0_rad = 12.51;
    Reject(&bad, &rf, &win, WHEEL_LEG_STATE_ARGUMENT);
    bad = rb;
    bad.position.position_rad = bad.position.p0_rad + pi/2;
    Reject(&bad, &rf, &win, WHEEL_LEG_STATE_SINGULAR);
    bad = rb;
    const double bad_rate[] = {NAN, INFINITY, -45.001, 45.001};
    for (size_t i = 0; i < sizeof(bad_rate)/sizeof(bad_rate[0]); ++i)
    {
        bad.velocity_rad_s = bad_rate[i];
        Reject(&rf, &bad, &win, WHEEL_LEG_STATE_ARGUMENT);
    }
    rb.velocity_rad_s = -45;
    rf.velocity_rad_s = 45;
    TEST_CHECK(WheelLegStateFromFeedback(&rb, &rf, &win, &s) == WHEEL_LEG_STATE_OK);

    bad = rb;
    bad.sample_us = 0;
    Reject(&bad, &rf, &win, WHEEL_LEG_STATE_ARGUMENT);
    bad.sample_us = now+1;
    Reject(&rf, &bad, &win, WHEEL_LEG_STATE_FUTURE);
    bad.sample_us = now-1001;
    Reject(&bad, &rf, &win, WHEEL_LEG_STATE_STALE);
    win.max_skew_us = 99;
    Reject(&rb, &rf, &win, WHEEL_LEG_STATE_SKEW);
    Reject(&rf, &rb, &win, WHEEL_LEG_STATE_SKEW);
    win.max_skew_us = 1001;
    Reject(&lb, &lf, &win, WHEEL_LEG_STATE_ARGUMENT);
    win = (WheelLegSampleWindow_t){now, 0, 0};
    Reject(&lb, &lf, &win, WHEEL_LEG_STATE_ARGUMENT);
    win = (WheelLegSampleWindow_t){UINT64_MAX, 1, 0};
    lb.sample_us = lf.sample_us = UINT64_MAX;
    TEST_CHECK(WheelLegStateFromFeedback(&lb, &lf, &win, &s) == WHEEL_LEG_STATE_OK);
    CheckHand(&s);
    lf.sample_us--;
    Reject(&lf, &lb, &win, WHEEL_LEG_STATE_SKEW);
}

int main(void)
{
    TestRates();
    TestInvalidMotion();
    TestFeedback();
    return 0;
}
