/** @file gimbal_follow_test.c */
#include "gimbal_follow.h"
#include <math.h>
#include <stdio.h>

#define CHECK(c) do { if (!(c)) { fprintf(stderr, "line %d: %s\n", __LINE__, #c); return 1; } } while (0)

int main(void)
{
    GimbalFollowState_t state = {0};
    /* 死区内不动。 */
    CHECK(GimbalFollowBigStep(&state, 0.0f, 10.0f, 0.1f, 30.0f, 15.0f, 10.0f) == 0.0f);
    /* 超过 15° 启动，10 Hz 下每步最多 3°。 */
    float target = GimbalFollowBigStep(&state, 0.0f, 30.0f, 0.1f, 30.0f, 15.0f, 10.0f);
    CHECK(fabsf(target - 3.0f) < 1e-5f && state.active == 1u);
    /* 进入 10° 内停止并清状态。 */
    target = GimbalFollowBigStep(&state, 9.0f, 0.0f, 0.1f, 30.0f, 15.0f, 10.0f);
    CHECK(target == 9.0f && state.active == 0u);
    /* 小 yaw 相对目标按总角减大 yaw 并钳位。 */
    CHECK(fabsf(GimbalFollowSmallTarget(30.0f, 0.0f, -90.0f, 90.0f) - 30.0f) < 1e-5f);
    CHECK(GimbalFollowSmallTarget(120.0f, 0.0f, -90.0f, 90.0f) == 90.0f);
    CHECK(GimbalFollowSmallTarget(-120.0f, 0.0f, -90.0f, 90.0f) == -90.0f);
    /* 大 yaw 已跟上时小 yaw 回中。 */
    CHECK(fabsf(GimbalFollowSmallTarget(30.0f, 30.0f, -90.0f, 90.0f)) < 1e-5f);
    /* 非法输入保持原值。 */
    CHECK(GimbalFollowBigStep(&state, 5.0f, NAN, 0.1f, 30.0f, 15.0f, 10.0f) == 5.0f);
    /* 提速后刚进入追中时仍从低速起步，避免一次切到120度/秒。 */
    state = (GimbalFollowState_t){0};
    target = GimbalFollowBigStep(&state, 0.0f, 15.1f, 0.01f, 120.0f, 15.0f, 10.0f);
    CHECK(target > 0.0f && target < 0.25f);
    /* 接近停止门限时减速，防止小yaw反复补偿大yaw的急停。 */
    target = GimbalFollowBigStep(&state, 0.0f, 10.1f, 0.01f, 120.0f, 15.0f, 10.0f);
    CHECK(target > 0.0f && target < 0.01f);
    /* 持续120度/秒输入不应长期把小yaw推到90度边界。 */
    state = (GimbalFollowState_t){0};
    target = 0.0f;
    for (unsigned tick = 1u; tick <= 10000u; ++tick)
    {
        const float command = (float)tick * 0.12f;
        const float next = GimbalFollowBigStep(&state, target, command, 0.001f, 120.0f, 15.0f, 10.0f);
        CHECK(next >= target && next - target <= 0.1201f);
        CHECK(command - next < 45.0f);
        target = next;
    }
    /* 平滑减速后必须真正退出追中，保留15/10度回差。 */
    for (unsigned tick = 0u; tick < 4000u; ++tick)
        target = GimbalFollowBigStep(&state, target, 1200.0f, 0.001f, 120.0f, 15.0f, 10.0f);
    CHECK(state.active == 0u && fabsf(1200.0f - target) <= 10.02f);
    /* 人工目标起停及换向保持加速度上限，同时仍可达到新的满幅速度。 */
    float rate = 0.0f;
    for (unsigned tick = 0u; tick < 1000u; ++tick)
    {
        const float next = GimbalManualRateStep(rate, 45.0f, 180.0f, 0.001f);
        CHECK(next >= rate && next - rate <= 0.1801f);
        rate = next;
    }
    CHECK(fabsf(rate - 45.0f) < 1e-5f);
    const float first_reverse = GimbalManualRateStep(rate, -45.0f, 180.0f, 0.001f);
    CHECK(first_reverse > 44.8f); // 换向时不能瞬间从+45跳成−45。
    for (unsigned tick = 0u; tick < 1000u; ++tick)
        rate = GimbalManualRateStep(rate, -45.0f, 180.0f, 0.001f);
    CHECK(fabsf(rate + 45.0f) < 1e-5f);
    CHECK(GimbalManualRateStep(rate, 0.0f, 180.0f, NAN) == 0.0f);
    puts("gimbal follow checks passed");
    return 0;
}
