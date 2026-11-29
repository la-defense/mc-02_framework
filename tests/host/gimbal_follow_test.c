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
    puts("gimbal follow checks passed");
    return 0;
}
