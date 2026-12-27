/** @file gimbal_smc_test.c
 * @brief 滑模数值回归：反馈噪声、目标阶跃／换向、真实dt、失效清零与重新开始。
 */
#include "gimbal_smc.h"
#include "../../test_check.h"
#include <math.h>
#include <float.h>
// 已知角速度进入滑模面；同一帧的加速度只加一次，不对保持不变的角度再作二阶差分。
static void CheckTrajectory(void)
{
    GimbalSmcConfig_t c = {10,10,4,.25f,100,.004363323f,3,30,.008f,100000,6000,20u,1u};
    GimbalSmcState_t s = {0};
    GimbalSmcTrajectory_t input = {.rate_rad_s=0.1f, .accel_rad_s2=2.0f, .rate_gain=1.0f, .accel_gain=0.1f};
    float out = -1.0f;
    TEST_CHECK(GimbalSmcUpdateTrajectory(&s,&c,0,0,0,100u,&input,&out) && out == 0.0f);
    // 速度经 2/(8+2) 滤波为 0.02，角度误差为零：100×(0.2+20×0.02+4×0.02/0.25)。
    TEST_CHECK(GimbalSmcUpdateTrajectory(&s,&c,0,0,0,102u,&input,&out) && fabsf(out-92.0f)<1e-4f);
    input.accel_gain = 0.0f;
    TEST_CHECK(GimbalSmcUpdateTrajectory(&s,&c,0,0,0,102u,&input,&out) && fabsf(out-92.0f)<1e-4f);
    TEST_CHECK(GimbalSmcUpdateTrajectory(&s,&c,0,0,0,104u,&input,&out) && fabsf(out-129.6f)<1e-4f);
    // 过期时立即舍弃旧速度，不拿前后来源的角度差计算速度。
    TEST_CHECK(GimbalSmcUpdate(&s,&c,0.3f,0.3f,0,106u,&out) && fabsf(out)<1e-5f);
    input.rate_rad_s = 0.0f;
    TEST_CHECK(GimbalSmcUpdateTrajectory(&s,&c,0,0,0,108u,&input,&out) && out == 0.0f);
    TEST_CHECK(GimbalSmcUpdateTrajectory(&s,&c,0.4f,0.4f,0,110u,&input,&out) && out == 0.0f);
    input.rate_gain = 0.0f;
    input.accel_gain = 0.01f;
    input.accel_rad_s2 = -900.0f;
    TEST_CHECK(GimbalSmcUpdateTrajectory(&s,&c,0.4f,0.4f,0,112u,&input,&out) && fabsf(out+30.0f)<1e-4f);
    input.accel_gain = 0.0f; // 两个系数都关掉时，离散角恢复原有的一阶差分。
    TEST_CHECK(GimbalSmcUpdateTrajectory(&s,&c,0.401f,0.401f,0,114u,&input,&out) && out > 0.0f);
    input.rate_gain = 1.0f;
    input.rate_rad_s = -FLT_MAX;
    TEST_CHECK(GimbalSmcUpdateTrajectory(&s,&c,0,0,0,116u,&input,&out) && fabsf(s.target_rate+0.6f)<1e-5f);
    TEST_CHECK(isfinite(out) && fabsf(out)<=c.output_max);
    input.accel_rad_s2 = NAN; // 同毫秒也要拒绝坏数据，不能重放上一次输出。
    TEST_CHECK(!GimbalSmcUpdateTrajectory(&s,&c,0,0,0,116u,&input,&out) && !s.ready && out == 0.0f);
    input.accel_rad_s2 = 0.0f;
    input.rate_gain = 1.01f;
    TEST_CHECK(!GimbalSmcUpdateTrajectory(&s,&c,0,0,0,118u,&input,&out) && !s.ready);
    input.rate_gain = 1.0f;
    c.sampled_target = 0u;
    TEST_CHECK(!GimbalSmcUpdateTrajectory(&s,&c,0,0,0,118u,&input,&out)); // 手动连续目标不收外部导数。
}

int main(void)
{
    CheckTrajectory();
    const GimbalSmcConfig_t c={10,10,4,.25f,100,.004363323f,3,30,.008f,100000,6000,20u,0u};
    GimbalSmcState_t s={0};float out=99;
    TEST_CHECK(GimbalSmcConfigValid(&c));
    TEST_CHECK(GimbalSmcUpdate(&s,&c,0,0,0,100u,&out) && out==0);
    TEST_CHECK(GimbalSmcUpdate(&s,&c,.5f,0,0,102u,&out) && fabsf(out)<=200.01f && out>0);
    float previous=out;
    TEST_CHECK(GimbalSmcUpdate(&s,&c,1,0,0,102u,&out) && out==previous);
    // 大目标来回切换时仍满足每个真实间隔的变化率，且不会越过输出上限。
    for (unsigned n=1;n<2000;++n)
    {
        unsigned dt=n%3u+1u;previous=out;
        TEST_CHECK(GimbalSmcUpdate(&s,&c,n%50u<25u?.5f:-.5f,0,n%2u?.1f:-.1f,s.timestamp_ms+dt,&out));
        TEST_CHECK(isfinite(out) && fabsf(out)<=6000 && fabsf(out-previous)<=100.0f*dt+.01f);
    }
    TEST_CHECK(!GimbalSmcUpdate(&s,&c,0,0,NAN,s.timestamp_ms+2u,&out) && out==0 && !s.ready);
    TEST_CHECK(GimbalSmcUpdate(&s,&c,10,0,0,200u,&out) && out==0);
    TEST_CHECK(!GimbalSmcUpdate(&s,&c,10,0,0,221u,&out) && out==0 && !s.ready);
    GimbalSmcReset(&s);
    TEST_CHECK(GimbalSmcUpdate(&s,&c,0,0,0,0xfffffffeu,&out));
    TEST_CHECK(GimbalSmcUpdate(&s,&c,.1f,0,0,0u,&out) && out>0 && out<=200.01f);
    GimbalSmcReset(&s);
    TEST_CHECK(GimbalSmcUpdate(&s,&c,0,0,0,100u,&out));
    // 死区内的静止位置噪声不形成往返输出；有速度时保留阻尼。
    TEST_CHECK(GimbalSmcUpdate(&s,&c,0,.002f,0,102u,&out) && out==0);
    TEST_CHECK(GimbalSmcUpdate(&s,&c,0,-.002f,0,104u,&out) && out==0);
    TEST_CHECK(GimbalSmcUpdate(&s,&c,0,0,.2f,106u,&out) && out<0);
    GimbalSmcReset(&s);
    TEST_CHECK(GimbalSmcUpdate(&s,&c,FLT_MAX,0,0,10u,&out));
    TEST_CHECK(!GimbalSmcUpdate(&s,&c,-FLT_MAX,0,0,12u,&out) && out==0 && !s.ready);
    TEST_CHECK(GimbalSmcUpdate(&s,&c,0,0,0,14u,&out));s.speed=NAN;
    TEST_CHECK(!GimbalSmcUpdate(&s,&c,0,0,0,16u,&out) && out==0 && !s.ready);
    // 交接前已有非零速度和输出。切换不能跨来源求导，也不能把阻尼或变化率基准归零。
    GimbalSmcConfig_t slow = c;
    slow.output_slew_raw_s = 30.0f;
    TEST_CHECK(GimbalSmcUpdate(&s, &slow, 0, 0, 1.0f, 100u, &out) && out == 0.0f);
    for (unsigned ms = 102u; ms <= 120u; ms += 2u)
        TEST_CHECK(GimbalSmcUpdate(&s, &slow, 0.5f, 0, 1.0f, ms, &out));
    TEST_CHECK(out > 0.5f && s.target_rate > 0.0f && s.speed == 1.0f);
    for (unsigned swap = 0u; swap < 2u; ++swap)
    {
        previous = out;
        const uint32_t now = s.timestamp_ms;
        const float speed = s.speed;
        const float goal = swap == 0u ? -0.5f : 0.5f;
        slow.sampled_target = (uint8_t)(1u - swap);
        TEST_CHECK(GimbalSmcUpdate(&s, &slow, goal, 0, 0, now, &out));
        TEST_CHECK(out == previous && s.sampled_target != slow.sampled_target && s.target_rate != 0.0f);
        TEST_CHECK(GimbalSmcUpdate(&s, &slow, goal, 0, 0, now + 2u, &out));
        TEST_CHECK(s.target_rate == 0.0f && s.sampled_target == slow.sampled_target);
        TEST_CHECK(fabsf(s.speed - 0.8f * speed) < 1e-6f); // 2 ms / (8 ms + 2 ms)。
        TEST_CHECK(fabsf(out - previous - copysignf(0.06f, goal)) < 1e-5f);
        TEST_CHECK(GimbalSmcUpdate(&s, &slow, goal + 0.01f, 0, 0, now + 4u, &out));
        TEST_CHECK(s.target_rate > 0.0f); // 只跳过交接这一拍的差分。
    }
    slow.sampled_target = 2u;
    TEST_CHECK(!GimbalSmcConfigValid(&slow));
    TEST_CHECK(!GimbalSmcUpdate(&s, &slow, 0, 0, 0, 130u, &out) && !s.ready && out == 0.0f);
    TEST_CHECK(GimbalSmcUpdate(&s, &c, 0, 0, 0, 132u, &out));
    s.sampled_target = 2u;
    TEST_CHECK(!GimbalSmcUpdate(&s, &c, 0, 0, 0, 134u, &out) && !s.ready && out == 0.0f);
    return 0;
}
