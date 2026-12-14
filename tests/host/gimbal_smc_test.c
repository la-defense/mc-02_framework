/** @file gimbal_smc_test.c
 * @brief 滑模数值回归：反馈噪声、目标阶跃／换向、真实dt、失效清零与重新开始。
 */
#include "gimbal_smc.h"
#include "test_check.h"
#include <math.h>
#include <float.h>
int main(void)
{
    const GimbalSmcConfig_t c={.lambda=10,.reach_gain=10,.switch_accel=4,
        .boundary_rate=.25f,.drive_gain=100,.angle_deadband_rad=.004363323f,
        .target_rate_max=3,.target_accel_max=30,.rate_filter_s=.008f,
        .output_slew_raw_s=100000,.output_max=6000,.max_dt_ms=20u};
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
    // pitch 的积分滑模只积累死区外误差；达到硬输出上限后不再同向积累。
    GimbalSmcConfig_t pitch=c;
    pitch.integral_gain=1.0f;pitch.integral_limit=.1f;
    pitch.output_max=1.0f;pitch.output_slew_raw_s=1000.0f;
    TEST_CHECK(GimbalSmcConfigValid(&pitch));
    TEST_CHECK(GimbalSmcUpdate(&s,&pitch,0,0,0,100u,&out));
    for (unsigned i=1u;i<=100u;++i)
        TEST_CHECK(GimbalSmcUpdate(&s,&pitch,1.0f,0,0,100u+2u*i,&out));
    TEST_CHECK(fabsf(out)<=1.0f && s.position_integral<.01f); // 饱和时没有积分饱和后的旧推力。
    GimbalSmcReset(&s);
    TEST_CHECK(GimbalSmcPrime(&s,&pitch,0.0f,0.0f,.5f,500u));
    TEST_CHECK(GimbalSmcUpdate(&s,&pitch,0.0f,0.0f,0.0f,500u,&out) && out==.5f);
    TEST_CHECK(GimbalSmcUpdate(&s,&pitch,0.0f,0.0f,0.0f,502u,&out) && out<.5f);
    GimbalSmcReset(&s);
    TEST_CHECK(s.position_integral==0.0f && !s.ready);
    pitch.integral_limit=0.0f;
    TEST_CHECK(!GimbalSmcConfigValid(&pitch));
    return 0;
}
