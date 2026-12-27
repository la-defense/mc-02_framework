/** @file gimbal_smc_test.c
 * @brief 滑模数值回归：反馈噪声、目标阶跃／换向、真实dt、失效清零与重新开始。
 */
#include "gimbal_smc.h"
#include "../../test_check.h"
#include <math.h>
#include <float.h>
int main(void)
{
    const GimbalSmcConfig_t c={10,10,4,.25f,100,.004363323f,3,30,.008f,100000,6000,20u};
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
    return 0;
}
