/** @file integrated_rc_mode_test.c
 * @brief 整车开关矩阵、准备资格与来源连续性，不连接硬件。
 */
#include "integrated_rc_mode.h"
#include <stdio.h>
#define CHECK(x) do{if(!(x)){fprintf(stderr,"line %d: %s\n",__LINE__,#x);return 1;}}while(0)
int main(void)
{
    IntegratedRcState_s s={0};IntegratedRcMode_s m;
    for(unsigned left=1;left<=3;++left) for(unsigned right=1;right<=3;++right)
    {m=IntegratedRcModeStep(&s,1u,left,right,1u,0u,0u);CHECK(!m.ready && !m.shooter && !m.motion);}
    s=(IntegratedRcState_s){0};
    for(unsigned i=0;i<10;++i) {m=IntegratedRcModeStep(&s,1u,2u,2u,i+1u,i*100u,1u);CHECK(!m.ready);}
    m=IntegratedRcModeStep(&s,1u,2u,2u,11u,1000u,1u);CHECK(m.ready && !m.shooter && !m.motion);
    // DBUS 上、下、中依次编码为 1、2、3；逐格核对，防止改一档时连带改变其他八档。
    const IntegratedMotion_e motion[3][3]={
        {INTEGRATED_SPIN, INTEGRATED_SPIN, INTEGRATED_SPIN},
        {INTEGRATED_IDLE, INTEGRATED_IDLE, INTEGRATED_GIMBAL_ONLY},
        {INTEGRATED_FOLLOW, INTEGRATED_CHASSIS, INTEGRATED_FOLLOW},
    };
    unsigned seq=12u,source=1000u,changes=2u;
    for(unsigned left=1;left<=3;++left) for(unsigned right=1;right<=3;++right)
    {
        source+=10u;m=IntegratedRcModeStep(&s,1u,left,right,seq++,source,changes++);CHECK(m.ready);
        CHECK(m.shooter==(right==1u));
        CHECK(m.motion==motion[left-1u][right-1u]);
    }
    m=IntegratedRcModeStep(&s,0u,1u,1u,seq++,source,changes);CHECK(!m.ready);
    m=IntegratedRcModeStep(&s,1u,1u,1u,seq++,source+10u,changes);CHECK(!m.ready && !m.shooter); // 重连保持工作档不能自动恢复。
    s=(IntegratedRcState_s){0};
    (void)IntegratedRcModeStep(&s,1u,2u,2u,1u,5u,1u);
    for(unsigned i=0;i<200;++i) {m=IntegratedRcModeStep(&s,1u,2u,2u,1u,5u,1u);CHECK(!m.ready);} // 重读同一帧不累计。
    (void)IntegratedRcModeStep(&s,1u,2u,2u,2u,15u,3u);CHECK(s.since==15u); // 两次任务之间离档后返回，旧计时作废。
    s=(IntegratedRcState_s){0};
    for(unsigned i=0;i<=100u;++i) m=IntegratedRcModeStep(&s,1u,2u,2u,i+1u,0xfffffff0u+i*10u,9u);
    CHECK(m.ready); // 无符号时间计算覆盖自然回绕。
    m=IntegratedRcModeStep(&s,1u,3u,3u,102u,0xfffffff0u+1200u,10u);CHECK(!m.ready); // 来源断流也撤销准备。
    m=IntegratedRcModeStep(&s,1u,0u,3u,103u,1200u,10u);CHECK(!m.ready && !s.armed);
    return 0;
}
