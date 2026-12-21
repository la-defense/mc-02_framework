/** @file integrated_rc_mode.c
 * @brief 新无线帧累计双下准备；视觉综合版只选择运动，人工整车版另选发射。
 */
#include "integrated_rc_mode.h"
#include <stddef.h>
#include <string.h>
IntegratedRcMode_s IntegratedRcModeStep(IntegratedRcState_s *s,uint8_t fresh,uint8_t left,uint8_t right,
    uint32_t sequence,uint32_t source,uint32_t changes)
{
    IntegratedRcMode_s mode={0}; // 默认没有READY资格或执行器动作。
    if (s==NULL) return mode;
    if (!fresh || sequence==0u || left<1u || left>3u || right<1u || right>3u)
    {memset(s,0,sizeof(*s));return mode;} // 非法输入和断线都要求重新双下。
    if (s->last_sequence!=sequence)
    {
        if (s->last_sequence && source-s->last_source>100u) {s->armed=0u;s->holding=0u;}
        if (s->switch_generation!=changes)
            s->holding=0u; // 两次读取之间离档或来源断流，旧的准备计时不能沿用。
        s->switch_generation=changes; // 保存本次开关连续区间。
        s->last_source=source;s->last_sequence=sequence; // 重复任务读取不能代替新无线帧。
        if (left==2u && right==2u)
        {
            if (!s->holding) {s->holding=1u;s->since=source;} // 双下从第一次真实输入开始累计。
            if (source-s->since>=1000u) s->armed=1u; // 只建立准备资格，此档始终不输出。
        }
        else s->holding=0u; // 离开双下后结束本次准备计时。
    }
    mode.ready=s->armed; // READY资格保留到失联或调用方报告故障。
    if (!mode.ready) return mode; // 未准备时任何工作档位都不产生动作。
    if (left==3u) mode.motion=right==2u ? INTEGRATED_CHASSIS : INTEGRATED_FOLLOW; // 左中：右下手动自转，右中／上跟随。
    else if (left==1u) mode.motion=INTEGRATED_SPIN; // 左上：底盘自旋与云台稳定。
    else if (right==3u) mode.motion=INTEGRATED_GIMBAL_ONLY; // 左下右中只给云台；双下仍无任何输出。
#if !defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    mode.shooter = right == 1u; // 只跟踪版即使在右上档也保持初始值 0。
#endif
    return mode;
}
