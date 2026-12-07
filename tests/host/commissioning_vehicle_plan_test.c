/** @file commissioning_vehicle_plan_test.c
 * @brief 检查整车跟随方向、限位与起停、偏角保护及失败后不改旧结果。
 */
#include "commissioning_vehicle_plan.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) {fprintf(stderr,"line %d: %s\n",__LINE__,#x);return 1;} } while (0)
int main(void)
{
    VehicleManualConfig_s c = {.gimbal = {.yaw_rate_dps=120.0f,.pitch_rate_dps=75.0f,
        .pitch_accel_dps2=300.0f,.stick_deadband=30,.max_dt_ms=20u},
        .pitch_min_deg=-35.0f,.pitch_max_deg=25.0f,.big_center_deg=88.24f,.big_sign=1,
        .linear_accel_m_s2=1.5f,.angular_accel_rad_s2=1.57f,
        .follow_kp=2.0f,.follow_max_dps=60.0f,.follow_deadband_deg=3.0f,.yaw_slow_deg=40.0f,.yaw_stop_deg=70.0f};
    CHECK(VehicleManualConfigValid(&c));
    VehicleManualState_s state={0};
    VehicleManualInput_s in={.vx_m_s=1.0f,.vy_m_s=1.0f,.yaw_stick=660,.pitch_stick=660,
        .yaw_deg=720.0f,.pitch_deg=0.0f,.big_raw_deg=88.24f,.now_ms=1000u,.generation=7u};
    VehicleManualOutput_s out;
    CHECK(VehicleManualPlanStep(&state,&c,&in,&out));
    CHECK(out.vx_m_s==0.0f && out.vy_m_s==0.0f && out.wz_rad_s==0.0f && out.yaw_deg==720.0f);
    for(unsigned tick=0u;tick<1000u;++tick)
    {
        VehicleManualOutput_s previous=out;
        ++in.now_ms;
        CHECK(VehicleManualPlanStep(&state,&c,&in,&out));
        CHECK(hypotf(out.vx_m_s-previous.vx_m_s,out.vy_m_s-previous.vy_m_s)<0.00151f);
        CHECK(out.pitch_deg>=-35.0f && out.pitch_deg<=25.0f && out.wz_rad_s==0.0f);
    }
    CHECK(fabsf(out.yaw_deg-840.0f)<0.05f && out.pitch_deg==25.0f);
    in.pitch_stick=-660;
    ++in.now_ms;
    CHECK(VehicleManualPlanStep(&state,&c,&in,&out) && out.pitch_deg<25.0f);
    for(unsigned tick=0u;tick<2000u;++tick){++in.now_ms;CHECK(VehicleManualPlanStep(&state,&c,&in,&out));}
    CHECK(out.pitch_deg==-35.0f);
    in.yaw_stick=0;in.pitch_stick=0;in.vx_m_s=0.0f;in.vy_m_s=0.0f;in.big_raw_deg=108.24f;
    for(unsigned tick=0u;tick<1000u;++tick){++in.now_ms;CHECK(VehicleManualPlanStep(&state,&c,&in,&out));}
    CHECK(fabsf(out.wz_rad_s-34.0f*0.01745329252f)<1e-4f); // 大yaw向左偏，底盘向左追。
    in.big_raw_deg=158.24f;in.yaw_stick=660;++in.now_ms;
    const float previous_yaw=out.yaw_deg;
    CHECK(VehicleManualPlanStep(&state,&c,&in,&out) && out.yaw_deg==previous_yaw); // 70度时停止继续向外积分。
    in.yaw_stick=-660;++in.now_ms;
    CHECK(VehicleManualPlanStep(&state,&c,&in,&out) && out.yaw_deg<previous_yaw); // 反向不被限制。
    c.big_center_deg=359.0f;in.big_raw_deg=1.0f;in.yaw_stick=0;
    for(unsigned tick=0u;tick<1000u;++tick){++in.now_ms;CHECK(VehicleManualPlanStep(&state,&c,&in,&out));}
    CHECK(out.wz_rad_s==0.0f); // 编码器跨0后仍只差2度，处于停止死区。
    VehicleManualState_s saved=state;
    VehicleManualOutput_s saved_out=out;
    in.now_ms+=21u;
    CHECK(!VehicleManualPlanStep(&state,&c,&in,&out));
    CHECK(memcmp(&state,&saved,sizeof(state))==0 && memcmp(&out,&saved_out,sizeof(out))==0);
    in.now_ms=state.last_ms+1u;in.yaw_deg=NAN;
    CHECK(!VehicleManualPlanStep(&state,&c,&in,&out));
    CHECK(memcmp(&state,&saved,sizeof(state))==0);
    in.yaw_deg=123.0f;in.pitch_deg=-40.0f;in.hold_pitch_at_center=1u;++in.generation;
    CHECK(VehicleManualPlanStep(&state,&c,&in,&out));
    CHECK(out.vx_m_s==0.0f && out.vy_m_s==0.0f && out.wz_rad_s==0.0f && out.yaw_deg==123.0f && out.pitch_deg==0.0f);
    in.pitch_stick=660;in.pitch_deg=-20.0f;in.now_ms+=10u;
    CHECK(VehicleManualPlanStep(&state,&c,&in,&out) && out.pitch_deg==0.0f); // 尚未回中，不积累摇杆目标。
    in.pitch_deg=0.0f;in.hold_pitch_at_center=0u;in.now_ms+=10u;
    CHECK(VehicleManualPlanStep(&state,&c,&in,&out) && out.pitch_deg==0.0f); // 到中位这一拍才允许后续人工目标。
    in.now_ms+=10u;
    CHECK(VehicleManualPlanStep(&state,&c,&in,&out) && out.pitch_deg>0.0f); // 完成回中后，摇杆才开始抬头。
    c.yaw_stop_deg=c.yaw_slow_deg;
    CHECK(!VehicleManualConfigValid(&c));
    c.yaw_stop_deg=70.0f; // 非法参数用例结束，恢复有效配置再测新模式。
    VehicleManualState_s modes={0};VehicleManualInput_s mi={.vx_m_s=1.0f,.big_raw_deg=200.0f,
        .now_ms=1u,.generation=1u,.mode=VEHICLE_PLAN_SPIN,.requested_wz_rad_s=3.14159265f,.heading_relative_deg=90.0f};
    VehicleManualOutput_s mo;
    CHECK(VehicleManualPlanStep(&modes,&c,&mi,&mo));
    for(unsigned i=1u;i<=300u;++i){mi.now_ms+=10u;CHECK(VehicleManualPlanStep(&modes,&c,&mi,&mo));}
    CHECK(fabsf(mo.vx_m_s)<0.001f && mo.vy_m_s>0.999f && fabsf(mo.wz_rad_s-3.14159265f)<0.001f);
    mi.yaw_stick=660;float start=mo.yaw_deg;
    for(unsigned i=0u;i<100u;++i){mi.now_ms+=10u;CHECK(VehicleManualPlanStep(&modes,&c,&mi,&mo));}
    CHECK(mo.yaw_deg>start+119.0f); // spin时即使大yaw偏角超过70度，人工世界yaw仍可移动。
    modes=(VehicleManualState_s){0};mi.mode=VEHICLE_PLAN_CHASSIS;mi.requested_wz_rad_s=-1.0f;mi.generation++;
    CHECK(VehicleManualPlanStep(&modes,&c,&mi,&mo));start=mo.yaw_deg;
    for(unsigned i=0u;i<100u;++i){mi.now_ms+=10u;CHECK(VehicleManualPlanStep(&modes,&c,&mi,&mo));}
    CHECK(fabsf(mo.wz_rad_s+1.0f)<0.001f && mo.yaw_deg==start && mo.vx_m_s>0.999f && fabsf(mo.vy_m_s)<0.001f);
    modes=(VehicleManualState_s){0};mi.mode=VEHICLE_PLAN_GIMBAL_ONLY;mi.big_raw_deg=188.24f;
    mi.vx_m_s=1.0f;mi.vy_m_s=1.0f;mi.yaw_stick=660;mi.pitch_stick=-158;
    mi.pitch_deg=0.0f;mi.generation++;
    CHECK(VehicleManualPlanStep(&modes,&c,&mi,&mo));start=mo.yaw_deg;
    for(unsigned i=0u;i<100u;++i){mi.now_ms+=10u;CHECK(VehicleManualPlanStep(&modes,&c,&mi,&mo));}
    CHECK(mo.yaw_deg>start+100.0f && mo.pitch_deg==0.0f); // 左下右中不因底盘不追随而锁住yaw，水平推杆串扰不累计pitch。
    CHECK(mo.vx_m_s==0.0f && mo.vy_m_s==0.0f && mo.wz_rad_s==0.0f); // 独立云台规划不留下底盘速度。
    mi.pitch_stick=300;mi.now_ms+=10u;
    CHECK(VehicleManualPlanStep(&modes,&c,&mi,&mo) && mo.pitch_deg>0.0f); // 明确的斜向输入仍可调pitch。
    modes=(VehicleManualState_s){0};mi.big_raw_deg=348.24f;mi.yaw_stick=-660;
    mi.pitch_stick=114;mi.pitch_deg=0.0f;mi.generation++;
    CHECK(VehicleManualPlanStep(&modes,&c,&mi,&mo));start=mo.yaw_deg;
    for(unsigned i=0u;i<100u;++i){mi.now_ms+=10u;CHECK(VehicleManualPlanStep(&modes,&c,&mi,&mo));}
    CHECK(mo.yaw_deg<start-100.0f && mo.pitch_deg==0.0f); // 另一侧偏角也不停住，正向竖直串扰同样被忽略。
    puts("vehicle manual plan checks passed");
    return 0;
}
