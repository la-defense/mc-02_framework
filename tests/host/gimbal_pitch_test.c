/** @file gimbal_pitch_test.c
 * @brief 检查 pitch 外部 IMU 闭环的目标钳位、输出方向、限幅和失效停止。
 */
#include "gimbal_pitch.h"

#include <math.h>
#include <float.h>
#include <stdio.h>

#define CHECK(condition)                                                                 \
    do                                                                                   \
    {                                                                                    \
        if (!(condition))                                                                \
        {                                                                                \
            fprintf(stderr, "check failed at line %d: %s\n", __LINE__, #condition);     \
            return 1;                                                                    \
        }                                                                                \
    } while (0)

static PID_Init_Config_s PidConfig(float kp, float max_out)
{
    return (PID_Init_Config_s){
        .Kp = kp,
        .Ki = 0.0f,
        .Kd = 0.0f,
        .MaxOut = max_out,
        .DeadBand = 0.0f,
        .Improve = PID_IMPROVE_NONE,
        .IntegralLimit = 0.0f,
        .DtMin_s = 0.0001f,
        .DtMax_s = 0.05f,
    };
}

int main(void)
{
    GimbalPitchConfig_s config = {
        .min_deg = -25.0f,
        .max_deg = 25.0f,
        .torque_limit = 3.0f,
        .gravity_gain = 0.0f,
        .gravity_offset = 0.0f,
        .angle_pid = PidConfig(10.0f, 10.0f),
        .speed_pid = PidConfig(2.0f, 30.0f),
        .feedback_max_age_ms = 20u,
    };
    CHECK(GimbalPitchInit(&config) == 1u);
    GimbalPitchSetTargetDeg(10.0f);
    GimbalPitchSetEnabled(1u);

    /* 第一帧只建立计时基准，不输出力矩。 */
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 1000u, 1000u) == 0.0f);
    /* 目标为正角度，测量为 0，输出应为正；限幅不超过 3。 */
    const float torque = GimbalPitchUpdate(0.0f, 0.0f, 1001u, 1001u);
    CHECK(torque > 0.0f && torque <= 3.0f);
    // 1ms任务可能在同一毫秒读到两次；已有力矩应保持，不能产生一次零输出。
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 1001u, 1001u) == torque);

    GimbalPitchSetEnabled(1u); // 应用每拍重复报告使能，不能让闭环每次都回到首帧。
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 1002u, 1002u) > 0.0f);

    /* 目标越界时按上限钳位，仍应朝正方向出力。 */
    GimbalPitchSetTargetDeg(100.0f);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 1003u, 1003u) > 0.0f);

    /* 样本过期时停止，之后需要重新使能。 */
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 900u, 1000u) == 0.0f);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 1000u, 1000u) == 0.0f);

    /* 模拟静止负载：有界积分应逐渐补足起动力矩，不能首拍跳到上限。 */
    config.max_deg = 25.0f;
    config.torque_limit = 1.8f;
    config.gravity_offset = 1.0f;
    config.angle_pid = PidConfig(10.0f, 0.35f);
    config.speed_pid = PidConfig(1.0f, 1.8f);
    config.speed_pid.Ki = 3.0f;
    config.speed_pid.IntegralLimit = 0.6f;
    config.speed_pid.Improve = PID_Integral_Limit | PID_Trapezoid_Intergral;
    CHECK(GimbalPitchInit(&config) == 1u);
    GimbalPitchSetTargetDeg(10.0f);
    GimbalPitchSetEnabled(1u);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 3000u, 3000u) == 0.0f);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 3002u, 3002u) < 1.5f);
    float loaded_torque = 0.0f;
    for (unsigned step = 2u; step <= 1000u; ++step)
    {
        const unsigned now = 3000u + 2u * step;
        loaded_torque = GimbalPitchUpdate(0.0f, 0.0f, now, now);
        CHECK(loaded_torque <= 1.8f);
    }
    CHECK(loaded_torque > 1.5f); // 超过此前约 1.16 的静止输出，同时保持总限幅。
    GimbalPitchStop();
    GimbalPitchSetEnabled(1u);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 5001u, 5001u) == 0.0f); // 短暂停止也必须重建首帧。
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 5003u, 5003u) < 1.5f); // 旧积分不得重放。

    /* 本轮扩展行程：边界外目标只到−35/+25度，反向命令立即离开边界。 */
    config.min_deg = -35.0f;
    config.max_deg = 25.0f;
    config.gravity_offset = 0.0f;
    config.torque_limit = 3.6f;
    config.angle_pid = PidConfig(10.0f, 1.0f);
    config.speed_pid = PidConfig(3.0f, 3.6f);
    CHECK(GimbalPitchInit(&config) == 1u);
    GimbalPitchSetEnabled(1u);
    GimbalPitchSetTargetDeg(-100.0f);
    CHECK(GimbalPitchUpdate(-35.0f * 0.01745329252f, 0.0f, 6000u, 6000u) == 0.0f);
    CHECK(fabsf(GimbalPitchUpdate(-35.0f * 0.01745329252f, 0.0f, 6002u, 6002u)) < 1e-5f);
    GimbalPitchSetTargetDeg(100.0f);
    CHECK(GimbalPitchUpdate(-35.0f * 0.01745329252f, 0.0f, 6004u, 6004u) > 0.0f);
    CHECK(fabsf(GimbalPitchUpdate(25.0f * 0.01745329252f, 0.0f, 6006u, 6006u)) < 1e-5f);
    GimbalPitchSetTargetDeg(-100.0f);
    CHECK(GimbalPitchUpdate(25.0f * 0.01745329252f, 0.0f, 6008u, 6008u) < 0.0f);

    /* 配平前馈承担静态负载，速度误差正负分别增加或减小支撑力。 */
    config.gravity_offset = 1.8f;
    config.speed_pid.Ki = 1.5f;
    config.speed_pid.IntegralLimit = 1.2f;
    config.speed_pid.Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter;
    config.speed_pid.Output_LPF_RC = 0.005f;
    CHECK(GimbalPitchInit(&config) == 1u);
    GimbalPitchSetEnabled(1u);
    GimbalPitchSetTargetDeg(0.0f);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 7000u, 7000u) == 0.0f);
    CHECK(fabsf(GimbalPitchUpdate(0.0f, 0.0f, 7002u, 7002u) - 1.8f) < 1e-5f);
    CHECK(GimbalPitchUpdate(0.0f, -0.2f, 7004u, 7004u) > 1.8f);
    const float lowering_torque = GimbalPitchUpdate(0.0f, 0.2f, 7006u, 7006u);
    CHECK(lowering_torque < 1.8f && lowering_torque > 0.0f);
    CHECK(GimbalPitchUpdate(0.0f, 0.2f, 7006u, 7006u) == lowering_torque);
    CHECK(GimbalPitchUpdate(0.0f, 0.2f, 6900u, 7006u) == 0.0f); // 即使同一毫秒，过期反馈也必须立即停止。
    GimbalPitchStop();
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 7008u, 7008u) == 0.0f); // 配平也必须服从失能立即归零。

    GimbalPitchSetEnabled(1u);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 7010u, 7010u) == 0.0f);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 7010u, 7010u) == 0.0f); // 首帧不能重放上次失能前的力矩。
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 7012u, 7012u) > 0.0f);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 7100u, 7100u) == 0.0f);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 7100u, 7100u) == 0.0f); // 长间隔之后也不能保持旧力矩。
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 7102u, 7102u) > 0.0f);
    CHECK(GimbalPitchUpdate(FLT_MAX, 0.0f, 7104u, 7104u) == 0.0f);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 7104u, 7104u) == 0.0f); // 数值失败后同毫秒重入仍为零。

    /* 从 -38° 下止点抬升时允许低于普通 -35° 的起点，但速度环目标最多 40°/s。 */
    config.gravity_offset=0.0f;
    config.speed_pid=PidConfig(3.0f,3.6f);
    CHECK(GimbalPitchInit(&config)==1u);
    CHECK(!GimbalPitchSetRecoveryTargetDeg(-41.0f)); // 超出下止点余量不能继续出力。
    CHECK(GimbalPitchSetRecoveryTargetDeg(-37.0f));
    GimbalPitchSetEnabled(1u);
    const float low=-38.0f*0.01745329252f;
    CHECK(GimbalPitchUpdate(low,0.0f,7200u,7200u)==0.0f);
    CHECK(GimbalPitchUpdate(low,0.0f,7202u,7202u)>0.0f);
    CHECK(GimbalPitchSetRecoveryTargetDeg(0.0f));
    const float limited=GimbalPitchUpdate(low,0.0f,7204u,7204u);
    CHECK(limited>1.9f && limited<=2.1f); // 3×40°/s 约为 2.094 协议力矩。
    GimbalPitchSetTargetDeg(0.0f);
    CHECK(GimbalPitchUpdate(low,0.0f,7206u,7206u)>limited); // 普通控制恢复既有 PID 上限。

    // 自瞄候选的 pitch：回中仍由 PID 完成，接入滑模时不丢掉上一拍支撑力矩。
    config.gravity_offset=1.8f;
    config.smc_enabled=1u;
    config.smc=(GimbalSmcConfig_t){.lambda=10.0f,.reach_gain=7.0f,
        .switch_accel=1.5f,.boundary_rate=.35f,.drive_gain=.25f,
        .angle_deadband_rad=.25f*0.01745329252f,.integral_gain=1.0f,
        .integral_limit=.15f,.target_rate_max=2.0f,.target_accel_max=20.0f,
        .rate_filter_s=.01f,.output_slew_raw_s=30.0f,.output_max=3.6f,.max_dt_ms=20u};
    CHECK(GimbalPitchInit(&config)==1u);
    CHECK(GimbalPitchSetRecoveryTargetDeg(-37.0f));
    GimbalPitchSetEnabled(1u);
    CHECK(GimbalPitchUpdate(low,0.0f,8000u,8000u)==0.0f);
    const float recovery_torque=GimbalPitchUpdate(low,0.0f,8002u,8002u);
    CHECK(recovery_torque>1.8f);
    GimbalPitchSetTargetDeg(0.0f);
    CHECK(fabsf(GimbalPitchUpdate(low,0.0f,8004u,8004u)-recovery_torque)<1e-5f);
    const float follow_torque=GimbalPitchUpdate(low,0.0f,8006u,8006u);
    CHECK(fabsf(follow_torque-recovery_torque)<=.061f); // 每2ms修正力矩至多改变0.06。
    GimbalPitchStop();
    GimbalPitchSetTargetDeg(0.0f);
    GimbalPitchSetEnabled(1u);
    CHECK(GimbalPitchUpdate(0.0f,0.0f,8100u,8100u)==0.0f);
    CHECK(fabsf(GimbalPitchUpdate(0.0f,0.0f,8102u,8102u)-1.8f)<1e-5f);
    GimbalPitchSetTargetDeg(10.0f);
    const float up=GimbalPitchUpdate(0.0f,0.0f,8104u,8104u);
    CHECK(up>1.8f && up<=1.861f);
    GimbalPitchSetTargetDeg(-10.0f);
    CHECK(GimbalPitchUpdate(0.0f,0.0f,8106u,8106u)<up); // 目标换向时修正力矩反向变化。
    CHECK(GimbalPitchUpdate(0.0f,0.0f,8000u,8108u)==0.0f);
    CHECK(GimbalPitchUpdate(0.0f,0.0f,8108u,8108u)==0.0f); // 过期之后不能重放力矩。
    config.smc.integral_limit=0.0f;
    CHECK(GimbalPitchInit(&config)==0u); // 含积分的滑模必须给积分范围。
    config.smc_enabled=0u;

    /* 非法配置拒绝初始化。 */
    config.max_deg = config.min_deg;
    CHECK(GimbalPitchInit(&config) == 0u);
    puts("gimbal pitch checks passed");
    return 0;
}
