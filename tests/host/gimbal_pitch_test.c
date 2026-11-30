/** @file gimbal_pitch_test.c
 * @brief 检查 pitch 外部 IMU 闭环的目标钳位、输出方向、限幅和失效停止。
 */
#include "gimbal_pitch.h"

#include <math.h>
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

    /* 非法配置拒绝初始化。 */
    config.max_deg = config.min_deg;
    CHECK(GimbalPitchInit(&config) == 0u);
    puts("gimbal pitch checks passed");
    return 0;
}
