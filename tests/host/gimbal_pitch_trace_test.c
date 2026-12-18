/** @file gimbal_pitch_trace_test.c
 * @brief 检查整车 pitch 只读记录持续覆盖、停止冻结和重建，不模拟真实机械稳定性。
 */
#include "gimbal_pitch.h"

#include <math.h>
#include <stdio.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "failed line %d: %s\n", __LINE__, #x); return 1; } } while (0)
#define DEG_TO_RAD 0.017453292519943295f

static PID_Init_Config_s PidConfig(void)
{
    return (PID_Init_Config_s){.Kp = 1.0f, .MaxOut = 3.6f,
        .DtMin_s = 0.0001f, .DtMax_s = 0.05f};
}

static GimbalPitchConfig_s PitchConfig(void)
{
    return (GimbalPitchConfig_s){.min_deg = -35.0f, .max_deg = 25.0f,
        .torque_limit = 3.6f, .gravity_offset = 1.8f,
        .angle_pid = PidConfig(), .speed_pid = PidConfig(),
        .feedback_max_age_ms = 20u, .smc_enabled = 1u};
}

int main(void)
{
    const GimbalPitchConfig_s config = PitchConfig();
    CHECK(GimbalPitchInit(&config) == 1u);
    CHECK(gimbal_pitch_trace_diag.magic == GIMBAL_PITCH_TRACE_MAGIC);
    CHECK(gimbal_pitch_trace_diag.version == GIMBAL_PITCH_TRACE_VERSION);
    CHECK(gimbal_pitch_trace_diag.capacity == GIMBAL_PITCH_TRACE_CAPACITY);
    GimbalPitchSetTargetDeg(0.0f);
    GimbalPitchSetEnabled(1u);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 1000u, 1000u) == 0.0f);
    for (uint32_t step = 1u; step <= 80u; ++step)
        (void)GimbalPitchUpdate(0.0f, 0.0f, 1000u + 2u * step, 1000u + 2u * step);
    CHECK(gimbal_pitch_trace_diag.sample_count == 81u);
    CHECK(gimbal_pitch_trace_diag.state == 0u);

    // 启动角度误差不能提前冻结记录，之后的移动过程应继续写入最新控制拍。
    (void)GimbalPitchUpdate(3.0f * DEG_TO_RAD, 0.0f, 1162u, 1162u);
    CHECK(gimbal_pitch_trace_diag.state == 0u);
    CHECK(gimbal_pitch_trace_diag.trigger_reason == 0u);
    for (uint32_t step = 1u; step <= 200u; ++step)
    {
        GimbalPitchSetTargetDeg((float)step * 0.1f);
        (void)GimbalPitchUpdate(0.0f, 0.0f, 1162u + 2u * step, 1162u + 2u * step);
    }
    CHECK(gimbal_pitch_trace_diag.state == 0u);
    CHECK(gimbal_pitch_trace_diag.post_remaining == 0u);
    CHECK(gimbal_pitch_trace_diag.sample_count == GIMBAL_PITCH_TRACE_CAPACITY);
    const uint32_t frozen_index = gimbal_pitch_trace_diag.write_index;
    const uint32_t last_index = (frozen_index + GIMBAL_PITCH_TRACE_CAPACITY - 1u) % GIMBAL_PITCH_TRACE_CAPACITY;
    CHECK(gimbal_pitch_trace_diag.sample[last_index].now_ms == 1562u);
    CHECK(fabsf(gimbal_pitch_trace_diag.sample[last_index].target_rad - 20.0f * DEG_TO_RAD) < 1e-5f);
    GimbalPitchStop();
    CHECK(gimbal_pitch_trace_diag.state == 2u);
    CHECK(gimbal_pitch_trace_diag.trigger_reason == 2u);
    CHECK(gimbal_pitch_trace_diag.trigger_index == UINT32_MAX);
    GimbalPitchSetEnabled(1u);
    (void)GimbalPitchUpdate(0.0f, 0.0f, 2000u, 2000u);
    CHECK(gimbal_pitch_trace_diag.write_index == frozen_index); // 下一次使能不能覆盖首段波形。

    // 一次短暂使能后失能，也冻结已有控制拍，并保留力矩为零的停止行为。
    CHECK(GimbalPitchInit(&config) == 1u);
    GimbalPitchSetEnabled(1u);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 3000u, 3000u) == 0.0f);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 3002u, 3002u) > 0.0f);
    GimbalPitchSetEnabled(0u);
    CHECK(gimbal_pitch_trace_diag.state == 2u);
    CHECK(gimbal_pitch_trace_diag.trigger_reason == 2u);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 3004u, 3004u) == 0.0f);

    // 目标移动后回中，等待滤波速度归零并持续 50 ms 才自动冻结移动末段。
    CHECK(GimbalPitchInit(&config) == 1u);
    GimbalPitchSetEnabled(1u);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 5000u, 5000u) == 0.0f);
    for (uint32_t step = 1u; step <= 100u; ++step)
    {
        GimbalPitchSetTargetDeg((float)step * 0.1f);
        (void)GimbalPitchUpdate(0.0f, 0.0f, 5000u + 2u * step, 5000u + 2u * step);
    }
    CHECK(gimbal_pitch_trace_diag.state == 0u);
    for (uint32_t step = 101u; step <= 200u && gimbal_pitch_trace_diag.state == 0u; ++step)
        (void)GimbalPitchUpdate(0.0f, 0.0f, 5000u + 2u * step, 5000u + 2u * step);
    CHECK(gimbal_pitch_trace_diag.state == 2u);
    CHECK(gimbal_pitch_trace_diag.trigger_reason == 3u);
    CHECK(gimbal_pitch_trace_diag.trigger_index < GIMBAL_PITCH_TRACE_CAPACITY);
    CHECK(fabsf(gimbal_pitch_trace_diag.sample[gimbal_pitch_trace_diag.trigger_index].target_rad -
                10.0f * DEG_TO_RAD) < 1e-5f);

    // 长时间持续移动到 1 秒时冻结，避免只能录到停止后的静止段。
    CHECK(GimbalPitchInit(&config) == 1u);
    GimbalPitchSetEnabled(1u);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 7000u, 7000u) == 0.0f);
    for (uint32_t step = 1u; step <= 600u && gimbal_pitch_trace_diag.state == 0u; ++step)
    {
        GimbalPitchSetTargetDeg((float)step * 0.02f);
        (void)GimbalPitchUpdate(0.0f, 0.0f, 7000u + 2u * step, 7000u + 2u * step);
    }
    CHECK(gimbal_pitch_trace_diag.state == 2u);
    CHECK(gimbal_pitch_trace_diag.trigger_reason == 3u);
    CHECK(gimbal_pitch_trace_diag.sample_count == GIMBAL_PITCH_TRACE_CAPACITY);
    return 0;
}
