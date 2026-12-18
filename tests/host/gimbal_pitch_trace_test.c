/** @file gimbal_pitch_trace_test.c
 * @brief 检查整车 pitch 只读记录的触发、停止冻结和重建，不模拟真实机械稳定性。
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

    // 固定目标下的角度误差达到 2° 后，只记录一次触发及其后 96 个控制拍。
    (void)GimbalPitchUpdate(3.0f * DEG_TO_RAD, 0.0f, 1162u, 1162u);
    CHECK(gimbal_pitch_trace_diag.state == 1u);
    CHECK(gimbal_pitch_trace_diag.trigger_reason == 1u);
    CHECK(gimbal_pitch_trace_diag.post_remaining == 96u);
    const uint32_t trigger = gimbal_pitch_trace_diag.trigger_index;
    CHECK(fabsf(gimbal_pitch_trace_diag.sample[trigger].angle_rad - 3.0f * DEG_TO_RAD) < 1e-6f);
    CHECK(fabsf(gimbal_pitch_trace_diag.sample[trigger].target_rad) < 1e-6f);
    for (uint32_t step = 1u; step <= 96u; ++step)
        (void)GimbalPitchUpdate(0.0f, 0.0f, 1162u + 2u * step, 1162u + 2u * step);
    CHECK(gimbal_pitch_trace_diag.state == 2u);
    CHECK(gimbal_pitch_trace_diag.post_remaining == 0u);
    CHECK(gimbal_pitch_trace_diag.sample_count == 178u);
    const uint32_t frozen_index = gimbal_pitch_trace_diag.write_index;
    GimbalPitchStop();
    GimbalPitchSetEnabled(1u);
    (void)GimbalPitchUpdate(0.0f, 0.0f, 2000u, 2000u);
    CHECK(gimbal_pitch_trace_diag.write_index == frozen_index); // 下一次使能不能覆盖首段波形。

    // 未达到阈值便失能，也冻结已有控制拍，并保留力矩为零的停止行为。
    CHECK(GimbalPitchInit(&config) == 1u);
    GimbalPitchSetEnabled(1u);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 3000u, 3000u) == 0.0f);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 3002u, 3002u) > 0.0f);
    GimbalPitchSetEnabled(0u);
    CHECK(gimbal_pitch_trace_diag.state == 2u);
    CHECK(gimbal_pitch_trace_diag.trigger_reason == 2u);
    CHECK(GimbalPitchUpdate(0.0f, 0.0f, 3004u, 3004u) == 0.0f);
    return 0;
}
