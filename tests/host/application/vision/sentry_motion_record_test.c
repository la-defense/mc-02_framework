/** @file sentry_motion_record_test.c
 * @brief 用同一整车拍的内存数据检查统计、回绕和冻结。没有外设访问。
 */
#include "sentry_pitch_record.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%d: %s\n", __LINE__, #x); exit(1); } } while (0)

/* 视觉输入每 10 ms 更新；2 ms 控制拍的偏航误差恒为 −2°，俯仰误差恒为 +1°。 */
static void Begin(uint32_t ms)
{
    SentryPitchBegin(ms);
    sentry_pitch_stage.wire = (2u << 22) | (1u << 16);
    sentry_pitch_stage.flags = SP_SELECTED | SP_ONLINE | SP_HAS_FRAME | SP_LEGAL | SP_AFTER_GATE |
        SP_RC | SP_READY | SP_ENABLE | SP_SAFETY | SP_HEALTHY | SP_PUBLISHED | SP_IMU |
        SP_CALCULATED | SP_ACCEPTED | SP_UPDATED;
    sentry_pitch_stage.generation = 17u;
    sentry_pitch_stage.calc_ms = ms;
    sentry_pitch_stage.last_rx_ms = ms - ms % 10u;
    sentry_pitch_stage.imu_sequence = 10u;
    sentry_pitch_stage.goal_deg = 2.0f;
    sentry_pitch_stage.angle_deg = 3.0f;
    sentry_pitch_stage.torque_ref = 3.6f;
    sentry_motion_stage = (SentryMotionSample_s){
        .imu_sequence = 10u, .yaw_deg = 1.0f, .yaw_goal_deg = 3.0f, .mini_deg = -7.0f,
        .big_raw = -6000.0f, .mini_raw = 5.0f, .wheel_v2 = 0.25f, .wheel_wz = -1.0f,
        .yaw_motion = 1u, .pitch_motion = 0u,
    };
}

static void End(uint32_t ms, unsigned fresh)
{
    Begin(ms);
    sentry_pitch_stage.flags &= ~(SP_SELECTED | SP_LEGAL);
    sentry_pitch_stage.wire &= ~(3u << 16);
    if (!fresh) sentry_pitch_stage.last_rx_ms = ms - 51u;
    SentryPitchFinish();
}

int main(int argc, char **argv)
{
    CHECK(argc <= 2);
    const volatile SentryMotionLog_s *log = &sentry_motion_log;
    SentryPitchReset();
    CHECK(!log->magic);
    const uint32_t start = UINT32_MAX - 899u;
    for (uint32_t i = 0u; i < 4301u; ++i)
    {
        Begin(start + 2u * i);
        if ((i & 1u) == 0u) sentry_motion_stage.imu_sequence = 9u;
        SentryPitchFinish();
        CHECK(!log->magic); // 运行中的数据不能读成已冻结。
    }
    End(start + 8602u, 1u);
    CHECK(log->magic == SM_MAGIC && log->reason == SM_RELEASE && log->session == 1u);
    CHECK(log->generation == 17u && log->windows == 18u && log->samples == 4301u);
    CHECK(log->start_ms == start && log->stop_ms == start + 8602u);
    CHECK(log->data[1].count == 51u && log->data[1].split_imu == 26u);
    const volatile SentryMotionWindow_s *w = &log->data[2]; // 环里保留的最早一窗。
    CHECK(w->first_ms == start + 1000u && w->last_ms == start + 1498u && w->count == 250u);
    CHECK(w->yaw_sum2 == 1000.0f && w->pitch_sum2 == 250.0f && w->mini_peak == 7.0f);
    CHECK(w->big_sat == 250u && w->mini_sat == 0u && w->pitch_sat == 250u);
    CHECK(w->yaw_motion == 250u && w->pitch_motion == 0u && w->max_gap_ms == 2u);
    const uint32_t frozen = log->check;
    for (uint32_t i = 0u; i < 6000u; ++i) End(9000u + 2u * i, 0u);
    CHECK(log->magic == SM_MAGIC && log->reason == SM_RELEASE && log->check == frozen);
    if (argc == 2)
    {
        FILE *f = fopen(argv[1], "wb");
        CHECK(f && fwrite((const void *)log, sizeof(*log), 1u, f) == 1u);
        CHECK(fclose(f) == 0);
    }

    Begin(22000u);
    SentryPitchFinish();
    CHECK(log->magic == 0u);
    End(22002u, 0u);
    CHECK(log->session == 2u && log->reason == SM_LOST && log->samples == 1u);
    CHECK(log->data[2].count == 0u); // 新一段不能混入上次长记录。
    Begin(23000u);
    SentryPitchFinish();
    Begin(23002u);
    sentry_pitch_stage.flags |= SP_REVOKED;
    SentryPitchFinish();
    CHECK(log->reason == SM_INVALID && log->samples == 1u);
    Begin(23004u);
    SentryPitchFinish();
    End(23006u, 1u);
    CHECK(log->reason == SM_INVALID && log->session == 3u); // 同一次接管不自动拼接故障后的数据。

    Begin(24000u);
    SentryPitchFinish();
    Begin(24012u);
    SentryPitchFinish();
    CHECK(log->reason == SM_GAP && log->samples == 1u);
    End(24014u, 1u);
    for (unsigned i = 0u; i < 8u; ++i)
    {
        const uint32_t t = 25000u + i * 100u;
        Begin(t);
        SentryPitchFinish();
        Begin(t + 2u);
        if (i == 0u) ++sentry_pitch_stage.generation;
        if (i == 1u) sentry_motion_stage.imu_sequence = 0u;
        if (i == 2u) sentry_pitch_stage.flags &= ~SP_ACCEPTED;
        if (i == 3u) sentry_motion_stage.yaw_deg = NAN;
        if (i == 4u) sentry_pitch_stage.flags |= SP_RC_SHOOT;
        if (i == 5u) sentry_pitch_stage.flags |= SP_ABOVE;
        if (i == 6u) sentry_pitch_stage.wire |= 3u << 22;
        if (i == 7u) sentry_motion_stage.big_raw = 6001.0f;
        SentryPitchFinish();
        CHECK(log->reason == SM_INVALID && log->samples == 1u);
        End(t + 4u, 1u);
    }
    SentryPitchReset();
    CHECK(!log->magic);
    return 0;
}
