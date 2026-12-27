/** @file sentry_pitch_record_test.c
 * @brief 在主机内存里跑 2 ms 周期，检查发布次序、换槽、短事件及重启。不接电机或探针。
 */
#include "sentry_pitch_record.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%d: %s\n", __LINE__, #x); exit(1); } } while (0)

/** @brief 构造一拍失能数据，提前写好两份独立递增的时钟和序号。 */
static void Idle(uint32_t tick)
{
    SentryPitchBegin(tick);
    sentry_pitch_stage.flags = SP_RC | SP_IMU | SP_SAFETY | SP_HEALTHY;
    sentry_pitch_stage.wire = (2u << 18) | (2u << 20) | (3u << 27); // 双下，模拟尚未准备。
    sentry_pitch_stage.imu_ms = tick - 1u;
    sentry_pitch_stage.imu_sequence = 100u + tick;
    sentry_pitch_stage.radio_sequence = 1u + tick / 14u;
    sentry_pitch_stage.angle_deg = -2.5f;
    sentry_pitch_stage.rate_dps = 0.25f;
}

/** @brief 可选输出一份环形内存，供 Python 离线核对字段顺序和校验值。 */
int main(int argc, char **argv)
{
    // 若传入第二个文件名，按提交顺序输出每个完整槽，用于主机跨语言核对。
    CHECK(argc >= 1 && argc <= 3);
    FILE *rows = argc == 3 ? fopen(argv[2], "wb") : NULL;
    CHECK(argc != 3 || rows != NULL);
    SentryPitchReset();
    CHECK(sentry_pitch_ring.committed == 0u);
    SentryPitchFinish(); // 没有本拍的命令入口，绝不提交上次数据。
    CHECK(sentry_pitch_ring.committed == 0u);
    for (uint32_t ms = 100u; ms <= 120100u; ms += 2u)
    {
        Idle(ms);
        SentryPitchFinish();
        CHECK(sentry_pitch_ring.committed == 1u + (ms - 100u) / 20u);
        if (rows && (ms - 100u) % 20u == 0u)
        {
            const uint32_t i = (sentry_pitch_ring.committed - 1u) % SP_RING_CAPACITY;
            CHECK(fwrite((const void *)&sentry_pitch_ring.slots[i], sizeof(SentryPitchSlot_s), 1u, rows) == 1u);
        }
    }
    const uint32_t n = sentry_pitch_ring.committed;
    CHECK(n == 6001u);
    for (uint32_t i = n - SP_RING_CAPACITY; i < n; ++i)
    {
        const volatile SentryPitchSlot_s *slot = &sentry_pitch_ring.slots[i % SP_RING_CAPACITY];
        CHECK(slot->first == i + 1u && slot->last == i + 1u);
        CHECK(slot->body.tick_ms == 100u + i * 20u && slot->body.cycle == i * 10u + 1u);
        CHECK(slot->body.alarms == 0u && slot->body.angle_deg == -2.5f);
    }
    if (rows) CHECK(fclose(rows) == 0);
    if (argc >= 2)
    {
        FILE *fp = fopen(argv[1], "wb");
        CHECK(fp != NULL);
        CHECK(fwrite((const void *)&sentry_pitch_ring, sizeof(sentry_pitch_ring), 1u, fp) == 1u);
        CHECK(fclose(fp) == 0);
    }
    Idle(120102u);
    sentry_pitch_stage.flags |= SP_RC_SHOOT; // 两个定时点之间的异常也要立即存下来。
    SentryPitchFinish();
    CHECK(sentry_pitch_ring.committed == n + 1u);
    CHECK(sentry_pitch_ring.slots[n % SP_RING_CAPACITY].body.alarms & SP_ALARM_SHOOT);
    Idle(120104u);
    SentryPitchFinish();
    CHECK(sentry_pitch_ring.committed == n + 2u);
    CHECK(sentry_pitch_ring.slots[(n + 1u) % SP_RING_CAPACITY].body.alarms == 0u);
    Idle(120106u);
    Idle(120108u); // 上拍没有经过云台任务，下个记录必须说明缺口。
    SentryPitchFinish();
    CHECK(sentry_pitch_ring.committed == n + 3u);
    CHECK(sentry_pitch_ring.slots[(n + 2u) % SP_RING_CAPACITY].body.alarms & SP_ALARM_INCOMPLETE);
    Idle(120110u);
    SentryPitchFinish();
    const uint32_t before_rx = sentry_pitch_ring.committed;
    Idle(120112u);
    sentry_pitch_stage.rx_count = 1u;
    SentryPitchFinish();
    Idle(120114u);
    sentry_pitch_stage.rx_count = 2u;
    SentryPitchFinish();
    CHECK(sentry_pitch_ring.committed == before_rx + 2u); // 两帧数据相同也要分开记。
    Idle(120116u);
    sentry_pitch_stage.flags |= SP_CALCULATED; // 没有成功更新、保持或首拍标志，不能据此报告零力矩。
    SentryPitchFinish();
    CHECK(sentry_pitch_ring.slots[(before_rx + 2u) % SP_RING_CAPACITY].body.alarms & SP_ALARM_CALC);
    SentryPitchReset();
    CHECK(sentry_pitch_ring.committed == 0u);
    Idle(UINT32_MAX - 9u);
    SentryPitchFinish();
    Idle(10u); // uint32 毫秒计数回绕，实际经过 20 ms。
    SentryPitchFinish();
    CHECK(sentry_pitch_ring.committed == 2u);
    CHECK(sentry_pitch_ring.slots[1].body.tick_ms == 10u);

    // 定时输出的最后一拍是 1.0，不能用它代替这一段里出现的 1.4。
    SentryPitchReset();
    for (uint32_t i = 0u; i < 15u; ++i)
    {
        Idle(100u + 2u * i);
        sentry_pitch_stage.flags |= SP_CALCULATED | SP_UPDATED;
        sentry_pitch_stage.torque_ref = i % 2u ? 1.4f : 1.0f;
        SentryPitchFinish();
    }
    CHECK(sentry_pitch_ring.committed == 2u);
    const volatile SentryPitchBody_s *period = &sentry_pitch_ring.slots[1].body;
    CHECK(period->ref_count == 10u && period->ref_min == 1.0f && period->ref_max == 1.4f);
    CHECK(period->ref_mean > 1.1999f && period->ref_mean < 1.2001f && period->torque_ref == 1.0f);
    Idle(130u); // 失能边沿另外提交，保留之前未满一段的四次计算。
    SentryPitchFinish();
    CHECK(sentry_pitch_ring.committed == 3u && sentry_pitch_ring.slots[2].body.ref_count == 4u);
    CHECK(sentry_pitch_ring.slots[2].body.torque_ref == 0.0f);
    Idle(150u);
    SentryPitchFinish();
    CHECK(sentry_pitch_ring.slots[3].body.ref_count == 0u);
    return 0;
}
