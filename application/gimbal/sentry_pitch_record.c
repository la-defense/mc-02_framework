/** @file sentry_pitch_record.c
 * @brief 在不暂停控制任务的情况下发布同一拍数据。探针慢时只覆盖旧槽，绝不等待主机。
 */
#include "sentry_pitch_record.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

_Static_assert(sizeof(float) == 4u && sizeof(SentryPitchSlot_s) == 144u, "pitch record layout");
_Static_assert(offsetof(SentryPitchRing_s, slots) == 32u, "pitch ring header");
_Static_assert(sizeof(SentryPitchRing_s) == 10400u, "pitch DTCM budget");

volatile SentryPitchRing_s sentry_pitch_ring
    __attribute__((section(".imu_trace.sentry_pitch"), aligned(32)));
SentryPitchBody_s sentry_pitch_stage;
static uint32_t cycle, last_ms, sequence, previous_flags, previous_wire, previous_alarms;
static uint32_t previous_rx;
static uint8_t open_cycle;
static uint32_t window_count;
static float window_sum, window_min, window_max;

void SentryPitchReset(void)
{
    // DTCM 这段不上电清零。先撤销标记，再清空可读范围；暂时不可读的旧槽无须逐个擦除。
    sentry_pitch_ring.magic = 0u;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    cycle = last_ms = sequence = previous_rx = previous_flags = previous_wire = previous_alarms = open_cycle = 0u;
    window_count = 0u; // 第一条有效参考重新初始化极值和累计值。
    sentry_pitch_ring.committed = 0u;
    sentry_pitch_ring.version = SP_RING_VERSION;
    sentry_pitch_ring.capacity = SP_RING_CAPACITY;
    sentry_pitch_ring.slot_bytes = sizeof(SentryPitchSlot_s);
    sentry_pitch_ring.period_ms = SP_RECORD_MS;
    sentry_pitch_ring.reserved[0] = sentry_pitch_ring.reserved[1] = 0u;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    sentry_pitch_ring.magic = SP_RING_MAGIC;
}

void SentryPitchBegin(uint32_t now_ms)
{
    memset(&sentry_pitch_stage, 0, sizeof(sentry_pitch_stage));
    if (open_cycle) sentry_pitch_stage.alarms = SP_ALARM_INCOMPLETE;
    open_cycle = 1u;
    sentry_pitch_stage.cycle = ++cycle;
    sentry_pitch_stage.tick_ms = now_ms;
}

/* 把序号和每个 32 位字都算入校验。用 memcpy 读取浮点位型，避免把 float 指针强转为整数指针。 */
static uint32_t RecordCheck(uint32_t seq)
{
    uint32_t check = (2166136261u ^ seq) * 16777619u;
    const unsigned char *bytes = (const unsigned char *)&sentry_pitch_stage;
    for (size_t i = 0u; i < sizeof(sentry_pitch_stage); i += sizeof(uint32_t))
    {
        uint32_t word;
        memcpy(&word, bytes + i, sizeof(word));
        check = (check ^ word) * 16777619u;
    }
    return check;
}

void SentryPitchFinish(void)
{
    if (!open_cycle) return;
    open_cycle = 0u;
    SentryPitchBody_s *s = &sentry_pitch_stage;
    if ((s->flags & SP_RC_SHOOT) || s->loader_ref != 0.0f) s->alarms |= SP_ALARM_SHOOT;
    if (((s->wire >> 22) & 3u) == 3u) s->alarms |= SP_ALARM_SPIN;
    const uint32_t required = SP_RC | SP_SAFETY | SP_HEALTHY;
    if (s->faults || (s->flags & required) != required) s->alarms |= SP_ALARM_FAULT;
    if (!isfinite(s->torque_ref) || fabsf(s->torque_ref) >= 3.601f) s->alarms |= SP_ALARM_REF;
    const uint32_t result = s->flags & (SP_INITIAL | SP_UPDATED | SP_HELD);
    if ((s->flags & SP_CALCULATED) && result != SP_INITIAL && result != SP_UPDATED && result != SP_HELD)
        s->alarms |= SP_ALARM_CALC; // 返回的零可能是拒算，不能把它当作控制器选出的零力矩。

    // 一行之间可能有多次 2 ms 控制计算。最后一拍的值不能代表整个区间。
    if (result == SP_UPDATED && (s->flags & SP_CALCULATED) && !(s->alarms & SP_ALARM_REF))
    {
        if (window_count == 0u)
        {
            window_min = window_max = s->torque_ref;
            window_sum = 0.0f;
        }
        if (s->torque_ref < window_min) window_min = s->torque_ref;
        if (s->torque_ref > window_max) window_max = s->torque_ref;
        window_sum += s->torque_ref;
        ++window_count;
    }

    // 每个观察到的新接收序号都存一行，即便相邻两帧的 CRC 相同。状态变化也立即记录。
    const uint32_t wire_state = s->wire >> 16;
    if (sequence && s->tick_ms - last_ms < SP_RECORD_MS && s->rx_count == previous_rx &&
        s->flags == previous_flags &&
        wire_state == previous_wire && s->alarms == previous_alarms)
        return;
    if (window_count != 0u)
    {
        s->ref_count = window_count;
        s->ref_min = window_min;
        s->ref_max = window_max;
        s->ref_mean = window_sum / (float)window_count;
        window_count = 0u;
    }
    previous_rx = s->rx_count;
    previous_flags = s->flags;
    previous_wire = wire_state;
    previous_alarms = s->alarms;
    last_ms = s->tick_ms;
    if (++sequence == 0u) ++sequence; // 零永远表示不可读。主机遇到序号倒退会结束本轮。
    volatile SentryPitchSlot_s *slot = &sentry_pitch_ring.slots[(sequence - 1u) % SP_RING_CAPACITY];
    slot->first = 0u;
    slot->last = 0u;
    __atomic_thread_fence(__ATOMIC_SEQ_CST); // 先让探针看到旧槽失效。
    slot->body = *s;
    slot->check = RecordCheck(sequence);
    __atomic_thread_fence(__ATOMIC_SEQ_CST); // 数据完整后才允许读者接受首尾序号。
    slot->last = sequence;
    slot->first = sequence;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    sentry_pitch_ring.committed = sequence;
}
