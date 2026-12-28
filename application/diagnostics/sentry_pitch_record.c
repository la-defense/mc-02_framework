/** @file sentry_pitch_record.c
 * @brief 在不暂停控制任务的情况下发布同一拍数据。探针慢时只覆盖旧槽，绝不等待主机。
 */
#include "sentry_pitch_record.h"
#include "../vision/vision_control.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

_Static_assert(sizeof(float) == 4u && sizeof(SentryPitchSlot_s) == 144u, "pitch record layout");
_Static_assert(offsetof(SentryPitchRing_s, slots) == 32u, "pitch ring header");
_Static_assert(sizeof(SentryPitchRing_s) == 10400u, "pitch DTCM budget");

volatile SentryPitchRing_s sentry_pitch_ring
    __attribute__((section(".imu_trace.sentry_pitch"), aligned(32)));
SentryPitchBody_s sentry_pitch_stage;
SentryMotionSample_s sentry_motion_stage;
volatile SentryMotionLog_s sentry_motion_log
    __attribute__((section(".imu_trace.sentry_motion"), aligned(32)));
static uint32_t cycle, last_ms, sequence, previous_flags, previous_wire, previous_alarms;
static uint32_t previous_rx;
static uint8_t open_cycle;
static uint32_t window_count;
static float window_sum, window_min, window_max;


_Static_assert(sizeof(SentryMotionWindow_s) == 80u, "motion window layout");
_Static_assert(offsetof(SentryMotionLog_s, data) == 64u, "motion header layout");
_Static_assert(sizeof(SentryMotionLog_s) == 1344u, "motion DTCM budget");

static uint32_t motion_session, motion_last_ms;
static uint8_t motion_selected, motion_started, motion_frozen;

/* 上电、接管时先撤掉可读标记。未写完的记录和上电前的 DTCM 内容都不能交给离线工具。 */
static void MotionInvalidate(void)
{
    sentry_motion_log.magic = 0u;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    motion_started = motion_frozen = 0u;
}

static void MotionStart(const SentryPitchBody_s *s)
{
    volatile SentryMotionLog_s *log = &sentry_motion_log;
    if (++motion_session == 0u) ++motion_session;
    log->version = 1u;
    log->bytes = sizeof(*log);
    log->capacity = SM_WINDOWS;
    log->period_ms = SM_PERIOD_MS;
    log->session = motion_session;
    log->generation = s->generation;
    log->start_ms = motion_last_ms = s->calc_ms;
    log->windows = log->samples = 0u;
    for (uint32_t i = 0u; i < SM_WINDOWS; ++i)
        log->data[i] = (SentryMotionWindow_s){0}; // 不留下上一段较长试验的尾部。
    motion_started = 1u;
}

/* 只在结束时计算一次字节校验。统计区不保存指针，布局由上面的断言和解码测试共同约束。 */
static void MotionFreeze(const SentryPitchBody_s *s, uint32_t reason)
{
    volatile SentryMotionLog_s *log = &sentry_motion_log;
    log->stop_ms = s->tick_ms;
    log->reason = reason;
    log->alarms = s->alarms;
    log->flags = s->flags;
    log->wire = s->wire;
    const volatile unsigned char *bytes = (const volatile unsigned char *)log;
    uint32_t check = 2166136261u;
    for (size_t i = sizeof(log->magic); i < sizeof(*log); ++i)
    {
        if (i >= offsetof(SentryMotionLog_s, check) && i < offsetof(SentryMotionLog_s, data)) continue;
        check = (check ^ bytes[i]) * 16777619u;
    }
    log->check = check;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    log->magic = SM_MAGIC;
    motion_frozen = 1u;
}

/* 小轴的观测和俯仰的观测来自各自控制器实际使用的 IMU。序号不同时另计，不能冒充同时采样。 */
static uint8_t MotionValid(const SentryPitchBody_s *s, const SentryMotionSample_s *m)
{
    const uint32_t required = SP_RC | SP_READY | SP_HAS_FRAME | SP_ONLINE | SP_LEGAL | SP_AFTER_GATE |
        SP_ENABLE | SP_SAFETY | SP_HEALTHY | SP_PUBLISHED | SP_IMU | SP_CALCULATED | SP_ACCEPTED;
    const uint32_t rejected = SP_ABOVE | SP_INHIBIT | SP_WAIT_DM | SP_REVOKED | SP_FRICTION | SP_GIMBAL_ONLY;
    const uint32_t mode = (s->wire >> 16) & 3u;
    return (s->flags & required) == required && !(s->flags & rejected) && !s->alarms &&
        (mode == 1u || mode == 2u) && ((s->wire >> 22) & 3u) == 2u &&
        s->tick_ms - s->last_rx_ms <= VISION_CONTROL_MAX_AGE_MS &&
        s->imu_sequence && m->imu_sequence && isfinite(m->yaw_goal_deg) && isfinite(m->yaw_deg) &&
        isfinite(s->goal_deg) && isfinite(s->angle_deg) && isfinite(m->mini_deg) &&
        fabsf(m->mini_deg) <= 80.0f && fabsf(m->big_raw) <= 6000.01f && fabsf(m->mini_raw) <= 6000.01f &&
        isfinite(m->wheel_v2) && m->wheel_v2 >= 0.0f && isfinite(m->wheel_wz);
}

static void MotionAdd(const SentryPitchBody_s *s, const SentryMotionSample_s *m, uint32_t gap)
{
    volatile SentryMotionLog_s *log = &sentry_motion_log;
    const uint32_t index = (s->calc_ms - log->start_ms) / SM_PERIOD_MS;
    volatile SentryMotionWindow_s *w = &log->data[index % SM_WINDOWS];
    if (index == log->windows)
    {
        *w = (SentryMotionWindow_s){.first_ms = s->calc_ms, .yaw_low = m->yaw_goal_deg,
            .yaw_high = m->yaw_goal_deg, .pitch_low = s->goal_deg, .pitch_high = s->goal_deg};
        ++log->windows;
    }
    motion_last_ms = w->last_ms = s->calc_ms;
    ++w->count;
    ++log->samples;
    if (gap > w->max_gap_ms) w->max_gap_ms = (uint16_t)gap;
    if (s->imu_sequence != m->imu_sequence) ++w->split_imu;
    if (m->yaw_motion) ++w->yaw_motion;
    if (m->pitch_motion) ++w->pitch_motion;
    if (fabsf(m->big_raw) >= 5999.9f) ++w->big_sat;
    if (fabsf(m->mini_raw) >= 5999.9f) ++w->mini_sat;
    if (fabsf(s->torque_ref) >= 3.5999f) ++w->pitch_sat;

    const float yaw = m->yaw_deg - m->yaw_goal_deg;
    const float pitch = s->angle_deg - s->goal_deg;
    w->yaw_sum2 += yaw * yaw;
    w->pitch_sum2 += pitch * pitch;
    w->yaw_peak = fmaxf(w->yaw_peak, fabsf(yaw));
    w->pitch_peak = fmaxf(w->pitch_peak, fabsf(pitch));
    w->mini_peak = fmaxf(w->mini_peak, fabsf(m->mini_deg));
    w->yaw_low = fminf(w->yaw_low, m->yaw_goal_deg);
    w->yaw_high = fmaxf(w->yaw_high, m->yaw_goal_deg);
    w->pitch_low = fminf(w->pitch_low, s->goal_deg);
    w->pitch_high = fmaxf(w->pitch_high, s->goal_deg);
    w->wheel_v2 += m->wheel_v2;
    w->wheel_wz2 += m->wheel_wz * m->wheel_wz;
    w->big_sum2 += m->big_raw * m->big_raw;
    w->mini_sum2 += m->mini_raw * m->mini_raw;
    w->torque_sum2 += s->torque_ref * s->torque_ref;
}

/* 只记录连续视觉联动。显式释放、断流、失效分别冻结，之后的手动拍不覆盖统计。 */
static void MotionFinish(const SentryPitchBody_s *s)
{
    if (!(s->flags & SP_SELECTED))
    {
        if (motion_started && !motion_frozen)
        {
            const uint32_t ready = SP_RC | SP_ONLINE | SP_HAS_FRAME | SP_HEALTHY | SP_SAFETY;
            const uint8_t release = !s->alarms && (s->flags & ready) == ready && !(s->flags & SP_REVOKED) &&
                ((s->wire >> 16) & 3u) == 0u && s->tick_ms - s->last_rx_ms <= VISION_CONTROL_MAX_AGE_MS;
            MotionFreeze(s, release ? SM_RELEASE : SM_LOST);
        }
        motion_selected = 0u;
        return;
    }
    if (!motion_selected)
    {
        MotionInvalidate();
        motion_selected = 1u;
    }
    if (motion_frozen) return;
    if (!MotionValid(s, &sentry_motion_stage) ||
        (motion_started && (s->generation != sentry_motion_log.generation || (s->flags & SP_INITIAL))))
    {
        if (motion_started) MotionFreeze(s, SM_INVALID);
        return; // 首次真正更新前允许等待新鲜输入，开始后则不跨过断点。
    }
    if (!(s->flags & SP_UPDATED)) return; // 初始化和同毫秒重复调用均不计样本。
    const uint32_t gap = motion_started ? s->calc_ms - motion_last_ms : 0u;
    if (motion_started && (!gap || gap > SM_MAX_GAP_MS || s->calc_ms - sentry_motion_log.start_ms < gap))
    {
        MotionFreeze(s, SM_GAP);
        return;
    }
    if (!motion_started) MotionStart(s);
    MotionAdd(s, &sentry_motion_stage, gap);
}

void SentryPitchReset(void)
{
    MotionInvalidate();
    motion_selected = 0u;
    motion_session = 0u;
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
    sentry_motion_stage = (SentryMotionSample_s){0};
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

    MotionFinish(s); // 每一拍都要统计，不能在下面 20 ms 的抽样判断之后才记。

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
