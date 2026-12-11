/** @file can_tx_queue_internal.h
 * @brief 从原bsp_can.c提取的生产队列存储与纯C选择规则；旧H723与双平台后端共用。
 * @note 仅实现层包含；调用者必须串行访问或持有原有临界区。
 */
#ifndef MC02_CAN_TX_QUEUE_INTERNAL_H
#define MC02_CAN_TX_QUEUE_INTERNAL_H
#include "can_tx.h"
#include <string.h>
#include <limits.h>
#define CAN_TX_RESULT_HISTORY 32u
#define CAN_TX_PERIODIC_STREAMS 16u
#define CAN_TX_MAX_HW_BUFFERS 16u
#define CAN_TX_ATTEMPTS_TOTAL 4u /* 首次尝试加用户选择的最多3次未接受重试。 */
#define CAN_TX_INVALID_RESULT_INDEX 0xffu

typedef struct
{
    uint32_t identifier;
    uint8_t id_type;
    uint8_t length;
    uint8_t data[8];
} CANQueuedFrame_t;

typedef struct
{
    uint8_t used;
    uint8_t periodic;
    uint8_t active;
    uint8_t frame_count;
    uint8_t next_frame;
    uint8_t attempts;
    uint8_t result_index;
    uint8_t priority;
    uint8_t interruptible;
    uint32_t expiry_ms;
    const void *source;
    uint32_t key;
    CAN_TxPeriodicPrepareFn_t periodic_prepare;
    CANQueuedFrame_t frames[CAN_TX_MAX_BATCH_FRAMES];
} CANQueuedRequest_t;

typedef struct
{
    uint8_t used;
    uint8_t pending_hw;
    uint8_t accepted_frames;
    uint8_t completed_frames;
    uint8_t frame_count;
    uint32_t request_id;
    CAN_TxResultState_t state;
    uint32_t last_hal_error;
} CANTxResultSlot_t;

typedef struct
{
    uint8_t used;
    const void *source;
    uint32_t key;
    uint16_t frame_bits;
    uint32_t period_us;
} CANPeriodicReservation_t;

typedef struct
{
    uint8_t initialized;
    CAN_TxBusConfig_t config;
    CANQueuedRequest_t queue[CAN_TX_MAX_QUEUE_ITEMS];
    CANTxResultSlot_t results[CAN_TX_RESULT_HISTORY];
    CANPeriodicReservation_t reservations[CAN_TX_PERIODIC_STREAMS];
    uint8_t hw_result[CAN_TX_MAX_HW_BUFFERS];
    uint8_t active_queue_index;
    uint32_t next_request_id;
    uint16_t result_cursor;
    uint16_t queued_count;
    uint16_t periodic_reserved_permille;
    CAN_TxSchedulerStats_t stats;
} CANTxScheduler_t;

static inline uint8_t CANFrameValid(const CAN_TxFrame_t *frame)
{
    if (frame == NULL || frame->length > 8u || (frame->length != 0u && frame->data == NULL))
        return 0u;
    if (frame->identifier_type == CAN_TX_ID_STANDARD)
        return (uint8_t)(frame->identifier <= 0x7ffu);
    if (frame->identifier_type == CAN_TX_ID_EXTENDED)
        return (uint8_t)(frame->identifier <= 0x1fffffffu);
    return 0u;
}

static inline uint16_t CANTxFrameBits(CAN_TxIdType_t identifier_type, uint8_t data_length)
{
    if (data_length > 8u)
        return 0u;

    uint32_t stuffable_bits;
    if (identifier_type == CAN_TX_ID_STANDARD)
        stuffable_bits = 34u + 8u * data_length;
    else if (identifier_type == CAN_TX_ID_EXTENDED)
        stuffable_bits = 54u + 8u * data_length;
    else
        return 0u;

    /* 固定部分含 CRC/ACK/帧间隔；可填充部分按每连续4位插入一位保守估算。 */
    return (uint16_t)(stuffable_bits + 14u + (stuffable_bits - 1u) / 4u);
}

static inline uint32_t CANTxReservationPermille(const CANTxScheduler_t *scheduler,
                                        const CANPeriodicReservation_t *replacement,
                                        uint8_t replacement_index)
{
    uint64_t total_permille = 0u;
    for (uint8_t i = 0u; i < CAN_TX_PERIODIC_STREAMS; ++i)
    {
        const CANPeriodicReservation_t *entry = &scheduler->reservations[i];
        if (i == replacement_index && replacement != NULL)
            entry = replacement;
        if (entry->used == 0u)
            continue;

        const uint64_t numerator = (uint64_t)entry->frame_bits * 1000000000ull;
        const uint64_t denominator = (uint64_t)entry->period_us *
                                     scheduler->config.nominal_bitrate_bps;
        if (denominator == 0u)
            return UINT32_MAX;
        /* 用商和余数向上取整，避免高位速率配置下 numerator+denominator 溢出。 */
        total_permille += numerator / denominator +
                          (numerator % denominator != 0u ? 1u : 0u);
        if (total_permille > UINT32_MAX)
            return UINT32_MAX;
    }
    return (uint32_t)total_permille;
}

static inline int CANFindPeriodicReservation(const CANTxScheduler_t *scheduler,
                                      const void *source, uint32_t key)
{
    for (uint8_t i = 0u; i < CAN_TX_PERIODIC_STREAMS; ++i)
    {
        if (scheduler->reservations[i].used != 0u &&
            scheduler->reservations[i].source == source &&
            scheduler->reservations[i].key == key)
            return (int)i;
    }
    return -1;
}

static inline int CANTxFindFreeQueueSlot(const CANTxScheduler_t *scheduler)
{
    for (uint8_t i = 0u; i < CAN_TX_MAX_QUEUE_ITEMS; ++i)
        if (scheduler->queue[i].used == 0u)
            return (int)i;
    return -1;
}

static inline int CANTxFindPeriodicQueueSlot(const CANTxScheduler_t *scheduler,
                                     const void *source, uint32_t key)
{
    for (uint8_t i = 0u; i < CAN_TX_MAX_QUEUE_ITEMS; ++i)
    {
        const CANQueuedRequest_t *entry = &scheduler->queue[i];
        if (entry->used != 0u && entry->periodic != 0u &&
            entry->source == source && entry->key == key)
            return (int)i;
    }
    return -1;
}

static inline int CANTxAllocateResult(CANTxScheduler_t *scheduler)
{
    for (uint8_t attempt = 0u; attempt < CAN_TX_RESULT_HISTORY; ++attempt)
    {
        uint8_t index = (uint8_t)((scheduler->result_cursor + attempt) % CAN_TX_RESULT_HISTORY);
        CANTxResultSlot_t *result = &scheduler->results[index];
        uint8_t queued_reference = 0u;
        // 中断可能先标记失败，任务稍后才清理该组；期间结果槽仍被队列引用。
        if (result->used && result->pending_hw == 0u &&
            (result->state == CAN_TX_RESULT_COMPLETE || result->state == CAN_TX_RESULT_FAILED ||
             result->state == CAN_TX_RESULT_EXPIRED || result->state == CAN_TX_RESULT_CANCELLED ||
             result->state == CAN_TX_RESULT_SUPERSEDED))
            for (uint8_t q = 0u; q < CAN_TX_MAX_QUEUE_ITEMS; ++q)
                if (scheduler->queue[q].used && scheduler->queue[q].result_index == index) queued_reference = 1u;
        if (result->used == 0u ||
            ((result->state == CAN_TX_RESULT_COMPLETE || result->state == CAN_TX_RESULT_FAILED ||
              result->state == CAN_TX_RESULT_EXPIRED || result->state == CAN_TX_RESULT_CANCELLED ||
              result->state == CAN_TX_RESULT_SUPERSEDED) && result->pending_hw == 0u && !queued_reference))
        {
            scheduler->result_cursor = (uint16_t)((index + 1u) % CAN_TX_RESULT_HISTORY);
            memset(result, 0, sizeof(*result));
            result->used = 1u;
            return index;
        }
    }
    return -1;
}

static inline uint32_t CANTxNextRequestId(CANTxScheduler_t *scheduler, uint8_t bus_index)
{
    uint32_t sequence = scheduler->next_request_id++ & 0x3fffffffu;
    if (sequence == 0u)
        sequence = scheduler->next_request_id++ & 0x3fffffffu;
    if ((scheduler->next_request_id & 0x3fffffffu) == 0u)
        scheduler->next_request_id = 1u;
    return ((uint32_t)(bus_index + 1u) << 30u) | sequence;
}

static inline void CANTxSetTerminal(CANTxScheduler_t *scheduler, uint8_t result_index,
                             CAN_TxResultState_t state)
{
    CANTxResultSlot_t *result = &scheduler->results[result_index];
    if (result->state == CAN_TX_RESULT_COMPLETE || result->state == CAN_TX_RESULT_FAILED ||
        result->state == CAN_TX_RESULT_EXPIRED || result->state == CAN_TX_RESULT_CANCELLED ||
        result->state == CAN_TX_RESULT_SUPERSEDED)
        return;

    result->state = state;
    switch (state)
    {
    case CAN_TX_RESULT_COMPLETE: scheduler->stats.completed++; break;
    case CAN_TX_RESULT_FAILED: scheduler->stats.failed++; break;
    case CAN_TX_RESULT_EXPIRED: scheduler->stats.expired++; break;
    case CAN_TX_RESULT_CANCELLED: scheduler->stats.cancelled++; break;
    case CAN_TX_RESULT_SUPERSEDED: scheduler->stats.superseded++; break;
    default: break;
    }
}

static inline void CANTxUpdateQueueStats(CANTxScheduler_t *scheduler)
{
    scheduler->stats.queued = scheduler->queued_count;
    if (scheduler->queued_count > scheduler->stats.queue_peak)
        scheduler->stats.queue_peak = scheduler->queued_count;
    scheduler->stats.periodic_reserved_permille = scheduler->periodic_reserved_permille;
}

static inline uint8_t CANTxConfigValid(const CAN_TxBusConfig_t *config)
{
    return (uint8_t)(config != NULL && config->queue_capacity > 0u &&
                     config->queue_capacity <= CAN_TX_MAX_QUEUE_ITEMS &&
                     config->utilization_limit_permille > 0u &&
                     config->utilization_limit_permille <= 1000u &&
                     config->nominal_bitrate_bps > 0u);
}

static inline uint8_t CANTxRequestDeadlineValid(uint32_t deadline_ms)
{
    return (uint8_t)(deadline_ms > 0u && deadline_ms <= (uint32_t)INT32_MAX);
}

static inline int CANTxFindFreeReservation(const CANTxScheduler_t *scheduler)
{
    for (uint8_t i = 0u; i < CAN_TX_PERIODIC_STREAMS; ++i)
        if (scheduler->reservations[i].used == 0u)
            return (int)i;
    return -1;
}

static inline void CANTxCopyFrame(CANQueuedFrame_t *destination, const CAN_TxFrame_t *source)
{
    destination->identifier = source->identifier;
    destination->id_type = (uint8_t)source->identifier_type;
    destination->length = source->length;
    memset(destination->data, 0, sizeof(destination->data));
    if (source->length != 0u)
        memcpy(destination->data, source->data, source->length);
}

static inline uint32_t CANTxAllocateRequestId(CANTxScheduler_t *scheduler, uint8_t bus_index,
                                      uint8_t result_index)
{
    uint32_t id = CANTxNextRequestId(scheduler, bus_index);
    CANTxResultSlot_t *result = &scheduler->results[result_index];
    result->request_id = id;
    return id;
}

static inline uint8_t CANTxStateTerminal(CAN_TxResultState_t state)
{
    return (uint8_t)(state == CAN_TX_RESULT_COMPLETE || state == CAN_TX_RESULT_FAILED ||
                     state == CAN_TX_RESULT_EXPIRED || state == CAN_TX_RESULT_CANCELLED ||
                     state == CAN_TX_RESULT_SUPERSEDED);
}

static inline void CANTxReleaseQueueSlot(CANTxScheduler_t *scheduler, uint8_t queue_index)
{
    memset(&scheduler->queue[queue_index], 0, sizeof(scheduler->queue[queue_index]));
    if (scheduler->queued_count > 0u)
        scheduler->queued_count--;
    if (scheduler->active_queue_index == queue_index)
        scheduler->active_queue_index = CAN_TX_INVALID_RESULT_INDEX;
    CANTxUpdateQueueStats(scheduler);
}

static inline void CANTxCancelQueued(CANTxScheduler_t *scheduler)
{
    for (uint8_t index = 0u; index < CAN_TX_MAX_QUEUE_ITEMS; ++index)
    {
        if (scheduler->queue[index].used == 0u) continue; // 空槽不影响计数和请求状态。
        CANTxSetTerminal(scheduler, scheduler->queue[index].result_index, CAN_TX_RESULT_CANCELLED); // 告诉请求者剩余部分已取消。
        CANTxReleaseQueueSlot(scheduler, index); // 删除软件副本，不能在重启后继续提交。
    }
}

static inline uint8_t CANTxRequestExpired(const CANQueuedRequest_t *queued, uint32_t now)
{
    return (uint8_t)((uint32_t)(now - queued->expiry_ms) < 0x80000000u);
}

static inline void CANTxExpireQueue(CANTxScheduler_t *scheduler, uint32_t now)
{
    for (uint8_t i = 0u; i < CAN_TX_MAX_QUEUE_ITEMS; ++i)
    {
        CANQueuedRequest_t *queued = &scheduler->queue[i];
        if (queued->used != 0u && CANTxRequestExpired(queued, now) != 0u)
        {
            CANTxSetTerminal(scheduler, queued->result_index, CAN_TX_RESULT_EXPIRED);
            CANTxReleaseQueueSlot(scheduler, i);
        }
    }
}

static inline uint8_t CANTxSelectNextRequest(CANTxScheduler_t *scheduler, uint32_t now)
{
    uint8_t selected = CAN_TX_INVALID_RESULT_INDEX;
    uint32_t selected_remaining = UINT32_MAX;

    for (uint8_t i = 0u; i < CAN_TX_MAX_QUEUE_ITEMS; ++i)
    {
        CANQueuedRequest_t *queued = &scheduler->queue[i];
        if (queued->used == 0u)
            continue;
        if (CANTxRequestExpired(queued, now) != 0u)
            continue;
        if (queued->active != 0u)
            continue;

        const uint32_t remaining = queued->expiry_ms - now;
        if (selected == CAN_TX_INVALID_RESULT_INDEX ||
            queued->priority < scheduler->queue[selected].priority ||
            (queued->priority == scheduler->queue[selected].priority &&
             remaining < selected_remaining))
        {
            selected = i;
            selected_remaining = remaining;
        }
    }

    if (selected != CAN_TX_INVALID_RESULT_INDEX)
    {
        scheduler->queue[selected].active = 1u;
        scheduler->active_queue_index = selected;
        scheduler->results[scheduler->queue[selected].result_index].state = CAN_TX_RESULT_ACTIVE;
    }
    return selected;
}
// 旧H723中断和跨平台轮询共用同一个完成归还顺序。
static inline uint8_t CANTxNotifySlot(CANTxScheduler_t *s,uint8_t slot,uint8_t success,uint32_t error)
{
    if (slot>=CAN_TX_MAX_HW_BUFFERS) return 0u;
    uint8_t ri=s->hw_result[slot];
    s->hw_result[slot]=CAN_TX_INVALID_RESULT_INDEX; // 先解除位置引用，重复通知不再命中。
    if (ri>=CAN_TX_RESULT_HISTORY || !s->results[ri].used) return 0u;
    CANTxResultSlot_t *r=&s->results[ri];
    if (r->pending_hw) r->pending_hw--; // 已接受的在途数只在真实结束时减少。
    if (success) r->completed_frames++;
    else { r->last_hal_error=error; CANTxSetTerminal(s,ri,CAN_TX_RESULT_FAILED); }
    if (!CANTxStateTerminal(r->state) && r->accepted_frames==r->frame_count &&
        r->completed_frames==r->frame_count && !r->pending_hw)
        CANTxSetTerminal(s,ri,CAN_TX_RESULT_COMPLETE); // 取消/过期不能被迟到完成恢复成成功。
    return 1u;
}

#endif
