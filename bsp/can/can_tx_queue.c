/** @file can_tx_queue.c
 * @brief 生产队列的批量帧组服务；HAL与RTOS留在调用方，不把硬件接受当作完成。
 */
#include "can_tx_queue.h"

static int Find(const CANTxQueue *q,uint32_t id)
{
    if (!q || !q->scheduler.initialized || !id) return -1;
    for (unsigned i=0u;i<CAN_TX_RESULT_HISTORY;++i)
        if (q->scheduler.results[i].used && q->scheduler.results[i].request_id==id) return (int)i;
    return -1;
}
uint8_t CANTxQueueInit(CANTxQueue *q,uint8_t bus,const CAN_TxBusConfig_t *config)
{
    if (!q || bus>2u || !CANTxConfigValid(config)) return 0u;
    memset(q,0,sizeof(*q));
    q->bus_index=bus;
    q->scheduler.config=*config;
    q->scheduler.next_request_id=1u;
    q->scheduler.active_queue_index=CAN_TX_INVALID_RESULT_INDEX;
    memset(q->scheduler.hw_result,CAN_TX_INVALID_RESULT_INDEX,sizeof(q->scheduler.hw_result));
    q->scheduler.initialized=1u;
    return 1u;
}
CAN_TxSubmitStatus_t CANTxQueueSubmit(CANTxQueue *q,const void *source,const CAN_TxFrame_t *frames,
    size_t count,CAN_TxPriority_t priority,uint32_t now,uint32_t expiry,uint32_t *id)
{
    if (!q || !q->scheduler.initialized || !frames || !id || !count || count>CAN_TX_MAX_BATCH_FRAMES ||
        priority<CAN_TX_PRIORITY_URGENT || priority>CAN_TX_PRIORITY_BACKGROUND || !CANTxRequestDeadlineValid(expiry-now))
        return CAN_TX_SUBMIT_INVALID;
    if (q->ownership_uncertain) return CAN_TX_SUBMIT_NOT_READY; // 已接受帧归属不明时，不能继续提交。
    for (size_t i=0u;i<count;++i)
        if (!CANFrameValid(&frames[i])) return CAN_TX_SUBMIT_INVALID; // 全组先校验，拒绝时不复制半包。
    CANTxScheduler_t *s=&q->scheduler;
    CANTxExpireQueue(s,now); // 满队列判断前释放已经过期的软件项。
    int at=CANTxFindFreeQueueSlot(s);
    if (at<0 || s->queued_count>=s->config.queue_capacity) { s->stats.rejected++; return CAN_TX_SUBMIT_FULL; }
    int ri=CANTxAllocateResult(s); // 仍被队列或硬件引用的结果槽不得复用。
    if (ri<0) { s->stats.rejected++; return CAN_TX_SUBMIT_FULL; }
    CANQueuedRequest_t *entry=&s->queue[at];
    memset(entry,0,sizeof(*entry));
    entry->used=1u; entry->frame_count=(uint8_t)count; entry->result_index=(uint8_t)ri;
    entry->priority=(uint8_t)priority; entry->interruptible=1u;
    entry->expiry_ms=expiry; entry->source=source; // 保存原截止时间和长期来源，不保留帧指针。
    for (size_t i=0u;i<count;++i) CANTxCopyFrame(&entry->frames[i],&frames[i]);
    CANTxResultSlot_t *result=&s->results[ri];
    result->frame_count=(uint8_t)count; result->state=CAN_TX_RESULT_QUEUED;
    q->result_expiry[ri]=expiry; // 软件队列释放后仍检查未完成硬件帧的期限。
    *id=CANTxAllocateRequestId(s,q->bus_index,(uint8_t)ri);
    s->queued_count++; s->stats.submitted++;
    CANTxUpdateQueueStats(s);
    return CAN_TX_SUBMIT_ACCEPTED;
}
void CANTxQueueProcess(CANTxQueue *q,uint32_t now,CANTxStart start,void *context,
    CAN_TxCheckStartFn_t check,void *check_context)
{
    if (!q || !q->scheduler.initialized || !start || q->ownership_uncertain) return;
    CANTxScheduler_t *s=&q->scheduler;
    CANTxQueueExpire(q,now);
    uint8_t at=s->active_queue_index;
    if (at!=CAN_TX_INVALID_RESULT_INDEX && !s->queue[at].used) at=CAN_TX_INVALID_RESULT_INDEX;
    if (at!=CAN_TX_INVALID_RESULT_INDEX) {
        for (unsigned i=0u;i<CAN_TX_MAX_QUEUE_ITEMS;++i)
            if (s->queue[i].used && !s->queue[i].active && s->queue[i].priority<s->queue[at].priority) {
                CANTxSetTerminal(s,s->queue[at].result_index,CAN_TX_RESULT_FAILED); // 高优先级打断后放弃余片。
                CANTxReleaseQueueSlot(s,at);
                at=CAN_TX_INVALID_RESULT_INDEX;
                break;
            }
    }
    uint8_t already_active=at!=CAN_TX_INVALID_RESULT_INDEX;
    if (!already_active) at=CANTxSelectNextRequest(s,now); // 优先级相同按剩余期限选择。
    if (at==CAN_TX_INVALID_RESULT_INDEX) return;
    CANQueuedRequest_t *entry=&s->queue[at];
    CANTxResultSlot_t *result=&s->results[entry->result_index];
    if (CANTxStateTerminal(result->state)) { CANTxReleaseQueueSlot(s,at); return; }
    if (check && !check(check_context)) {
        if (!already_active) {
            entry->active=0u; s->active_queue_index=CAN_TX_INVALID_RESULT_INDEX; result->state=CAN_TX_RESULT_QUEUED;
        }
        return; // 本轮没有发送预算，保留原期限，不消费一帧。
    }
    CANQueuedFrame_t *stored=&entry->frames[entry->next_frame];
    CAN_TxFrame_t frame={stored->identifier,(CAN_TxIdType_t)stored->id_type,stored->data,stored->length};
    uint8_t slot=CAN_TX_INVALID_RESULT_INDEX;
    int status=start(context,&frame,entry->expiry_ms,&slot);
    if (status<=0) {
        if (status<0) { s->stats.hal_rejected++; result->last_hal_error=(uint32_t)(-status); }
        else s->stats.fifo_busy++;
        if (++entry->attempts>=CAN_TX_ATTEMPTS_TOTAL) {
            CANTxSetTerminal(s,entry->result_index,CAN_TX_RESULT_FAILED); CANTxReleaseQueueSlot(s,at);
        } else {
            s->stats.retries++;
            if (!entry->next_frame) { entry->active=0u; s->active_queue_index=CAN_TX_INVALID_RESULT_INDEX; result->state=CAN_TX_RESULT_QUEUED; }
        }
        return; // 只重试尚未被硬件接受的帧。
    }
    result->accepted_frames++; result->pending_hw++;
    entry->next_frame++; entry->attempts=0u;
    if (slot>=CAN_TX_MAX_HW_BUFFERS || s->hw_result[slot]!=CAN_TX_INVALID_RESULT_INDEX) {
        q->ownership_uncertain=1u; // 不能再次发送已经接受的帧；保留pending使结果槽不能复用。
        result->last_hal_error=1u;
        CANTxSetTerminal(s,entry->result_index,CAN_TX_RESULT_FAILED); CANTxReleaseQueueSlot(s,at);
        return;
    }
    s->hw_result[slot]=entry->result_index; // 调用方必须确保完成通知不能抢先重入。
    if (entry->next_frame==entry->frame_count) {
        result->state=CAN_TX_RESULT_IN_FLIGHT;
        CANTxReleaseQueueSlot(s,at); // 只释放软件组，完成记录仍由硬件位置引用。
    } else result->state=CAN_TX_RESULT_ACTIVE;
}
void CANTxQueueNotify(CANTxQueue *q,uint8_t slot,uint8_t success,uint32_t error)
{
    if (q) (void)CANTxNotifySlot(&q->scheduler,slot,success,error);
}

uint8_t CANTxQueueGet(const CANTxQueue *q,uint32_t id,CAN_TxResult_t *out)
{
    int ri=Find(q,id);
    if (ri<0 || !out) return 0u;
    const CANTxResultSlot_t *r=&q->scheduler.results[ri];
    *out=(CAN_TxResult_t){r->request_id,r->state,r->frame_count,r->accepted_frames,r->completed_frames,r->pending_hw,r->last_hal_error};
    return 1u;
}
uint8_t CANTxQueueCancel(CANTxQueue *q,uint32_t id)
{
    int ri=Find(q,id);
    if (ri<0) return 0u;
    for (unsigned i=0u;i<CAN_TX_MAX_QUEUE_ITEMS;++i)
        if (q->scheduler.queue[i].used && q->scheduler.queue[i].result_index==ri) {
            CANTxSetTerminal(&q->scheduler,(uint8_t)ri,CAN_TX_RESULT_CANCELLED);
            CANTxReleaseQueueSlot(&q->scheduler,(uint8_t)i);
            return 1u;
        }
    return 0u; // 已全部交给硬件时只能等待真实完成/中止，不能声称撤回成功。
}
void CANTxQueueCancelAll(CANTxQueue *q)
{
    if (!q) return;
    CANTxCancelQueued(&q->scheduler);
    for (unsigned i=0u;i<CAN_TX_RESULT_HISTORY;++i)
        if (q->scheduler.results[i].used && q->scheduler.results[i].pending_hw)
            CANTxSetTerminal(&q->scheduler,(uint8_t)i,CAN_TX_RESULT_CANCELLED);
}

void CANTxQueueExpire(CANTxQueue *q,uint32_t now)
{
    if (!q || !q->scheduler.initialized) return;
    CANTxScheduler_t *s=&q->scheduler;
    CANTxExpireQueue(s,now);
    for (unsigned i=0u;i<CAN_TX_RESULT_HISTORY;++i)
        if (s->results[i].used && !CANTxStateTerminal(s->results[i].state) &&
            (int32_t)(now-q->result_expiry[i])>=0)
            CANTxSetTerminal(s,(uint8_t)i,CAN_TX_RESULT_EXPIRED); // 期限到了也不伪造硬件已归还。
}
