/** @file platform_can_bench.c
 * @brief PlatformCan批量接口的双平台后端；任务临界区保护共享队列，不伪造硬件完成回调。
 */
#include "bench_can_service.h"
#include "../can/can_tx_queue.h"
#include "platform_sync.h"
static CANTxQueue queue;
static DualBench *owner;
static PlatformCanBus_t bound;
static uint32_t generation,paused;

uint8_t BenchCanInit(DualBench *bench)
{
    if (!bench || (bench->diagnostics.role!=1u && bench->diagnostics.role!=2u)) return 0u;
    bound=bench->diagnostics.role==1u ? PLATFORM_CAN_BUS_2:PLATFORM_CAN_BUS_1;
    const CAN_TxBusConfig_t config={16u,800u,1000000u};
    if (!CANTxQueueInit(&queue,(uint8_t)(bound-1u),&config)) return 0u;
    BenchCanRxInit(bound); // 调度器启动前声明本板唯一总线及固定接收资源。
    owner=bench; generation=bench->peer_generation; paused=bench->tx_paused;
    return 1u;
}
void BenchCanCheckSession(void)
{
    PlatformTaskCriticalEnter();
    if (owner && (generation!=owner->peer_generation || paused!=owner->tx_paused)) {
        CANTxQueueCancelAll(&queue); // 只取消旧软件组，硬件pending仍保留到真实结束。
        BenchBoardAbortPending();
        generation=owner->peer_generation; paused=owner->tx_paused;
    }
    PlatformTaskCriticalExit();
}
CAN_TxSubmitStatus_t PlatformCanSubmitBatchUntil(PlatformCanBus_t bus,const void *source,
    const CAN_TxFrame_t *frames,size_t count,CAN_TxPriority_t priority,uint32_t expiry,uint32_t *id)
{
    if (!BenchBoardIsTask()) return CAN_TX_SUBMIT_CONTEXT;
    PlatformTaskCriticalEnter(); // 所有任务共用同一队列，检查与复制保持在同一短临界区。
    if (!owner || bus!=bound || owner->tx_paused) { PlatformTaskCriticalExit(); return CAN_TX_SUBMIT_NOT_READY; }
    BenchCanCheckSession(); // 不能先加入新组，再清理上个会话的队列。
    CAN_TxSubmitStatus_t result=CANTxQueueSubmit(&queue,source,frames,count,priority,BenchBoardNow(),expiry,id);
    PlatformTaskCriticalExit();
    return result;
}
CAN_TxSubmitStatus_t PlatformCanSubmitBatch(PlatformCanBus_t bus,const void *source,
    const CAN_TxFrame_t *frames,size_t count,CAN_TxPriority_t priority,uint32_t deadline,uint32_t *id)
{
    if (!deadline || deadline>INT32_MAX) return CAN_TX_SUBMIT_INVALID;
    return PlatformCanSubmitBatchUntil(bus,source,frames,count,priority,BenchBoardNow()+deadline,id);
}
CAN_TxSubmitStatus_t PlatformCanSubmitOneShot(PlatformCanBus_t bus,const void *source,
    const CAN_TxFrame_t *frame,CAN_TxPriority_t priority,uint32_t deadline,uint32_t *id)
{
    return PlatformCanSubmitBatch(bus,source,frame,1u,priority,deadline,id);
}
uint8_t PlatformCanGetRequest(uint32_t id,CAN_TxResult_t *out)
{
    if (!BenchBoardIsTask() || !owner) return 0u;
    PlatformTaskCriticalEnter();
    uint8_t found=CANTxQueueGet(&queue,id,out);
    PlatformTaskCriticalExit();
    return found;
}
uint8_t PlatformCanCancelRequest(uint32_t id)
{
    if (!BenchBoardIsTask() || !owner) return 0u;
    PlatformTaskCriticalEnter();
    uint8_t cancelled=CANTxQueueCancel(&queue,id);
    PlatformTaskCriticalExit();
    return cancelled;
}
static int Start(void *context,const CAN_TxFrame_t *frame,uint32_t expiry,uint8_t *slot)
{
    (void)context;
    if (frame->identifier_type!=CAN_TX_ID_STANDARD || frame->length>8u) return -1;
    DualBenchFrame copy={.id=(uint16_t)frame->identifier,.length=frame->length,.expiry_ms=expiry};
    if (frame->length) memcpy(copy.data,frame->data,frame->length);
    int status=BenchBoardSendUntil(&copy,expiry,slot);
    if (status>0) owner->diagnostics.can_frames_accepted++; // 接受只在实际后端返回成功后累计。
    return status;
}
uint8_t PlatformCanProcessTxBus(PlatformCanBus_t bus,CAN_TxCheckStartFn_t check,void *context)
{
    if (!owner || bus!=bound || !BenchBoardIsTask()) return 0u;
    PlatformTaskCriticalEnter();
    uint32_t now=BenchBoardNow();
    CANTxQueueExpire(&queue,now); // 已知硬件繁忙时也不能给排队来源续期。
    if (!owner->tx_paused && !BenchBoardTxBusy())
        CANTxQueueProcess(&queue,now,Start,NULL,check,context);
    PlatformTaskCriticalExit();
    return 1u;
}
void BenchCanService(uint32_t now)
{
    if (!owner || !BenchBoardIsTask()) return;
    PlatformTaskCriticalEnter();
    BenchCanCheckSession();
    uint8_t slot; uint32_t error;
    int outcome=BenchBoardTxOutcome(&slot,&error);
    if (outcome) {
        CANTxQueueNotify(&queue,slot,outcome>0,error); // 来自TXOK/TXBTO或真实中止，不来自空闲数量。
        if (outcome>0) owner->diagnostics.can_frames_completed++;
        else owner->diagnostics.can_frames_aborted++;
    }
    CANTxQueueExpire(&queue,now);
    (void)PlatformCanProcessTxBus(bound,NULL,NULL);
    const CAN_TxSchedulerStats_t *stats=&queue.scheduler.stats;
    owner->diagnostics.can_submitted=stats->submitted;
    owner->diagnostics.can_completed=stats->completed;
    owner->diagnostics.can_failed=stats->failed;
    owner->diagnostics.can_cancelled=stats->cancelled;
    owner->diagnostics.can_expired=stats->expired;
    uint32_t pending=0u;
    for (unsigned i=0u;i<CAN_TX_RESULT_HISTORY;++i) pending+=queue.scheduler.results[i].pending_hw;
    owner->diagnostics.can_pending=pending;
    PlatformTaskCriticalExit();
}
