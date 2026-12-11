/** @file time_service.c
 * @brief 真实端点派发接入生产对时；协议时间来自ISR，不用任务派发时刻刷新来源。
 */
#include "time_service.h"
#include "bench_can_service.h"
#include "can_time_sync.h"
static DualBench *owner;
static CanTimeSync_t time_sync;
static PlatformCanRxPort_t port;
static uint32_t start_ms;
static TimeMappingStatus_t State(void *context,uint32_t now,TimeMappingState_t *state)
{
    return CanTimeSyncGetState(context,now,state);
}
static void Reset(void *context) { (void)CanTimeSyncResetPeer(context); }
static void Receive(void *context,const PlatformCanRxFrame_t *frame)
{
    DualBench *b=context;
    uint32_t now=BenchBoardNow();
    if (frame->length && (frame->data[0]&0xf0u)==0xc0u) {
        if (b->tx_paused) return; // 停发测试不能通过对时回调旁路提交响应。
        b->diagnostics.time_frames_rx++;
        CanTimeSyncStatus_t status=CanTimeSyncReceive(&time_sync,frame->data,frame->length,frame->received_ms,now);
        if (status==CAN_TIME_SYNC_PEER_RESET) DualBenchInvalidatePeer(b); // 时钟回退立即撤销旧消息和许可。
        else if (status==CAN_TIME_SYNC_FRAME_ERROR || status==CAN_TIME_SYNC_SEND_ERROR) b->diagnostics.time_errors++;
        return;
    }
    DualBenchFrame copy={.id=(uint16_t)(b->diagnostics.role==1u ? 0x5a1u:0x5a0u),.length=frame->length};
    for (unsigned i=0u;i<frame->length;++i) copy.data[i]=frame->data[i];
    DualBenchReceiveAt(b,&copy,frame->received_ms,now); // 失联期限和组包期限保留真实ISR入队时刻。
}
uint8_t BenchTimeInit(DualBench *b)
{
    if (!b || owner) return 0u;
    PlatformCanEndpoint_t endpoint={.can_bus=b->diagnostics.role==1u ? PLATFORM_CAN_BUS_2:PLATFORM_CAN_BUS_1,
        .tx_id=b->diagnostics.role==1u ? 0x5a0u:0x5a1u,.rx_id=b->diagnostics.role==1u ? 0x5a1u:0x5a0u,
        .identifier_type=CAN_TX_ID_STANDARD};
    if (!CanTimeSyncInit(&time_sync,endpoint.can_bus,endpoint.tx_id,&port)) return 0u;
    if (!PlatformCanRxRegister(&port,&endpoint,Receive,b)) return 0u;
    b->external_time=(DualBenchTimeSource){&time_sync,CanTimeSyncMap,State,Reset};
    owner=b; start_ms=BenchBoardNow();
    return 1u;
}
void BenchTimeService(uint32_t now)
{
    if (!owner || owner->tx_paused || (uint32_t)(now-start_ms)<3000u) return;
    CanTimeSyncStatus_t status=CanTimeSyncService(&time_sync,now);
    if (status==CAN_TIME_SYNC_SEND_ERROR) owner->diagnostics.time_errors++;
    uint32_t local,error;
    if (CanTimeSyncMap(&time_sync,time_sync.last_peer_ms,now,&local,&error)) owner->diagnostics.time_uncertainty_ms=error;
    else owner->diagnostics.time_uncertainty_ms=0u;
}
