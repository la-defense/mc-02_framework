/** @file dual_can_time_service_test.c
 * @brief 真实端点、ISR队列、生产对时、发送队列和话题桥的组合回归；线路与硬件完成由测试推进。
 */
#include "time_service.h"
#include "topic_bridge.h"
#include "bench_can_service.h"
#include "can_time_sync.h"
#include "can_tx_queue.h"
#include "test_check.h"
#include <string.h>
static DualBench local,peer;
static CanTimeSync_t peer_time;
static CANTxQueue peer_queue;
static uint32_t now_ms,peer_origin,critical;
static DualBenchFrame pending;
static uint8_t busy,done,aborted;
uint8_t BenchBoardConfigureEndpoint(uint8_t enable) { (void)enable; return 1u; }
uint32_t BenchBoardNow(void) { return now_ms; }
uint8_t BenchBoardIsTask(void) { return 1u; }
void PlatformTaskCriticalEnter(void) { critical++; }
void PlatformTaskCriticalExit(void) { TEST_CHECK(critical); critical--; }
uint32_t PlatformTimeNowMs(void) { return now_ms; }
uint8_t BenchBoardTxBusy(void) { return busy; }
void BenchBoardAbortPending(void) { if (busy) { done=1u; aborted=1u; } }
int BenchBoardSendUntil(const DualBenchFrame *frame,uint32_t expiry,uint8_t *slot)
{
    TEST_CHECK(critical && (int32_t)(expiry-now_ms)>0);
    if (busy) return 0;
    pending=*frame; busy=1u; done=aborted=0u; *slot=0u;
    return 1; // 接受后下一轮才报告完成，不能同步伪造成功。
}
int BenchBoardTxOutcome(uint8_t *slot,uint32_t *error)
{
    if (!busy || !done) return 0;
    busy=0u; *slot=0u; *error=aborted;
    return aborted ? -1:1;
}
static uint32_t PeerNow(void) { return now_ms-peer_origin; }
CAN_TxSubmitStatus_t __real_PlatformCanSubmitBatch(PlatformCanBus_t,const void *,const CAN_TxFrame_t *,size_t,CAN_TxPriority_t,uint32_t,uint32_t *);
uint8_t __real_PlatformCanGetRequest(uint32_t,CAN_TxResult_t *);
uint8_t __real_PlatformCanCancelRequest(uint32_t);
CAN_TxSubmitStatus_t __wrap_PlatformCanSubmitBatch(PlatformCanBus_t bus,const void *source,const CAN_TxFrame_t *frames,
    size_t count,CAN_TxPriority_t priority,uint32_t deadline,uint32_t *id)
{
    if (bus==PLATFORM_CAN_BUS_2) return CANTxQueueSubmit(&peer_queue,source,frames,count,priority,PeerNow(),PeerNow()+deadline,id);
    return __real_PlatformCanSubmitBatch(bus,source,frames,count,priority,deadline,id);
}
uint8_t __wrap_PlatformCanGetRequest(uint32_t id,CAN_TxResult_t *out)
{
    return (id>>30u)==2u ? CANTxQueueGet(&peer_queue,id,out):__real_PlatformCanGetRequest(id,out);
}
uint8_t __wrap_PlatformCanCancelRequest(uint32_t id)
{
    return (id>>30u)==2u ? CANTxQueueCancel(&peer_queue,id):__real_PlatformCanCancelRequest(id);
}
static TimeMappingStatus_t State(void *ctx,uint32_t now,TimeMappingState_t *state)
{
    return CanTimeSyncGetState(ctx,now,state);
}
static void Reset(void *ctx) { TEST_CHECK(CanTimeSyncResetPeer(ctx)); }
static void PeerInit(uint32_t origin)
{
    peer_origin=origin;
    TEST_CHECK(DualBenchInit(&peer,1u,11u,PeerNow())); // 冷启动仍故意使用相同编号11。
    const CAN_TxBusConfig_t config={16u,800u,1000000u};
    TEST_CHECK(CANTxQueueInit(&peer_queue,1u,&config));
    memset(&peer_time,0,sizeof(peer_time));
    TEST_CHECK(CanTimeSyncInit(&peer_time,PLATFORM_CAN_BUS_2,0x5a0u,&peer));
    peer.external_time=(DualBenchTimeSource){&peer_time,CanTimeSyncMap,State,Reset};
}
static int DeliverToLocal(void *ctx,const CAN_TxFrame_t *frame,uint32_t expiry,uint8_t *slot)
{
    (void)ctx; (void)expiry; *slot=0u;
    BenchCanIngressFromISR((uint16_t)frame->identifier,frame->data,frame->length,now_ms,now_ms*1000u);
    return 1;
}
static void Drain(DualBench *b,uint32_t now,uint8_t remote)
{
    for (unsigned i=0u;i<16u;++i) {
        DualBenchFrame frame;
        if (!DualBenchPeek(b,now,&frame)) break;
        CAN_TxFrame_t send={frame.id,CAN_TX_ID_STANDARD,frame.data,frame.length};
        uint32_t id;
        CAN_TxSubmitStatus_t status=remote ? CANTxQueueSubmit(&peer_queue,b,&send,1u,CAN_TX_PRIORITY_BACKGROUND,now,frame.expiry_ms,&id):
            PlatformCanSubmitBatchUntil(PLATFORM_CAN_BUS_1,b,&send,1u,CAN_TX_PRIORITY_BACKGROUND,frame.expiry_ms,&id);
        if (status==CAN_TX_SUBMIT_FULL) break;
        DualBenchTxResult(b,status==CAN_TX_SUBMIT_ACCEPTED ? 1:-1);
    }
}
static void Run(uint32_t end,uint8_t connected)
{
    for (;now_ms<end;now_ms++) {
        if (busy && !done) {
            if (connected) {
                if ((pending.data[0]&0xf0u)==0xc0u) {
                    CanTimeSyncStatus_t status=CanTimeSyncReceive(&peer_time,pending.data,pending.length,PeerNow(),PeerNow());
                    if (status==CAN_TIME_SYNC_PEER_RESET) DualBenchInvalidatePeer(&peer);
                } else DualBenchReceiveAt(&peer,&pending,PeerNow(),PeerNow());
            }
            done=1u; aborted=!connected;
        }
        (void)BenchCanDispatchRx(64u);
        DualBenchTick(&local,now_ms,NULL); BenchTimeService(now_ms);
        Drain(&local,now_ms,0u); BenchCanService(now_ms); BenchTopicBridgeService(now_ms);
        if (connected) {
            DualBenchTick(&peer,PeerNow(),NULL);
            if (peer.raw_sequence) (void)CanTimeSyncService(&peer_time,PeerNow());
            Drain(&peer,PeerNow(),1u);
            CANTxQueueProcess(&peer_queue,PeerNow(),DeliverToLocal,NULL,NULL,NULL);
            if (peer_queue.scheduler.hw_result[0]!=CAN_TX_INVALID_RESULT_INDEX)
                CANTxQueueNotify(&peer_queue,0u,1u,0u); // 提交返回后才归还硬件位置。
        }
    }
}
int main(void)
{
    TEST_CHECK(DualBenchInit(&local,2u,22u,0u) && BenchCanInit(&local));
    TEST_CHECK(BenchTimeInit(&local) && BenchTopicBridgeInit(&local) && BenchCanRxSeal());
    PeerInit((uint32_t)-1000); // 对端时钟比本机快1000ms。
    Run(7000u,1u);
    TEST_CHECK(local.diagnostics.online && peer.diagnostics.online && local.diagnostics.bridge_valid);
    TEST_CHECK(local.diagnostics.time_frames_rx>0u && local.diagnostics.bridge_published>50u);
    TEST_CHECK(local.diagnostics.time_uncertainty_ms>=14u && !local.diagnostics.time_errors);
    local.arm_nonce=101u; peer.arm_nonce=102u;
    Run(7500u,1u);
    TEST_CHECK(local.diagnostics.permission && peer.diagnostics.permission);
    CanTopicFrame_t old_packet[CAN_TOPIC_MAX_FRAMES];
    memcpy(old_packet,peer.last_packet,sizeof(old_packet));
    uint32_t old_count=peer.last_packet_count;
    uint32_t count=local.diagnostics.bridge_published,generation=local.peer_generation;
    Run(7750u,0u); // 对端断电，存活端继续任务服务。
    TEST_CHECK(!local.diagnostics.permission && !local.diagnostics.bridge_valid && local.peer_generation>generation);
    uint32_t published_before_replay=local.diagnostics.bridge_published;
    for (uint32_t i=0u;i<old_count;++i) BenchCanIngressFromISR(0x5a0u,old_packet[i].bytes,old_packet[i].length,now_ms,now_ms*1000u);
    (void)BenchCanDispatchRx(64u); // 断电前完整编码包不能给失效输入续期。
    TEST_CHECK(local.diagnostics.bridge_published==published_before_replay && !local.diagnostics.permission);
    PeerInit(now_ms); // 新时钟归零、相同boot_id，重新等待启动声明与生产对时。
    Run(12000u,1u);
    TEST_CHECK(local.diagnostics.peer_boot_id==11u && local.diagnostics.online && peer.diagnostics.online);
    TEST_CHECK(local.diagnostics.bridge_valid && local.diagnostics.bridge_published>count && !local.diagnostics.permission);
    TEST_CHECK(!peer.diagnostics.permission);
    local.arm_nonce=103u; peer.arm_nonce=104u;
    Run(12500u,1u);
    TEST_CHECK(local.diagnostics.permission && peer.diagnostics.permission);
    BenchCanRxDiagnostics(&local.diagnostics);
    TEST_CHECK(local.diagnostics.rx_registered && !local.diagnostics.rx_queue_overflow && !critical);
    return 0;
}
