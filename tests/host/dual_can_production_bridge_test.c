/** @file dual_can_production_bridge_test.c
 * @brief 用真实话题桥与消息中心核对有效发布、过期撤销及重启后的小来源时刻。
 */
#include "topic_bridge.h"
#include "bench_can_service.h"
#include "test_check.h"
#include <string.h>
static uint32_t now_ms;
void PlatformTaskCriticalEnter(void) { }
void PlatformTaskCriticalExit(void) { }
uint32_t PlatformTimeNowMs(void) { return now_ms; }
static DualBenchFrame hardware_frame;
static uint8_t hardware_pending,hardware_done,hardware_abort,in_isr;
uint8_t BenchBoardIsTask(void) { return !in_isr; }
uint8_t BenchBoardTxBusy(void) { return hardware_pending; }
void BenchBoardAbortPending(void) { if (hardware_pending) { hardware_done=1u; hardware_abort=1u; } }
int BenchBoardSendUntil(const DualBenchFrame *frame,uint32_t expiry,uint8_t *slot)
{
    TEST_CHECK((int32_t)(expiry-now_ms)>0);
    if (hardware_pending) return 0;
    hardware_frame=*frame; hardware_pending=1u; hardware_done=0u; hardware_abort=0u;
    *slot=0u;
    return 1; // 测试后端只接受，必须由测试另行通知完成。
}
int BenchBoardTxOutcome(uint8_t *slot,uint32_t *error)
{
    if (!hardware_pending || !hardware_done) return 0;
    hardware_pending=0u; *slot=0u; *error=hardware_abort;
    return hardware_abort ? -1:1;
}
uint8_t BenchBoardConfigureEndpoint(uint8_t enable) { (void)enable; return 1u; }
uint32_t BenchBoardNow(void) { return now_ms; }
static void Synchronize(DualBench *b,uint32_t local,uint32_t remote)
{
    TEST_CHECK(TimeMappingReset(&b->time)==TIME_MAPPING_OK);
    for (unsigned i=0u;i<3u;++i)
        TEST_CHECK(TimeMappingObserveExchange(&b->time,local+i,remote+i,remote+i,local+i)==TIME_MAPPING_OK);
}
int main(void)
{
    DualBench b;
    TEST_CHECK(DualBenchInit(&b,2u,22u,200u));
    TEST_CHECK(BenchCanInit(&b));
    TEST_CHECK(BenchTopicBridgeInit(&b));
    b.diagnostics.peer_boot_id=11u;
    Synchronize(&b,200u,100u);
    CanTopicMessage_t message={.topic_id=0x7201u,.length=24u,.source_ms=100u,.first_rx_ms=202u};
    message.payload[8]=7u;
    TEST_CHECK(b.topic_observer(&b,&message,202u));
    BenchTopicBridgeService(202u);
    TEST_CHECK(b.diagnostics.bridge_published==1u && b.diagnostics.bridge_valid);
    TEST_CHECK(b.diagnostics.bridge_read_sequence==7u);
    TEST_CHECK(!b.topic_observer(&b,&message,203u)); // 相同来源时刻不能覆盖已发布值。
    TEST_CHECK(b.diagnostics.bridge_rejected==1u);
    b.peer_generation++; // 启动编号没有变化，但输入已被通信核心判为失效。
    BenchTopicBridgeService(204u);
    TEST_CHECK(!b.diagnostics.bridge_valid); // 原值还未过期，也必须立即撤销。
    BenchTopicBridgeService(260u);
    TEST_CHECK(!b.diagnostics.bridge_valid); // 消息中心不允许读取旧值。
    b.peer_generation++; // 模拟同编号冷启动，来源毫秒数重新从1开始。
    TEST_CHECK(b.diagnostics.peer_boot_id==11u);
    Synchronize(&b,400u,1u);
    message.source_ms=1u;
    message.first_rx_ms=402u;
    message.payload[8]=1u;
    TEST_CHECK(b.topic_observer(&b,&message,402u)); // 新启动段允许来源毫秒数重新从小值开始。
    BenchTopicBridgeService(402u);
    TEST_CHECK(b.diagnostics.bridge_valid && b.diagnostics.bridge_read_sequence==1u);
    TEST_CHECK(TimeMappingReset(&b.time)==TIME_MAPPING_OK);
    BenchTopicBridgeService(403u);
    TEST_CHECK(!b.diagnostics.bridge_valid); // 映射失效立即撤销旧话题。
    now_ms=500u;
    CanTopicMessage_t outgoing={.topic_id=0x7202u,.length=24u,.source_ms=now_ms};
    outgoing.payload[8]=9u;
    TEST_CHECK(b.topic_sender(&b,&outgoing,now_ms)); // 实际消息中心→发送桥→PlatformCan→生产队列。
    uint32_t id=b.diagnostics.bridge_request_id;
    CAN_TxResult_t result;
    TEST_CHECK(PlatformCanGetRequest(id,&result) && !result.accepted_frames);
    CanTopicReceiver_t assembled={0}; CanTopicMessage_t delivered={0};
    for (unsigned i=0u;i<6u;++i) {
        BenchCanService(now_ms);
        TEST_CHECK(hardware_pending);
        TEST_CHECK(PlatformCanGetRequest(id,&result));
        TEST_CHECK(result.accepted_frames==i+1u && result.completed_frames==i && result.pending_frames==1u);
        if (i==0u) {
            for (unsigned busy=0u;busy<8u;++busy) BenchCanService(now_ms);
            TEST_CHECK(PlatformCanGetRequest(id,&result) && result.accepted_frames==1u && !result.completed_frames);
            TEST_CHECK(b.diagnostics.can_frames_accepted==1u); // 位置仍归硬件时，反复服务不能重发或耗尽重试。
        }
        CanTopicFrame_t fragment={.length=hardware_frame.length};
        memcpy(fragment.bytes,hardware_frame.data,fragment.length);
        CanTopicWireStatus_t wire=CanTopicReceive(&assembled,&fragment,now_ms,now_ms,30u,&delivered);
        TEST_CHECK(wire==(i==5u ? CAN_TOPIC_OK:CAN_TOPIC_INCOMPLETE));
        hardware_done=1u; // 下一次服务才消费真实完成，不能在接受时一并报告。
    }
    BenchCanService(now_ms);
    BenchTopicBridgeService(now_ms);
    TEST_CHECK(PlatformCanGetRequest(id,&result) && result.state==CAN_TX_RESULT_COMPLETE);
    TEST_CHECK(result.completed_frames==6u && !result.pending_frames);
    TEST_CHECK(b.diagnostics.bridge_tx_completed==1u && b.diagnostics.bridge_last_complete_frames==6u);
    TEST_CHECK(delivered.topic_id==0x7202u && delivered.payload[8]==9u && delivered.source_ms==500u);
    now_ms=560u; outgoing.source_ms=500u;
    TEST_CHECK(!b.topic_sender(&b,&outgoing,now_ms)); // 生产发送桥拒绝旧来源，不让入队时刻续期。
    uint8_t byte=1u;
    CAN_TxFrame_t forbidden={0x501u,CAN_TX_ID_STANDARD,&byte,1u};
    uint32_t untouched=123u;
    in_isr=1u;
    TEST_CHECK(PlatformCanSubmitBatch(PLATFORM_CAN_BUS_1,&b,&forbidden,1u,CAN_TX_PRIORITY_NORMAL,50u,&untouched)==CAN_TX_SUBMIT_CONTEXT);
    TEST_CHECK(untouched==123u && !PlatformCanGetRequest(id,&result) && !PlatformCanCancelRequest(id));
    in_isr=0u;
    return 0;
}
