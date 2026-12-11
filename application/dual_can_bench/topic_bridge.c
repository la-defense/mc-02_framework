/** @file topic_bridge.c
 * @brief 复用生产 can_topic_bridge、message_center；只发布诊断话题，没有底盘命令入口。
 * @note 桥接状态只由通信任务访问；消息中心由真实RTOS临界区保护，应用任务也会发布数据。
 */
#include "topic_bridge.h"
#include "bench_board.h"
#include "can_topic_bridge.h"
#include "platform_sync.h"
#include "bench_can_service.h"
#include <string.h>

static DualBench *owner;
static CanTopicBridge_t bridge;
static CanTopicTransport_t transport;
static MessageSubscriber_t *subscriber;
static MessagePublisher_t *outgoing_publisher;
static uint32_t tracked_request;
static uint32_t peer_boot,peer_generation;

static uint8_t CopyPayload(void *context,const void *input,size_t input_size,void *output,size_t output_size)
{
    (void)context;
    if (input_size!=24u || output_size!=24u) return 0u; // 本话题明确为原始24字节，禁止复制结构体填充字节。
    memcpy(output,input,24u);
    return 1u;
}
static uint8_t MapTime(void *context,uint32_t remote,uint32_t now,uint32_t *local,uint32_t *uncertainty)
{
    DualBench *b=context;
    if (b->external_time.map) return b->external_time.map(b->external_time.context,remote,now,local,uncertainty);
    if (TimeMappingRemoteToLocal(&b->time,remote,now,local)!=TIME_MAPPING_OK) return 0u; // 失同步时不能发布。
    *uncertainty=3u; // 本测试的1ms量化与低负载响应容差；不是任意网络的误差保证。
    return 1u;
}
static void ResetPeerIfChanged(void)
{
    if (owner->diagnostics.peer_boot_id!=peer_boot || owner->peer_generation!=peer_generation) {
        (void)CanTopicBridgeResetPeer(&bridge); // 先撤销旧来源记录，允许对端复位后从小毫秒数重新发布。
        peer_boot=owner->diagnostics.peer_boot_id;
        peer_generation=owner->peer_generation; // 同编号冷启动也必须撤销旧来源时刻。
    }
}
static uint8_t Publish(void *context,const CanTopicMessage_t *message,uint32_t now)
{
    (void)context;
    ResetPeerIfChanged(); // 同一接收循环内先发现启动声明，再收到话题时也要清除旧历史。
    CanTopicBridgeStatus_t status=CanTopicBridgePublish(&bridge,message,now);
    if (status!=CAN_BRIDGE_OK) {
        owner->diagnostics.bridge_rejected++; // 记录真正生产桥的拒绝，不能把线上拼包成功当作发布成功。
        return 0u;
    }
    owner->diagnostics.bridge_published++;
    return 1u;
}
// 终态且无硬件引用后只累计一次；未找到记录也不能当作发送成功。
static void TrackResult(void)
{
    if (!tracked_request) return;
    CAN_TxResult_t result;
    if (!PlatformCanGetRequest(tracked_request,&result)) {
        owner->diagnostics.bridge_tx_failed++;
        tracked_request=0u;
        return;
    }
    owner->diagnostics.bridge_request_state=result.state;
    owner->diagnostics.bridge_request_accepted=result.accepted_frames;
    owner->diagnostics.bridge_request_completed=result.completed_frames;
    owner->diagnostics.bridge_request_pending=result.pending_frames;
    if (!result.pending_frames && result.state>=CAN_TX_RESULT_COMPLETE) {
        if (result.state==CAN_TX_RESULT_COMPLETE) {
            owner->diagnostics.bridge_tx_completed++;
            owner->diagnostics.bridge_last_complete_id=result.request_id;
            owner->diagnostics.bridge_last_complete_frames=result.completed_frames;
        } else owner->diagnostics.bridge_tx_failed++;
        tracked_request=0u;
    }
}
static uint8_t Send(void *context,const CanTopicMessage_t *message,uint32_t now)
{
    (void)context;
    BenchCanCheckSession(); // 原代次的未发组先取消，再发布当前来源。
    ResetPeerIfChanged();
    TrackResult();
    if (MessagePublishAt(outgoing_publisher,message->payload,message->source_ms,now,now,MESSAGE_CLOCK_LOCAL)!=MESSAGE_OK)
        return 0u;
    uint32_t id;
    transport.next_sequence=owner->wire_sequence; // 正常发送与故障包共用线上序号，避免正常恢复时重复编号。
    CanTopicBridgeStatus_t status=CanTopicBridgeSend(&bridge,now,&id);
    TrackResult(); // Send可能取消旧组，必须在记录新编号前收集旧终态。
    if (status!=CAN_BRIDGE_OK) return 0u;
    owner->wire_sequence=transport.next_sequence;
    tracked_request=id;
    owner->diagnostics.bridge_request_id=id;
    owner->diagnostics.bridge_tx_submitted++;
    size_t n=0u;
    if (CanTopicEncode(message,(uint8_t)(transport.next_sequence-1u),owner->last_packet,CAN_TOPIC_MAX_FRAMES,&n)==CAN_TOPIC_OK)
        owner->last_packet_count=(uint32_t)n; // 故障重放保留的是真实发送桥的编码包。
    return 1u;
}
uint8_t BenchTopicBridgeInit(DualBench *bench)
{
    if (!bench) return 0u;
    uint32_t peer=bench->diagnostics.role==1u ? 2u:1u;
    const MessageTopicDescriptor_t descriptors[3]={
        {(uint16_t)(0x7200u+peer),24u,50u,1u,MESSAGE_DELIVERY_SNAPSHOT,
         MESSAGE_OVERFLOW_REPLACE_OLDEST,MESSAGE_CLOCK_LOCAL_MAPPED,1u,2u,1u}, // 端点1发布，端点2实际读回入站。
        {(uint16_t)(0x7200u+bench->diagnostics.role),24u,50u,1u,MESSAGE_DELIVERY_SNAPSHOT,
         MESSAGE_OVERFLOW_REPLACE_OLDEST,MESSAGE_CLOCK_LOCAL,4u,8u,1u}, // 端点3产生，端点4交给真实发送桥。
        {0x72f0u,16u,20u,1u,MESSAGE_DELIVERY_SNAPSHOT,MESSAGE_OVERFLOW_REPLACE_OLDEST,MESSAGE_CLOCK_LOCAL,16u,32u,1u} // 端点5/6只用于真实任务并发复制检查。
    };
    if (MessageCenterInit(descriptors,3u)!=MESSAGE_OK) return 0u;
    MessagePublisher_t *publisher=MessagePublisherRegister(descriptors[0].topic_id,1u);
    subscriber=MessageSubscriberRegister(descriptors[0].topic_id,2u);
    outgoing_publisher=MessagePublisherRegister(descriptors[1].topic_id,3u);
    MessageSubscriber_t *outgoing=MessageSubscriberRegister(descriptors[1].topic_id,4u);
    if (!publisher || !subscriber || !outgoing_publisher || !outgoing) return 0u;
    PlatformCanBus_t bus=bench->diagnostics.role==1u ? PLATFORM_CAN_BUS_2:PLATFORM_CAN_BUS_1;
    if (!CanTopicTransportInit(&transport,bus,0x5a0u+bench->diagnostics.role-1u,bench)) return 0u;
    const CanTopicCodec_t codec={CopyPayload,NULL,24u};
    if (CanTopicBridgeInit(&bridge,&transport,outgoing,publisher,&codec,&codec,MapTime,bench)!=CAN_BRIDGE_OK) return 0u;
    owner=bench;
    bench->topic_observer=Publish; // 两板共用同一套实际话题发布路径。
    bench->topic_observer_context=bench;
    bench->topic_sender=Send;
    bench->topic_sender_context=bench;
    return 1u;
}
void BenchTopicBridgeService(uint32_t now)
{
    TrackResult();
    ResetPeerIfChanged();
    (void)CanTopicBridgeCheckSync(&bridge,now); // 失同步或旧来源过期时撤销已发布值。
    uint8_t payload[24];
    MessageFreshness_t freshness;
    MessageStatus_t status=MessageReadSnapshot(subscriber,payload,sizeof(payload),now,&freshness);
    owner->diagnostics.bridge_valid=status==MESSAGE_OK; // 实际订阅者能否读到，而非仅看发送或发布计数。
    if (status==MESSAGE_OK) {
        uint32_t sequence=0u;
        for (unsigned i=0u;i<4u;++i) sequence|=(uint32_t)payload[8u+i]<<(8u*i); // 按显式小端取逻辑序号。
        owner->diagnostics.bridge_read_sequence=sequence;
    }
}
