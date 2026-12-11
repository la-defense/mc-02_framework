/** @file topic_bridge.c
 * @brief 复用生产 can_topic_bridge、message_center；只发布诊断话题，没有底盘命令入口。
 * @note 只有主循环访问消息中心，SysTick 中断只计时，因此临界区不需要 RTOS 锁。
 */
#include "topic_bridge.h"
#include "bench_board.h"
#include "can_topic_bridge.h"
#include "platform_sync.h"
#include <string.h>

static DualBench *owner;
static CanTopicBridge_t bridge;
static CanTopicTransport_t transport;
static MessageSubscriber_t *subscriber;
static uint32_t peer_boot,peer_generation;

// 单主循环版本不能用于多任务工程；将来接 RTOS 时应链接真正的同步后端。
void PlatformTaskCriticalEnter(void) { PlatformMemoryBarrier(); }
void PlatformTaskCriticalExit(void) { PlatformMemoryBarrier(); }
uint32_t PlatformTimeNowMs(void) { return BenchBoardNow(); }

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
uint8_t BenchTopicBridgeInit(DualBench *bench)
{
    if (!bench) return 0u;
    uint32_t peer=bench->diagnostics.role==1u ? 2u:1u;
    const MessageTopicDescriptor_t descriptor={
        .topic_id=(uint16_t)(0x7200u+peer), // 两个方向有不同话题编号。
        .payload_size=24u, // 与线上测试内容严格一致。
        .max_age_ms=50u, // 订阅者仍按来源期限读取。
        .capacity=1u, // 仅保存最新一条完整消息。
        .delivery=MESSAGE_DELIVERY_SNAPSHOT,
        .overflow=MESSAGE_OVERFLOW_REPLACE_OLDEST,
        .source_clock=MESSAGE_CLOCK_LOCAL_MAPPED, // 保留远端映射后的来源时刻。
        .publisher_mask=1u, // 端点1：唯一桥接发布者。
        .subscriber_mask=2u, // 端点2：诊断订阅者。
        .diagnostics_enabled=1u
    };
    if (MessageCenterInit(&descriptor,1u)!=MESSAGE_OK) return 0u;
    MessagePublisher_t *publisher=MessagePublisherRegister(descriptor.topic_id,1u);
    subscriber=MessageSubscriberRegister(descriptor.topic_id,2u);
    if (!publisher || !subscriber) return 0u;
    PlatformCanBus_t bus=bench->diagnostics.role==1u ? PLATFORM_CAN_BUS_2:PLATFORM_CAN_BUS_1;
    if (!CanTopicTransportInit(&transport,bus,0x5a0u+bench->diagnostics.role-1u,bench)) return 0u;
    const CanTopicCodec_t codec={CopyPayload,NULL,24u};
    if (CanTopicBridgeInit(&bridge,&transport,NULL,publisher,NULL,&codec,MapTime,bench)!=CAN_BRIDGE_OK) return 0u;
    owner=bench;
    bench->topic_observer=Publish; // 两板共用同一套实际话题发布路径。
    bench->topic_observer_context=bench;
    return 1u;
}
void BenchTopicBridgeService(uint32_t now)
{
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
