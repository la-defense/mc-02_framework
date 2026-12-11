/** @file dual_can_bench.c
 * @brief 双平台使用同一份队列与协议逻辑，复用框架的 CRC 分包和四时刻对时。
 */
#include "dual_can_bench.h"
#include <stddef.h>
#include <string.h>

static uint32_t Read32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1]<<8u) | ((uint32_t)p[2]<<16u) | ((uint32_t)p[3]<<24u);
}
static void Write32(uint8_t *p, uint32_t v)
{
    for (unsigned i=0;i<4u;++i) p[i]=(uint8_t)(v>>(8u*i));
}
static uint8_t Due(uint32_t now, uint32_t at) { return (int32_t)(now-at)>=0; }
static uint16_t TxId(const DualBench *b) { return b->diagnostics.role==DUAL_BENCH_MC02 ? 0x5a0u:0x5a1u; }
static void Revoke(DualBench *b)
{
    if (b->diagnostics.permission) b->diagnostics.permission_revoked++; // 只统计真的许可撤销。
    b->diagnostics.permission=0u; // 此值始终只用于裸板测试。
}
static uint8_t Queue(DualBench *b, const uint8_t *bytes, uint8_t length, uint32_t now)
{
    if (b->count==DUAL_BENCH_QUEUE_CAPACITY) { b->diagnostics.tx_errors++; return 0u; } // 固定容量，不覆盖旧帧。
    DualBenchQueued *q=&b->queue[(b->head+b->count)%DUAL_BENCH_QUEUE_CAPACITY]; // 单任务写队尾。
    q->frame=(DualBenchFrame){.id=TxId(b),.length=length}; // 线上ID只由角色决定。
    memcpy(q->frame.data,bytes,length); // 保存副本，调用者可立即复用暂存区。
    q->deadline_ms=now+DUAL_BENCH_COMMAND_AGE_MS;
    q->frame.expiry_ms=q->deadline_ms; // 转交生产队列时仍使用这一截止时刻。 // 等待硬件不能延长来源期限。
    b->count++; // 完整写入后才公开队尾。
    if (b->count>b->diagnostics.queue_peak) b->diagnostics.queue_peak=b->count;
    return 1u;
}
static void Small(DualBench *b, uint8_t kind, uint8_t seq, uint32_t value, uint32_t now)
{
    uint8_t p[8]={kind,seq,0,0,0,0,0,0};
    Write32(p+2u,value); // 对时与启动声明共用显式小端编码。
    p[6]=(uint8_t)b->diagnostics.role; // 拒绝自收和角色错误的消息。
    (void)Queue(b,p,8u,now);
}
uint8_t DualBenchInit(DualBench *b, uint32_t role, uint32_t boot, uint32_t now)
{
    if (b==NULL || (role!=DUAL_BENCH_MC02 && role!=DUAL_BENCH_C_BOARD) || boot==0u) return 0u;
    DualBench x={0}; // 每个板有自己的历史数据，禁止左右/对端共用静态状态。
    const TimeMappingConfig_t config={50u,100u,500u,50u};
    if (TimeMappingInit(&x.time,&config)!=TIME_MAPPING_OK) return 0u;
    x.diagnostics=(DualBenchDiagnostics){.magic=DUAL_BENCH_MAGIC,.abi=DUAL_BENCH_ABI,.role=role,.boot_id=boot,.now_ms=now};
    x.next_raw_ms=now+3000u; // 留出两端烧录/启动时间；不是通信就绪证明。
    x.next_topic_ms=x.next_raw_ms;
    x.next_sync_ms=x.next_raw_ms;
    x.last_announce_ms=now;
    *b=x;
    return 1u;
}
static void SendTopic(DualBench *b, uint32_t now)
{
    CanTopicMessage_t m={.topic_id=(uint16_t)(0x7200u+b->diagnostics.role),.length=24u,.source_ms=now};
    Write32(m.payload,0x574c4231u); // 区分本测试协议，不能被当成底盘生产命令。
    Write32(m.payload+4u,b->diagnostics.boot_id);
    Write32(m.payload+8u,++b->topic_sequence);
    Write32(m.payload+12u,b->arm_nonce); // 编号只有变化时才可能重新取得模拟许可。
    Write32(m.payload+16u,b->diagnostics.online);
    Write32(m.payload+20u,b->topic_sequence^0x13579bdfu);
    if (!b->injection && b->topic_sender) {
        if (b->topic_sender(b->topic_sender_context,&m,now)) b->diagnostics.topic_tx++;
        else b->diagnostics.tx_errors++;
        return; // 正常话题必须经过真实消息中心、发送桥和生产队列，禁止再走测试帧捷径。
    }
    if (b->injection==1u) m.source_ms=now-1000u; // 故意保留旧来源时刻，观察对端是否拒绝。
    CanTopicFrame_t frames[CAN_TOPIC_MAX_FRAMES];
    size_t n=0u;
    if (CanTopicEncode(&m,b->wire_sequence++,frames,CAN_TOPIC_MAX_FRAMES,&n)!=CAN_TOPIC_OK) { b->diagnostics.tx_errors++; return; }
    if (b->injection==2u && b->last_packet_count) { // 原包重放，包含相同线上序号和来源时刻。
        memcpy(frames,b->last_packet,sizeof(frames));
        n=b->last_packet_count;
    }
    if (b->injection==4u) frames[n-1u].bytes[frames[n-1u].length-1u]^=0x80u; // 只改变CRC，不改变CAN硬件CRC。
    for (size_t i=0u;i<n;++i) {
        size_t at=b->injection==3u ? n-1u-i:i; // 故意逆序时仍使用原分片编号。
        if (b->injection==5u && i==1u) continue; // 丢一个中间片，不能发布半条消息。
        (void)Queue(b,frames[at].bytes,frames[at].length,now);
    }
    if (!b->injection) { memcpy(b->last_packet,frames,sizeof(frames)); b->last_packet_count=(uint32_t)n; }
    b->injection=0u; // 故障只注入一次，正常流量随后恢复。
    b->diagnostics.topic_tx++;
}
// 收帧超时或对端启动变化时清除整条输入链，保留累计诊断供主机核对。
void DualBenchInvalidatePeer(DualBench *b)
{
    if (!b) return;
    Revoke(b); // 先撤销模拟许可，避免后续重连沿用旧许可。
    b->diagnostics.online=0u; // 本轮立即报告离线，不等待新消息。
    b->diagnostics.sync_ok=0u; // 原时钟映射不再供业务使用。
    b->peer_generation++; // 通知生产话题桥撤销旧值，即使boot_id没有变化。
    b->have_peer_boot=0u; // 等待对端下一次启动声明，不能只凭原编号继续接收话题。
    b->have_peer_arm=0u; // 重连后的第一条使能编号仅建立基线。
    b->have_topic=0u; // 新消息可以从较小的逻辑序号开始。
    b->have_app_sequence=0u;
    b->have_raw=0u; // 避免离线期间每轮重复清理。
    b->sync_parts=0u; // 未完整的旧对时响应不得跨失效继续拼接。
    b->count=0u; // 丢弃尚未交给硬件的旧帧，不在重连后补发。
    b->diagnostics.queue_used=0u;
    memset(&b->receiver,0,sizeof(b->receiver)); // 丢弃旧分片及其完成序号。
    (void)TimeMappingReset(&b->time); // 纯C路径重新收集样本。
    if (b->external_time.reset) b->external_time.reset(b->external_time.context); // 生产实例连同旧请求一起撤销。
}
void DualBenchTick(DualBench *b, uint32_t now, const DualBenchCommand *command)
{
    if (b==NULL) return;
    b->diagnostics.now_ms=now;
    b->diagnostics.loop_count++;
    if (command!=NULL && command->request!=b->diagnostics.command_ack) {
        if (command->opcode==1u) b->tx_paused=command->argument!=0u; // 停发不暂停接收和期限检查。
        if (command->opcode==2u) b->arm_nonce=command->argument; // 仅改变诊断消息，不访问电机。
        if (command->opcode==3u && command->argument>=1u && command->argument<=5u) b->injection=command->argument;
        b->diagnostics.command_ack=command->request; // 处理完才确认，主机可据此发送下一条。
    }
    if (b->have_raw && (uint32_t)(now-b->last_raw_ms)>DUAL_BENCH_LINK_AGE_MS)
        DualBenchInvalidatePeer(b); // 长时间停收后重建输入，不依赖掉电后可能重复的boot_id。
    TimeMappingState_t state={0};
    if (b->external_time.state) (void)b->external_time.state(b->external_time.context,now,&state);
    else (void)TimeMappingGetState(&b->time,now,&state);
    b->diagnostics.sync_ok=state.synchronized;
    b->diagnostics.sync_samples=state.accepted_samples;
    b->diagnostics.sync_rejected=state.rejected_samples;
    b->diagnostics.sync_offset_ms=state.remote_minus_local_ms;
    uint32_t online=b->have_raw && b->have_topic && state.synchronized &&
        (uint32_t)(now-b->last_raw_ms)<=DUAL_BENCH_LINK_AGE_MS &&
        (int32_t)(now-b->last_topic_ms)>=-2 && (int32_t)(now-b->last_topic_ms)<=(int32_t)DUAL_BENCH_COMMAND_AGE_MS;
    if (!online) Revoke(b); // 通信恢复本身没有重新使能的作用。
    b->diagnostics.online=online;
    if (b->tx_paused) { b->count=0u; b->diagnostics.queue_used=0u; return; } // 不积压暂停期间的目标。
    if (Due(now,b->next_raw_ms)) {
        uint8_t p[8]={0x10u,(uint8_t)b->diagnostics.role,0,0,0,0,0,0};
        uint32_t seq=b->raw_sequence++;
        p[2]=(uint8_t)seq; p[3]=(uint8_t)(seq>>8u);
        Write32(p+4u,now);
        if (Queue(b,p,8u,now)) b->diagnostics.raw_tx++;
        b->next_raw_ms=now+10u; // 延迟后跳过旧拍，不突发补发。
    }
    if (Due(now,b->next_sync_ms)) {
        Small(b,0x30u,0u,b->diagnostics.boot_id,now); // 先声明启动编号，再发本轮对时。
        if (!b->external_time.state) { // 上板使用生产can_time_sync，不再并行发送测试对时帧。
            b->sync_t1=now; b->sync_parts=0u; b->sync_sequence=(b->sync_sequence+1u)&255u;
            Small(b,0x20u,(uint8_t)b->sync_sequence,now,now);
        }
        b->next_sync_ms=now+100u;
    }
    if (Due(now,b->next_topic_ms)) {
        SendTopic(b,now);
        b->next_topic_ms=now+(b->diagnostics.role==DUAL_BENCH_C_BOARD ? 10u:20u);
    }
    b->diagnostics.queue_used=b->count;
}
static void PeerBoot(DualBench *b, uint32_t boot)
{
    if (b->have_peer_boot && b->diagnostics.peer_boot_id==boot) return;
    DualBenchInvalidatePeer(b); // 启动编号变化与收帧超时使用同一清理顺序。
    b->diagnostics.peer_boot_id=boot; // 编号仅用于识别声明，不充当认证密钥。
    b->have_peer_boot=1u; // 收到声明后允许重新收集完整话题。
}
void DualBenchReceive(DualBench *b,const DualBenchFrame *f,uint32_t now)
{
    DualBenchReceiveAt(b,f,now,now); // 原纯C调用没有中断排队间隔。
}
void DualBenchReceiveAt(DualBench *b,const DualBenchFrame *f,uint32_t received,uint32_t now)
{
    if (b==NULL || f==NULL) return;
    if (f->id!=(uint16_t)(TxId(b)^1u) || f->length<3u || f->length>8u) { b->diagnostics.rx_invalid++; return; }
    if ((f->data[0]&0xf0u)==0xa0u) {
        CanTopicFrame_t fragment={.length=f->length};
        memcpy(fragment.bytes,f->data,f->length);
        CanTopicMessage_t m={0};
        CanTopicWireStatus_t result=CanTopicReceive(&b->receiver,&fragment,received,now,30u,&m);
        if (result==CAN_TOPIC_INCOMPLETE) return;
        if (result==CAN_TOPIC_CRC) { b->diagnostics.topic_crc++; return; }
        if (result!=CAN_TOPIC_OK) { b->diagnostics.topic_order++; return; }
        uint32_t peer=b->diagnostics.role==1u ? 2u:1u;
        if (m.length!=24u || m.topic_id!=0x7200u+peer || Read32(m.payload)!=0x574c4231u ||
            !b->have_peer_boot || Read32(m.payload+4u)!=b->diagnostics.peer_boot_id) {
            b->diagnostics.topic_invalid++; Revoke(b); return;
        }
        uint32_t local_source=0u,uncertainty=2u;
        uint8_t mapped=b->external_time.map ? b->external_time.map(b->external_time.context,m.source_ms,now,&local_source,&uncertainty) : TimeMappingRemoteToLocal(&b->time,m.source_ms,now,&local_source)==TIME_MAPPING_OK;
        if (!mapped) { b->diagnostics.topic_unsynced++; return; }
        if ((int32_t)(now-local_source)<-(int32_t)uncertainty || (int32_t)(now-local_source)>(int32_t)DUAL_BENCH_COMMAND_AGE_MS) {
            b->diagnostics.topic_stale++; Revoke(b); return; // 未来时刻只允许映射误差范围，不延长过去的期限。
        }
        uint32_t seq=Read32(m.payload+8u);
        if (Read32(m.payload+20u)!=(seq^0x13579bdfu) || (b->have_topic && (int32_t)(seq-b->last_topic_sequence)<=0)) {
            b->diagnostics.topic_order++; return;
        }
        if (b->topic_observer && !b->topic_observer(b->topic_observer_context,&m,now)) {
            Revoke(b); // 生产桥拒绝时不能取得模拟许可。
            return;
        }
        b->last_topic_sequence=seq;
        b->diagnostics.last_topic_sequence=seq;
        b->last_topic_ms=local_source; // 用来源时刻续期，不能用转发/派发时间续期。
        b->have_topic=1u;
        b->diagnostics.topic_rx++;
        uint32_t arm=Read32(m.payload+12u), ready=Read32(m.payload+16u);
        if (!ready) Revoke(b); // 对端发现单向链路故障，也通知本端撤销模拟许可。
        if (b->have_peer_arm && arm!=b->peer_arm_nonce && arm!=0u && ready && b->diagnostics.online)
            b->diagnostics.permission=1u; // 必须是健康链路上的新编号，不能因恢复而自动使能。
        b->peer_arm_nonce=arm;
        b->have_peer_arm=1u;
        return;
    }
    if (f->length!=8u) { b->diagnostics.rx_invalid++; return; }
    uint8_t kind=f->data[0];
    if (kind==0x40u) { // 第二任务只发送诊断序号，不能被解释为运动命令。
        uint32_t seq=(uint32_t)f->data[2]|((uint32_t)f->data[3]<<8u);
        if (f->data[1]==b->diagnostics.role || Read32(f->data+4u)!=(seq^0x6192a5c3u)) { b->diagnostics.app_can_order++; return; }
        if (b->have_app_sequence && (uint16_t)(seq-b->last_app_sequence)>=0x8000u) b->diagnostics.app_can_order++;
        b->last_app_sequence=seq; b->have_app_sequence=1u; b->diagnostics.app_can_rx++;
        return;
    }
    if (kind==0x10u || kind==0x11u) {
        if (f->data[1]==b->diagnostics.role || f->data[1]<1u || f->data[1]>2u) { b->diagnostics.rx_invalid++; return; }
        if (kind==0x11u) {
            b->diagnostics.last_echo_sequence=(uint32_t)f->data[2]|((uint32_t)f->data[3]<<8u);
            b->diagnostics.echo_rx++;
            return;
        }
        uint32_t seq=(uint32_t)f->data[2]|((uint32_t)f->data[3]<<8u);
        if (b->have_raw) {
            uint16_t delta=(uint16_t)(seq-b->last_raw_sequence);
            if (delta==0u || delta>=0x8000u) b->diagnostics.raw_order++;
            else if (delta>1u) b->diagnostics.raw_gaps+=(uint32_t)delta-1u;
        }
        b->last_raw_sequence=seq;
        b->diagnostics.last_raw_sequence=seq;
        b->last_raw_ms=received;
        b->diagnostics.last_peer_ms=received;
        b->have_raw=1u;
        b->diagnostics.raw_rx++;
        uint8_t echo[8]; memcpy(echo,f->data,8u); echo[0]=0x11u; echo[1]=(uint8_t)b->diagnostics.role;
        if (!b->tx_paused && Queue(b,echo,8u,now)) b->diagnostics.echo_tx++;
        return;
    }
    if (f->data[6]!=(b->diagnostics.role==1u ? 2u:1u)) { b->diagnostics.rx_invalid++; return; }
    if (kind==0x30u) { PeerBoot(b,Read32(f->data+2u)); return; }
    if (kind==0x20u) {
        if (!b->tx_paused) { Small(b,0x21u,f->data[1],now,now); Small(b,0x22u,f->data[1],now,now); }
        return;
    }
    if ((kind==0x21u || kind==0x22u) && f->data[1]==b->sync_sequence) {
        if (kind==0x21u) { b->sync_t2=Read32(f->data+2u); b->sync_parts|=1u; }
        else { b->sync_t3=Read32(f->data+2u); b->sync_parts|=2u; }
        if (b->sync_parts==3u) {
            (void)TimeMappingObserveExchange(&b->time,b->sync_t1,b->sync_t2,b->sync_t3,now);
            b->sync_parts=0u;
        }
        return;
    }
    b->diagnostics.rx_invalid++;
}
uint8_t DualBenchPeek(DualBench *b, uint32_t now, DualBenchFrame *f)
{
    if (b==NULL || f==NULL || b->tx_paused) return 0u;
    while (b->count && (int32_t)(now-b->queue[b->head].deadline_ms)>0) {
        b->head=(b->head+1u)%DUAL_BENCH_QUEUE_CAPACITY;
        b->count--; b->diagnostics.tx_expired++; // 只丢旧帧，不改写其截止点。
    }
    b->diagnostics.queue_used=b->count;
    if (!b->count) return 0u;
    *f=b->queue[b->head].frame;
    return 1u;
}
void DualBenchTxResult(DualBench *b, int result)
{
    if (b==NULL || !b->count || result==0) return;
    if (result>0) b->diagnostics.tx_accepted++; else b->diagnostics.tx_errors++;
    b->head=(b->head+1u)%DUAL_BENCH_QUEUE_CAPACITY;
    b->count--;
    b->diagnostics.queue_used=b->count;
}
