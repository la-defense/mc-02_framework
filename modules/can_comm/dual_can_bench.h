/** @file dual_can_bench.h
 * @brief 双裸板共用的经典 CAN 测试、分包、对时与模拟许可；没有执行器入口。
 */
#ifndef DUAL_CAN_BENCH_H
#define DUAL_CAN_BENCH_H
#include "can_topic_wire.h"
#include "time_mapping.h"
#include <stdint.h>

#define DUAL_BENCH_MAGIC UINT32_C(0x42454e43)
#define DUAL_BENCH_ABI 4u
#define DUAL_BENCH_QUEUE_CAPACITY 32u
#define DUAL_BENCH_MC02 1u
#define DUAL_BENCH_C_BOARD 2u
#define DUAL_BENCH_COMMAND_AGE_MS 50u
#define DUAL_BENCH_LINK_AGE_MS 100u

/** @brief 共享核心和硬件实现之间的一帧；只接受标准数据帧。 */
typedef struct { uint16_t id; uint8_t length; uint8_t data[8]; uint32_t expiry_ms; } DualBenchFrame;
/** @brief 调试命令；先写 opcode/argument，最后递增 request，等 command_ack 后再发下一条。 */
typedef struct { uint32_t request, opcode, argument; } DualBenchCommand;
/** @brief 所有字段均为32位，方便运行态一致读取；permission 仅为测试值，永不驱动电机。 */
typedef struct {
    uint32_t magic, abi, role, boot_id, now_ms, loop_count;
    uint32_t raw_tx, raw_rx, echo_tx, echo_rx, raw_gaps, raw_order;
    uint32_t topic_tx, topic_rx, topic_crc, topic_order, topic_stale, topic_invalid, topic_unsynced;
    uint32_t tx_accepted, tx_expired, tx_errors, rx_invalid, queue_peak, queue_used;
    uint32_t sync_ok, sync_samples, sync_rejected;
    int32_t sync_offset_ms;
    uint32_t last_peer_ms, peer_boot_id, online, permission, permission_revoked, command_ack;
    uint32_t busoff_count, max_tec, max_rec, last_lec, hardware_rx_lost;
    uint32_t init_error, system_clock_hz, can_clock_hz, reset_flags, firmware_tag;
    uint32_t last_raw_sequence, last_echo_sequence, last_topic_sequence; // 对照两端序号，不能只看发送次数。
    uint32_t bridge_published, bridge_rejected, bridge_read_sequence, bridge_valid; // 实际生产话题桥和订阅者结果。
    uint32_t can_submitted,can_completed,can_failed,can_cancelled,can_expired;
    uint32_t can_frames_accepted,can_frames_completed,can_frames_aborted,can_pending;
    uint32_t bridge_tx_submitted,bridge_tx_completed,bridge_tx_failed;
    uint32_t bridge_request_id,bridge_request_state,bridge_request_accepted,bridge_request_completed,bridge_request_pending;
    uint32_t bridge_last_complete_id,bridge_last_complete_frames;
    uint32_t publish_sequence; // 运行态统计发布号；奇数表示复制中，偶数表示完整。
    uint32_t rtos_comm_runs,rtos_app_runs,rtos_switches,rtos_idle_runs;
    uint32_t rtos_comm_gap_us,rtos_app_jitter_us,rtos_comm_stack_free,rtos_app_stack_free;
    uint32_t rtos_min_heap,rtos_fault,rx_queue_peak,rx_queue_overflow,rx_dispatch_lag_ms,rx_registered;
    uint32_t time_frames_rx,time_errors,time_uncertainty_ms;
    uint32_t app_can_submitted,app_can_completed,app_can_failed,app_can_rx,app_can_order;
    uint32_t app_message_checks,app_message_corrupt;
    uint32_t rtos_publish_sequence; // ABI4发布时最后写入；旧ABI3前缀保持位置不变。
} DualBenchDiagnostics;
/** @brief 外部生产对时入口；未绑定时保留纯C测试使用的内置时间交换。 */
typedef struct {
    void *context; /**< 已初始化且长期保存的对时实例。 */
    uint8_t (*map)(void *,uint32_t,uint32_t,uint32_t *,uint32_t *); /**< 远端来源换算及误差毫秒。 */
    TimeMappingStatus_t (*state)(void *,uint32_t,TimeMappingState_t *); /**< 不续期地读取同步状态。 */
    void (*reset)(void *); /**< 输入失效时取消旧交换并清除映射。 */
} DualBenchTimeSource;
/** @brief 队列只保存副本；deadline 是来源提交时的绝对毫秒期限。 */
typedef struct { DualBenchFrame frame; uint32_t deadline_ms; } DualBenchQueued;
/** @brief 调用者长期保存的核心状态，只允许同一任务串行访问。 */
typedef struct {
    DualBenchDiagnostics diagnostics;
    TimeMapping_t time;
    CanTopicReceiver_t receiver;
    DualBenchQueued queue[DUAL_BENCH_QUEUE_CAPACITY];
    CanTopicFrame_t last_packet[CAN_TOPIC_MAX_FRAMES];
    uint32_t head, count, last_packet_count, raw_sequence, topic_sequence, last_topic_sequence;
    uint32_t last_raw_sequence, last_raw_ms, last_topic_ms, next_raw_ms, next_topic_ms, next_sync_ms;
    uint32_t sync_t1, sync_t2, sync_t3, sync_parts, sync_sequence;
    uint32_t arm_nonce, peer_arm_nonce, have_peer_arm, have_raw, have_topic, have_peer_boot;
    uint32_t tx_paused, injection, last_announce_ms;
    uint32_t peer_generation; // 本地累计的输入失效次数；不要求对端启动编号唯一。
    uint8_t wire_sequence;
    uint8_t (*topic_observer)(void *context, const CanTopicMessage_t *message, uint32_t now_ms); // 可选生产话题发布；返回0时不接受。
    void *topic_observer_context;
    uint8_t (*topic_sender)(void *context,const CanTopicMessage_t *message,uint32_t now_ms);
    void *topic_sender_context;
    DualBenchTimeSource external_time;
    uint32_t last_app_sequence,have_app_sequence;
} DualBench;

/** @brief 初始化指定角色的测试核心，不读硬件，不发送报文。
 * @param[out] bench 长期保存的对象，非NULL。
 * @param[in] role MC02=1、C板=2。
 * @param[in] boot_id 本次启动编号，非0；不能用于安全认证。
 * @param[in] now_ms 本机毫秒时刻，允许0和回绕。
 * @return 1成功；参数错误不修改输出。
 */
uint8_t DualBenchInit(DualBench *bench, uint32_t role, uint32_t boot_id, uint32_t now_ms);
/** @brief 串行推进周期发送、对时、命令和来源期限；建议每毫秒至少调用一次。
 * @param[in,out] bench 已初始化对象。
 * @param[in] now_ms 当前毫秒时刻。
 * @param[in] command 可为NULL；opcode 1暂停/恢复发送，2改变模拟使能编号，3注入下一条消息故障。
 * @note 注入参数：1旧时刻、2重复包、3逆序分片、4坏CRC、5丢中间片。模拟许可恢复必须有新的编号。
 */
void DualBenchTick(DualBench *bench, uint32_t now_ms, const DualBenchCommand *command);
/** @brief 派发一帧对端数据，不在中断调用。
 * @param[in,out] bench 已初始化对象。
 * @param[in] frame 标准数据帧，非NULL；错误ID/长度被拒绝。
 * @param[in] rx_ms 本机取出该帧的时刻，不可在重复派发时刷新。
 */
void DualBenchReceive(DualBench *bench, const DualBenchFrame *frame, uint32_t rx_ms);
/** @brief 按ISR接收时刻与当前派发时刻处理帧；排队不能刷新消息年龄。
 * @param[in,out] bench 已初始化、只由通信任务使用的状态。
 * @param[in] frame 非NULL帧；received_ms为ISR入队毫秒，now_ms为本轮任务毫秒。
 */
void DualBenchReceiveAt(DualBench *bench,const DualBenchFrame *frame,uint32_t received_ms,uint32_t now_ms);
/** @brief 撤销对端全部历史及模拟许可；生产对时检测到时钟回退时使用。
 * @param[in,out] bench 非NULL长期状态；仅通信任务调用。
 */
void DualBenchInvalidatePeer(DualBench *bench);
/** @brief 取队首副本；先丢弃已过期帧。暂停发送时不交付。
 * @param[in,out] bench 已初始化对象。
 * @param[in] now_ms 当前毫秒时刻。
 * @param[out] frame 非NULL，成功时写入；失败保持原值。
 * @return 1有帧，0没有可发帧。
 */
uint8_t DualBenchPeek(DualBench *bench, uint32_t now_ms, DualBenchFrame *frame);
/** @brief 下游队列复制成功后才出队；busy传0，错误传负值，成功传正值。
 * @param[in,out] bench 已初始化对象。
 * @param[in] result 下游复制结果；ABI3的tx_accepted是协议交付数，实际硬件计数见can_frames_accepted。
 */
void DualBenchTxResult(DualBench *bench, int result);
#endif
