/**
 * @file master_process.c
 * @brief 视觉数据收发, SP+CRC16 协议(与上位机 sp_vision_25 对齐)
 *        按构建配置使用SP兼容帧或V2业务帧，并支持USB VCP或UART传输。
 */
#include "master_process.h"
#if MC02_BENCH_PROTOCOL_OBSERVER
#include "vision_protocol_observer.h"
#endif
#if MC02_BENCH_SMC_OBSERVER
#include "vision_smc_observer.h"
#endif
#include "crc.h"
#include "vision_protocol_v2.h"
#include "message_freshness.h"
#include "daemon.h"
#include "bsp_log.h"
#include "vision_transport_select.h"
#include "string.h"
#include "platform_sync.h"
#include <math.h>

#if defined(MC02_VISION_PROTOCOL_V2)
#include "../../application/topics/robot_topics.h"
#include "message_center.h"
#include "time_mapping.h"
#include "referee_snapshot.h"
#include "rm_referee.h"
#endif

static Vision_Recv_s recv_data;
static Vision_Send_s send_data;
static DaemonInstance *vision_daemon_instance;
static uint32_t vision_rx_count = 0;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
static uint32_t vision_mode2_count; // 用总数减去它，能发现被后续帧覆盖的跟踪或释放请求。
static uint32_t vision_request_count; // 同一批还有释放帧时，仍要知道刚收到过非零请求。
#endif
static uint32_t vision_tx_count = 0;
static uint32_t vision_tx_drop_count = 0;
static uint32_t vision_crc_error_count = 0;
static uint32_t vision_last_rx_ms = 0;
static uint8_t vision_has_valid_frame;
// 收发和连接事件由任务派发；共享计数与数据仍在任务临界区中更新。
// 平台毫秒时钟沿用 H723 原计数，不改变接收期限及回绕计算。
#if defined(MC02_VISION_PROTOCOL_V2)
static VisionV2Stream_t vision_v2_stream;
#else
static VisionSPStream_t vision_stream;
#endif
static volatile uint8_t vision_stream_reset_requested;
#if defined(MC02_VISION_PROTOCOL_V2)
#define VISION_V2_TIME_SYNC_PERIOD_MS 500u
#define VISION_V2_TIME_SYNC_RESPONSE_TIMEOUT_MS 100u

typedef struct
{
    VisionV2TimeSyncReply_t reply;
    uint32_t t1_ms;
    uint32_t t3_ms;
    uint32_t t4_ms;
    uint32_t generation;
} VisionV2TimeSyncReplyEvent_t;

typedef struct
{
    TimeMapping_t mapping;
    VisionV2TimeSyncReplyEvent_t reply_event;
    uint32_t next_request_id;
    uint32_t pending_request_id;
    uint32_t pending_t1_ms;
    uint32_t pending_generation;
    uint32_t last_probe_attempt_ms;
    uint32_t sync_generation;
    uint32_t probes_accepted;
    uint32_t probe_timeouts;
    uint32_t rejected_replies;
    VisionTimeSyncLastResult_t last_result;
    uint8_t mapping_initialized;
    uint8_t request_pending;
    uint8_t probe_attempted;
    uint8_t reply_ready;
    uint8_t reset_requested;
    uint8_t generation_valid;
} VisionV2TimeSync_t;

static MessagePublisher_t *vision_v2_aim_publisher;
static MessagePublisher_t *vision_v2_navigation_publisher;
static MessagePublisher_t *vision_v2_posture_publisher;
static MessageSubscriber_t *vision_v2_posture_subscriber;
static MessagePublisher_t *vision_v2_imu_sample_publisher;
static MessageSubscriber_t *vision_v2_imu_sample_subscriber;
static uint16_t vision_v2_last_sequence[2];
static uint8_t vision_v2_sequence_valid[2];
static uint32_t vision_v2_sequence_generation;
static uint8_t vision_v2_sequence_generation_valid;
static uint32_t vision_v2_last_tx_ms;
static uint8_t vision_v2_has_tx;
static uint8_t vision_v2_next_tx_type;
static uint16_t vision_v2_tx_sequence;
static VisionV2TimeSync_t vision_v2_time_sync;
#endif

#ifdef VISION_USE_UART
#include "platform_uart.h"
static PlatformUartInstance *vision_usart_instance;
#endif

#ifdef VISION_USE_VCP
#include "usb_transport.h"
static uint32_t vision_usb_generation;
#endif

#if !defined(MC02_VISION_PROTOCOL_V2)
// 线上CRC通过后继续检查实际字段；解析不授予使能，控制端仍检查范围和当前许可。
static void VisionFrameReceived(void *context, const Vision_Recv_s *packet,
                                uint32_t received_ms, uint32_t generation)
{
    (void)context;
#if MC02_BENCH_PROTOCOL_OBSERVER
    PlatformTaskCriticalEnter(); // 与周期清理串行更新诊断记录。
    if (vision_stream_reset_requested == 0u && USBTransportGenerationIsCurrent(generation))
        VisionProtocolObserverReceive(packet, received_ms, generation, PlatformTimeNowMs());
    PlatformTaskCriticalExit();
#endif
    if (packet->mode > 2u || !isfinite(packet->yaw) || !isfinite(packet->yaw_vel) ||
        !isfinite(packet->yaw_acc) || !isfinite(packet->pitch) || !isfinite(packet->pitch_vel) ||
        !isfinite(packet->pitch_acc))
        return;
    PlatformTaskCriticalEnter();
    uint8_t current = (uint8_t)(vision_stream_reset_requested == 0u &&
        (uint32_t)(PlatformTimeNowMs() - received_ms) <= MESSAGE_DEFAULT_MAX_AGE_MS);
#ifdef VISION_USE_VCP
    current = (uint8_t)(current && USBTransportGenerationIsCurrent(generation));
#else
    (void)generation;
#endif
    if (current)
    {
#if !MC02_BENCH_SMC_OBSERVER
        // 试算版只更新接收统计，保留初始化时的全零命令。
        recv_data = *packet;
#endif
        vision_rx_count++;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
        if (packet->mode != 0u) ++vision_request_count; // 只数通过接收检查的帧，不改变最新目标。
        if (packet->mode == 2u) ++vision_mode2_count; // 计入完整有效帧，不代表已授予输出许可。
#endif
        vision_last_rx_ms = received_ms;
        vision_has_valid_frame = 1u;
#ifdef VISION_USE_VCP
        vision_usb_generation = generation;
#endif
        (void)DaemonReportAt(vision_daemon_instance, received_ms,
            DAEMON_REPORT_TRANSPORT_VALID | DAEMON_REPORT_DATA_PRESENT | DAEMON_REPORT_DATA_VALID);
    }
    PlatformTaskCriticalExit();
}
#endif

#if defined(MC02_VISION_PROTOCOL_V2)
// 调用者持有临界区，避免离线回调同时清除序号状态。
static uint8_t VisionV2SequenceIsNew(uint8_t type_index, uint16_t sequence)
{
    if (vision_v2_sequence_valid[type_index] == 0u)
        return 1u;
    const uint16_t distance = (uint16_t)(sequence - vision_v2_last_sequence[type_index]);
    return (uint8_t)(distance != 0u && distance <= 0x7fffu);
}

/* 新USB代际首个合法帧到来时清掉另一业务类型的旧快照，避免短暂重用上次连接命令。 */
static uint8_t VisionV2InvalidateInputSnapshots(const VisionV2Frame_t *frame,
                                                uint32_t now_ms)
{
    const VisionV2AimCommand_t no_aim = {0};
    const VisionV2NavigationCommand_t no_navigation = {0};
    return (uint8_t)(MessagePublishAt(vision_v2_aim_publisher, &no_aim,
        frame->source_time_ms, frame->received_time_ms, now_ms,
        MESSAGE_CLOCK_REMOTE_RAW) == MESSAGE_OK &&
        MessagePublishAt(vision_v2_navigation_publisher, &no_navigation,
        frame->source_time_ms, frame->received_time_ms, now_ms,
        MESSAGE_CLOCK_REMOTE_RAW) == MESSAGE_OK);
}

static void VisionV2RejectTimeReply(VisionTimeSyncLastResult_t result)
{
    PlatformTaskCriticalEnter();
    if (vision_v2_time_sync.rejected_replies != UINT32_MAX)
        ++vision_v2_time_sync.rejected_replies;
    vision_v2_time_sync.last_result = result;
    PlatformTaskCriticalExit();
}

// 接收任务只把匹配回应复制到单槽邮箱；时间映射由RobotTask独占更新。
static void VisionV2HandleTimeReply(const VisionV2Frame_t *frame)
{
    VisionV2TimeSyncReply_t reply = {0};
    if (VisionV2DecodeTimeSyncReply(frame->payload, frame->payload_length, &reply) !=
        VISION_V2_OK)
    {
        VisionV2RejectTimeReply(VISION_TIME_SYNC_RESULT_RESPONSE_REJECTED);
        return;
    }

    PlatformTaskCriticalEnter();
    if (vision_v2_time_sync.request_pending == 0u ||
        vision_v2_time_sync.pending_generation != frame->generation ||
        vision_v2_time_sync.pending_request_id != reply.request_id ||
        vision_v2_time_sync.reply_ready != 0u)
    {
        if (vision_v2_time_sync.rejected_replies != UINT32_MAX)
            ++vision_v2_time_sync.rejected_replies;
        vision_v2_time_sync.last_result = VISION_TIME_SYNC_RESULT_RESPONSE_REJECTED;
        PlatformTaskCriticalExit();
        return;
    }

    const uint32_t exchange_age_ms = frame->completed_time_ms -
        vision_v2_time_sync.pending_t1_ms;
    if (exchange_age_ms > INT32_MAX ||
        exchange_age_ms > VISION_V2_TIME_SYNC_RESPONSE_TIMEOUT_MS)
    {
        if (vision_v2_time_sync.rejected_replies != UINT32_MAX)
            ++vision_v2_time_sync.rejected_replies;
        vision_v2_time_sync.last_result = VISION_TIME_SYNC_RESULT_RESPONSE_REJECTED;
        PlatformTaskCriticalExit();
        return;
    }

    vision_v2_time_sync.reply_event.reply = reply;
    vision_v2_time_sync.reply_event.t1_ms = vision_v2_time_sync.pending_t1_ms;
    vision_v2_time_sync.reply_event.t3_ms = frame->source_time_ms;
    vision_v2_time_sync.reply_event.t4_ms = frame->completed_time_ms;
    vision_v2_time_sync.reply_event.generation = frame->generation;
    vision_v2_time_sync.reply_ready = 1u;
    PlatformTaskCriticalExit();
}

// 每类命令独立检查序号与本地接收年龄，再发布原始远端时刻。
static void VisionV2FrameReceived(void *context, const VisionV2Frame_t *frame)
{
    (void)context;
    if (frame == NULL)
        return;
#ifdef VISION_USE_VCP
    // USB重连后旧块可能仍在任务队列里，不能让它恢复旧连接的命令。
    if (!USBTransportGenerationIsCurrent(frame->generation))
        return;
#endif
    const uint32_t now_ms = PlatformTimeNowMs();
    if (frame->type == VISION_V2_TIME_SYNC_REPLY)
    {
        VisionV2HandleTimeReply(frame);
        return;
    }
    // 探测方向固定为MCU到PC，收到反向探测不能当作控制命令处理。
    if (frame->type == VISION_V2_TIME_SYNC_PROBE)
        return;
    if ((uint32_t)(now_ms - frame->received_time_ms) > VISION_V2_NAV_MAX_AGE_MS)
        return;

    MessageStatus_t message_status = MESSAGE_ERR_TOPIC;
    uint8_t type_index = 0u;
    VisionV2AimCommand_t aim;
    VisionV2NavigationCommand_t navigation;
    if (frame->type == VISION_V2_AIM_COMMAND)
    {
        if ((uint32_t)(now_ms - frame->received_time_ms) > VISION_V2_AIM_MAX_AGE_MS ||
            VisionV2DecodeAim(frame->payload, frame->payload_length, &aim) != VISION_V2_OK)
            return;
    }
    else if (frame->type == VISION_V2_NAVIGATION_COMMAND)
    {
        type_index = 1u;
        if (VisionV2DecodeNavigation(frame->payload, frame->payload_length,
                                     &navigation) != VISION_V2_OK)
            return;
    }
    else
        return;

    PlatformTaskCriticalEnter();
    if (vision_v2_sequence_generation_valid == 0u ||
        frame->generation != vision_v2_sequence_generation)
    {
        if (vision_v2_sequence_generation_valid != 0u &&
            VisionV2InvalidateInputSnapshots(frame, now_ms) == 0u)
        {
            PlatformTaskCriticalExit();
            return;
        }
        memset(vision_v2_sequence_valid, 0, sizeof(vision_v2_sequence_valid));
        vision_v2_sequence_generation = frame->generation;
        vision_v2_sequence_generation_valid = 1u;
    }
    // 首帧或整条链路已过期后，允许上位机从任意新序号恢复。
    const uint8_t link_restart = (uint8_t)(vision_has_valid_frame == 0u ||
        (uint32_t)(now_ms - vision_last_rx_ms) > 300u);
    if (link_restart != 0u)
        memset(vision_v2_sequence_valid, 0, sizeof(vision_v2_sequence_valid));

    if (frame->type == VISION_V2_AIM_COMMAND)
    {
        if (!VisionV2SequenceIsNew(type_index, frame->sequence))
        {
            PlatformTaskCriticalExit();
            return;
        }
        message_status = MessagePublishAt(vision_v2_aim_publisher, &aim,
            frame->source_time_ms, frame->received_time_ms, now_ms, MESSAGE_CLOCK_REMOTE_RAW);
    }
    else
    {
        if (!VisionV2SequenceIsNew(type_index, frame->sequence))
        {
            PlatformTaskCriticalExit();
            return;
        }
        message_status = MessagePublishAt(vision_v2_navigation_publisher, &navigation,
            frame->source_time_ms, frame->received_time_ms, now_ms, MESSAGE_CLOCK_REMOTE_RAW);
    }

    if (message_status != MESSAGE_OK)
    {
        PlatformTaskCriticalExit();
        return;
    }
    vision_v2_last_sequence[type_index] = frame->sequence;
    vision_v2_sequence_valid[type_index] = 1u;
    vision_rx_count++;
    vision_last_rx_ms = frame->received_time_ms;
    vision_has_valid_frame = 1u;
#ifdef VISION_USE_VCP
    vision_usb_generation = frame->generation;
#endif
    (void)DaemonReportAt(vision_daemon_instance, frame->received_time_ms,
        DAEMON_REPORT_TRANSPORT_VALID | DAEMON_REPORT_DATA_PRESENT | DAEMON_REPORT_DATA_VALID);
    PlatformTaskCriticalExit();
}
#endif

// 只有解析调用者清理候选数组；其他任务只置请求标志，避免清零与解析交错。
static void VisionFeedBlock(const uint8_t *data, size_t length, uint32_t received_ms,
                            uint32_t sequence, uint32_t generation)
{
    PlatformTaskCriticalEnter();
    uint8_t reset = vision_stream_reset_requested;
    vision_stream_reset_requested = 0u;
    PlatformTaskCriticalExit();
    if (reset)
    {
#if !defined(MC02_VISION_PROTOCOL_V2)
        VisionProtocolStreamReset(&vision_stream);
#else
        VisionV2StreamReset(&vision_v2_stream);
#endif
    }
    uint32_t errors = 0u;
#if defined(MC02_VISION_PROTOCOL_V2)
    (void)VisionV2StreamFeed(&vision_v2_stream, data, length, received_ms, sequence,
        generation, PlatformTimeNowMs(), VisionV2FrameReceived, NULL, &errors);
#else
    (void)VisionProtocolStreamFeed(&vision_stream, data, length, received_ms, sequence,
        generation, PlatformTimeNowMs(), VisionFrameReceived, NULL, &errors);
#endif
    PlatformTaskCriticalEnter();
    vision_crc_error_count += errors;
    PlatformTaskCriticalExit();
}

#ifdef VISION_USE_UART
static void VisionUartRxCallback(void *context, const USART_RxBlock_t *block)
{
    (void)context;
    if (block == NULL) return;
    VisionFeedBlock(block->data, block->length, block->received_ms, block->sequence, 1u);
}
#endif

// 离线时清旧命令、接收时间和有效标记；UART 配置还会重新准备接收。
static void VisionOfflineCallback(const DaemonEvent_t *event, void *id)
{
    (void)id;
    if (event == NULL || event->state != DAEMON_SOURCE_OFFLINE)
        return;
    PlatformTaskCriticalEnter();
    memset(&recv_data, 0, sizeof(recv_data));
    vision_last_rx_ms = 0u;
    vision_has_valid_frame = 0u;
    vision_stream_reset_requested = 1u;
#if defined(MC02_VISION_PROTOCOL_V2)
    memset(vision_v2_sequence_valid, 0, sizeof(vision_v2_sequence_valid));
#endif
    PlatformTaskCriticalExit();
#ifdef VISION_USE_UART
    PlatformUartRestartReceive(vision_usart_instance);
#endif
    BSP_LOG_EVENT_0(EV_MODULES_MASTER_MACHINE_MASTER_PROCESS_C_01);
}

void VisionUpdateTx(uint8_t mode,
                    float q0, float q1, float q2, float q3,
                    float yaw, float yaw_vel,
                    float pitch, float pitch_vel,
                    float bullet_speed, uint16_t bullet_count)
{
    PlatformTaskCriticalEnter();
    send_data.head[0] = 'S';
    send_data.head[1] = 'P';
    send_data.mode = mode;

    send_data.q[0] = q0;
    send_data.q[1] = q1;
    send_data.q[2] = q2;
    send_data.q[3] = q3;

    send_data.yaw = yaw;
    send_data.yaw_vel = yaw_vel;
    send_data.pitch = pitch;
    send_data.pitch_vel = pitch_vel;
    send_data.bullet_speed = bullet_speed;
    send_data.bullet_count = bullet_count;
    PlatformTaskCriticalExit();

#if defined(MC02_VISION_PROTOCOL_V2)
    VisionV2PostureStatus_t posture = {
        .valid_flags = mode != 0u ?
            (VISION_V2_POSTURE_ORIENTATION_VALID | VISION_V2_POSTURE_RATE_VALID) : 0u,
        .robot_state = mode != 0u ? 1u : 0u,
        .quaternion_wxyz = {q0, q1, q2, q3},
        .yaw_rad = yaw,
        .yaw_rate_rad_s = yaw_vel,
        .pitch_rad = pitch,
        .pitch_rate_rad_s = pitch_vel,
    };
    if (!isfinite(q0) || !isfinite(q1) || !isfinite(q2) || !isfinite(q3) ||
        !isfinite(yaw) || !isfinite(yaw_vel) || !isfinite(pitch) || !isfinite(pitch_vel))
    {
        memset(&posture, 0, sizeof(posture));
    }
    (void)MessagePublishNow(vision_v2_posture_publisher, &posture);
#endif
}

VisionIMUSampleUpdateStatus_t VisionUpdateIMUSample(const VisionIMUSample_t *sample)
{
    if (sample == NULL)
        return VISION_IMU_SAMPLE_UPDATE_ERR_ARGUMENT;
    if (sample->valid > 1u ||
        (sample->valid != 0u && sample->sample_sequence == 0u) ||
        (sample->valid == 0u && (sample->sample_sequence != 0u ||
                                 sample->sample_time_ms != 0u ||
                                 sample->acceleration_m_s2[0] != 0.0f ||
                                 sample->acceleration_m_s2[1] != 0.0f ||
                                 sample->acceleration_m_s2[2] != 0.0f)))
        return VISION_IMU_SAMPLE_UPDATE_ERR_VALUE;
    if (sample->valid != 0u &&
        (!isfinite(sample->acceleration_m_s2[0]) ||
         !isfinite(sample->acceleration_m_s2[1]) ||
         !isfinite(sample->acceleration_m_s2[2])))
        return VISION_IMU_SAMPLE_UPDATE_ERR_VALUE;

#if defined(MC02_VISION_PROTOCOL_V2)
    if (vision_v2_imu_sample_publisher == NULL)
        return VISION_IMU_SAMPLE_UPDATE_ERR_NOT_INITIALIZED;

    const uint32_t now_ms = PlatformTimeNowMs();
    // 无效标记没有传感器来源时刻；本地发布时间仅用于保留它到下一发送轮次。
    const uint32_t freshness_time_ms = sample->valid != 0u ? sample->sample_time_ms : now_ms;
    if (MessagePublishAt(vision_v2_imu_sample_publisher, sample, freshness_time_ms,
                         now_ms, now_ms, MESSAGE_CLOCK_LOCAL) != MESSAGE_OK)
        return VISION_IMU_SAMPLE_UPDATE_ERR_PUBLISH;
    return VISION_IMU_SAMPLE_UPDATE_OK;
#else
    return VISION_IMU_SAMPLE_UPDATE_ERR_UNAVAILABLE;
#endif
}

#ifdef VISION_USE_VCP
static void VisionVcpRxCallback(void *context, const USBRxBlock_t *block)
{
    (void)context;
    if (block == NULL) return;
    VisionFeedBlock(block->data, block->length, block->received_ms, block->sequence, block->generation);
}
static void VisionVcpLinkChanged(void *context, uint32_t generation, USBLinkReason_t reason)
{
    (void)context; (void)generation; (void)reason;
    PlatformTaskCriticalEnter();
    // 新连接可能已先收到首帧；迟一点执行的连接通知不能再清掉这份新数据。
    if (!vision_has_valid_frame || vision_usb_generation != generation ||
        !USBTransportGenerationIsCurrent(generation))
    {
        memset(&recv_data, 0, sizeof(recv_data));
        vision_has_valid_frame = 0u;
        vision_last_rx_ms = 0u;
        vision_stream_reset_requested = 1u;
    }
#if defined(MC02_VISION_PROTOCOL_V2)
    if (vision_v2_time_sync.generation_valid != 0u &&
        vision_v2_time_sync.sync_generation != generation)
        vision_v2_time_sync.reset_requested = 1u;
#endif
    PlatformTaskCriticalExit();
}
static void VisionVcpTxCompleted(void *context, const USBTxEvent_t *event)
{
    (void)context;
    if (event->result != USB_TX_COMPLETE)
    { PlatformTaskCriticalEnter(); ++vision_tx_drop_count; PlatformTaskCriticalExit(); }
}
#endif

Vision_Recv_s *VisionInit(PlatformUartPort_t port)
{
#if defined(VISION_USE_UART) && !defined(VISION_USE_VCP)
    // UART 模式先确认板级绑定，避免无效配置留下话题或守护实例。
    if (!PlatformUartIsBound(port))
        return NULL;
#else
    // USB 模式没有 UART 依赖，未选择传输方式时也无需查询串口。
    (void)port;
#endif
#if MC02_BENCH_PROTOCOL_OBSERVER
    VisionProtocolObserverInit();
#endif
#if MC02_BENCH_SMC_OBSERVER
    VisionSmcObserverInit();
#endif
    memset(&recv_data, 0, sizeof(recv_data));
    memset(&send_data, 0, sizeof(send_data));
    vision_last_rx_ms = 0u;
    vision_has_valid_frame = 0u;
#if !defined(MC02_VISION_PROTOCOL_V2)
    VisionProtocolStreamReset(&vision_stream);
#else
    VisionV2StreamReset(&vision_v2_stream);
#endif
    vision_stream_reset_requested = 0u;
#if defined(MC02_VISION_PROTOCOL_V2)
    memset(vision_v2_sequence_valid, 0, sizeof(vision_v2_sequence_valid));
    vision_v2_sequence_generation = 0u;
    vision_v2_sequence_generation_valid = 0u;
    vision_v2_has_tx = 0u;
    vision_v2_next_tx_type = 0u;
    vision_v2_tx_sequence = 0u;
    memset(&vision_v2_time_sync, 0, sizeof(vision_v2_time_sync));
    vision_v2_time_sync.next_request_id = 1u;
    if (TimeMappingInit(&vision_v2_time_sync.mapping, NULL) != TIME_MAPPING_OK)
        return NULL;
    vision_v2_time_sync.mapping_initialized = 1u;
    if (RobotTopicsInit() == 0u)
        return NULL;
    vision_v2_aim_publisher = MessagePublisherRegister(ROBOT_TOPIC_VISION_AIM,
        ROBOT_TOPIC_ENDPOINT_VISION);
    vision_v2_navigation_publisher = MessagePublisherRegister(ROBOT_TOPIC_VISION_NAVIGATION,
        ROBOT_TOPIC_ENDPOINT_VISION);
    vision_v2_posture_publisher = MessagePublisherRegister(ROBOT_TOPIC_VISION_POSTURE,
        ROBOT_TOPIC_ENDPOINT_INS);
    vision_v2_posture_subscriber = MessageSubscriberRegister(ROBOT_TOPIC_VISION_POSTURE,
        ROBOT_TOPIC_ENDPOINT_VISION);
    vision_v2_imu_sample_publisher = MessagePublisherRegister(ROBOT_TOPIC_VISION_IMU_SAMPLE,
        ROBOT_TOPIC_ENDPOINT_INS);
    vision_v2_imu_sample_subscriber = MessageSubscriberRegister(ROBOT_TOPIC_VISION_IMU_SAMPLE,
        ROBOT_TOPIC_ENDPOINT_VISION);
    if (vision_v2_aim_publisher == NULL || vision_v2_navigation_publisher == NULL ||
        vision_v2_posture_publisher == NULL || vision_v2_posture_subscriber == NULL ||
        vision_v2_imu_sample_publisher == NULL || vision_v2_imu_sample_subscriber == NULL)
        return NULL;
#endif

    Daemon_Init_Config_s daemon_conf = {
        .transport_timeout_ms =
#if defined(MC02_VISION_PROTOCOL_V2)
            300u,
#else
            50u,
#endif
        .data_timeout_ms =
#if defined(MC02_VISION_PROTOCOL_V2)
            300u,
#else
            50u,
#endif
        .startup_grace_ms = 1000u,
        .event_max_age_ms = 1000u,
        .source_id = 0x7002u,
        .event_capacity = 1u,
        .consumer_id = DAEMON_CONSUMER_ROBOT_TASK,
        .event_policy = DAEMON_EVENT_COALESCED_STATE,
        .consumer_mode = DAEMON_CONSUMER_BOUND_TASK,
        .event_handler = VisionOfflineCallback,
        .owner_id = NULL,
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);
    if (vision_daemon_instance == NULL)
        return NULL;

#ifdef VISION_USE_VCP
    USBTransportConfig_t conf = {VisionVcpRxCallback, VisionVcpTxCompleted, VisionVcpLinkChanged, NULL};
    if (USBTransportInit(&conf) != USB_OK)
    {
        (void)DaemonUnregister(vision_daemon_instance);
        vision_daemon_instance = NULL;
        return NULL;
    }
#elif defined(VISION_USE_UART)
    PlatformUartConfig conf = {0}; // 未使用的发送检查保持空值。
#if defined(MC02_VISION_PROTOCOL_V2)
    conf.context = &vision_v2_stream;
#else
    conf.context = &vision_stream;
#endif
    conf.receive = VisionUartRxCallback; // 保持视觉流接收与拼帧逻辑。
    conf.receive_capacity = VISION_RECV_SIZE * 2; // 沿用原来的双帧接收容量。
    vision_usart_instance = PlatformUartRegister(port, &conf); // 由平台解析逻辑串口并启动接收。
    if (vision_usart_instance == NULL)
    {
        (void)DaemonUnregister(vision_daemon_instance);
        vision_daemon_instance = NULL;
        return NULL;
    }
#else
    BSP_LOG_EVENT_0(EV_MODULES_MASTER_MACHINE_MASTER_PROCESS_C_02);
    (void)DaemonUnregister(vision_daemon_instance);
    vision_daemon_instance = NULL;
    return NULL;
#endif

    return &recv_data;
}

// 即使没有离线回调，读取或发送时也检查 50 ms 时限，避免旧目标继续使用。
static void VisionExpireIfStale(uint32_t now_ms)
{
    PlatformTaskCriticalEnter();
#if MC02_BENCH_PROTOCOL_OBSERVER
    VisionProtocolObserverPoll(now_ms,
        USBTransportGenerationIsCurrent(vision_protocol_observer.generation), vision_crc_error_count);
#endif
#if defined(MC02_VISION_PROTOCOL_V2)
    const uint32_t link_max_age_ms = 300u;
#else
    const uint32_t link_max_age_ms = MESSAGE_DEFAULT_MAX_AGE_MS;
#endif
    uint8_t expired = (uint8_t)((uint32_t)(now_ms - vision_last_rx_ms) > link_max_age_ms);
#ifdef VISION_USE_VCP
    expired = (uint8_t)(expired || !USBTransportGenerationIsCurrent(vision_usb_generation));
#endif
    if (vision_has_valid_frame != 0u && expired)
    {
        memset(&recv_data, 0, sizeof(recv_data));
        vision_has_valid_frame = 0u;
    }
    PlatformTaskCriticalExit();
}

#ifdef VISION_USE_UART
static USARTTxEvent_t vision_uart_last_tx;
static void VisionTxCompleted(void *context, const USARTTxEvent_t *event)
{
    (void)context;
    PlatformTaskCriticalEnter();vision_uart_last_tx=*event;
    if(event->result!=USART_TX_COMPLETE)++vision_tx_drop_count;
    PlatformTaskCriticalExit();
}
#endif

#if defined(MC02_VISION_PROTOCOL_V2)
static uint8_t VisionV2BuildRefereeSummary(VisionV2RefereeSummary_t *summary)
{
    if (summary == NULL)
        return 0u;
    RefereeSnapshot_t snapshot;
    if (RefereeGetSnapshot(&snapshot) != REFEREE_OK)
        return 0u;

    memset(summary, 0, sizeof(*summary));
    const RefereeCommandSnapshot_t *robot = &snapshot.command[REF_CMD_ROBOT_STATE];
    if (robot->state == REFEREE_DATA_FRESH && isfinite(robot->data.robot_state.bullet_speed_limit_mps))
    {
        summary->valid_flags |= VISION_V2_REF_ROBOT_STATE_VALID;
        summary->robot_id = robot->data.robot_state.robot_id;
        summary->current_hp = robot->data.robot_state.current_hp;
        summary->maximum_hp = robot->data.robot_state.maximum_hp;
        summary->chassis_power_limit_w = robot->data.robot_state.chassis_power_limit_w;
        summary->bullet_speed_limit_m_s = robot->data.robot_state.bullet_speed_limit_mps;
        summary->power_output_flags = robot->data.robot_state.power_output_bits;
        summary->robot_state_source_ms = robot->source_rx_ms;
    }

    const RefereeCommandSnapshot_t *power = &snapshot.command[REF_CMD_POWER_HEAT];
    if (power->state == REFEREE_DATA_FRESH)
    {
        summary->valid_flags |= VISION_V2_REF_POWER_HEAT_VALID;
        summary->buffer_energy_j = power->data.power_heat.buffer_energy_j;
        summary->heat_17mm = power->data.power_heat.heat_17mm;
        summary->heat_42mm = power->data.power_heat.heat_42mm;
        summary->power_heat_source_ms = power->source_rx_ms;
    }

    const RefereeCommandSnapshot_t *shot = &snapshot.command[REF_CMD_SHOOT_DATA];
    if ((shot->state == REFEREE_DATA_FRESH || shot->state == REFEREE_DATA_EVENT_RECORDED) &&
        isfinite(shot->data.shoot_data.initial_speed_mps))
    {
        summary->valid_flags |= VISION_V2_REF_SHOOT_RECORD_VALID;
        summary->last_shot_frequency_hz = shot->data.shoot_data.frequency_hz;
        summary->last_shot_speed_m_s = shot->data.shoot_data.initial_speed_mps;
        summary->shoot_record_source_ms = shot->source_rx_ms;
    }
    return 1u;
}

static void VisionV2NoteTxResult(uint8_t accepted)
{
    PlatformTaskCriticalEnter();
    if (accepted != 0u)
    {
        vision_tx_count++;
        vision_v2_tx_sequence++;
    }
    else
        vision_tx_drop_count++;
    PlatformTaskCriticalExit();
}

static uint8_t VisionV2SubmitFrameAt(uint8_t type, uint32_t source_time_ms,
                                     const uint8_t *payload, size_t payload_length)
{
    uint8_t frame[VISION_V2_MAX_FRAME];
    size_t frame_length = 0u;
    const uint16_t sequence = vision_v2_tx_sequence;
    if (VisionV2EncodeFrame(type, sequence, source_time_ms, payload, payload_length,
                            frame, &frame_length) != VISION_V2_OK)
    {
        VisionV2NoteTxResult(0u);
        return 0u;
    }

    uint8_t accepted = 0u;
#ifdef VISION_USE_VCP
    uint32_t id = 0u;
    accepted = (uint8_t)(USBTransportSubmit(frame, frame_length, &id) == USB_ACCEPTED);
#elif defined(VISION_USE_UART)
    const USARTTxRequest_t request = {
        .data = frame,
        .length = frame_length,
        .mode = USART_TRANSFER_DMA,
        .timeout_ms = 100u,
        .complete = VisionTxCompleted,
        .guard = NULL,
        .context = NULL,
    };
    uint32_t id = 0u;
    accepted = (uint8_t)(PlatformUartSubmit(vision_usart_instance, &request, &id) ==
                         USART_SEND_ACCEPTED);
#else
    (void)frame;
    (void)frame_length;
#endif
    VisionV2NoteTxResult(accepted);
    return accepted;
}

static uint8_t VisionV2GetTransport(uint32_t *generation, uint8_t *ready)
{
    if (generation == NULL || ready == NULL)
        return 0u;
#ifdef VISION_USE_VCP
    USBTransportState_t state;
    if (USBTransportGetState(&state) != USB_OK)
        return 0u;
    *generation = state.generation;
    *ready = (uint8_t)(state.phase == USB_PHASE_READY);
    return 1u;
#elif defined(VISION_USE_UART)
    *generation = 1u;
    *ready = vision_usart_instance != NULL ? 1u : 0u;
    return 1u;
#else
    *generation = 0u;
    *ready = 0u;
    return 0u;
#endif
}

static void VisionV2ProcessTimeSync(uint32_t now_ms)
{
    uint32_t generation = 0u;
    uint8_t ready = 0u;
    const uint8_t have_transport = VisionV2GetTransport(&generation, &ready);
    (void)ready;

    uint8_t reset_mapping = 0u;
    uint8_t have_reply = 0u;
    VisionV2TimeSyncReplyEvent_t reply_event = {0};
    PlatformTaskCriticalEnter();
    if (have_transport != 0u &&
        (vision_v2_time_sync.generation_valid == 0u ||
         vision_v2_time_sync.sync_generation != generation))
    {
        vision_v2_time_sync.sync_generation = generation;
        vision_v2_time_sync.generation_valid = 1u;
        vision_v2_time_sync.reset_requested = 1u;
    }
    if (vision_v2_time_sync.reset_requested != 0u)
    {
        vision_v2_time_sync.reset_requested = 0u;
        vision_v2_time_sync.request_pending = 0u;
        vision_v2_time_sync.reply_ready = 0u;
        vision_v2_time_sync.probe_attempted = 0u;
        vision_v2_time_sync.last_result = VISION_TIME_SYNC_RESULT_RESET;
        reset_mapping = 1u;
    }
    else if (vision_v2_time_sync.reply_ready != 0u)
    {
        vision_v2_time_sync.reply_ready = 0u;
        if (vision_v2_time_sync.request_pending != 0u &&
            vision_v2_time_sync.reply_event.generation ==
                vision_v2_time_sync.pending_generation &&
            vision_v2_time_sync.reply_event.generation ==
                vision_v2_time_sync.sync_generation)
        {
            reply_event = vision_v2_time_sync.reply_event;
            vision_v2_time_sync.request_pending = 0u;
            have_reply = 1u;
        }
        else
        {
            if (vision_v2_time_sync.rejected_replies != UINT32_MAX)
                ++vision_v2_time_sync.rejected_replies;
            vision_v2_time_sync.last_result = VISION_TIME_SYNC_RESULT_RESPONSE_REJECTED;
        }
    }
    else if (vision_v2_time_sync.request_pending != 0u)
    {
        const uint32_t elapsed_ms = now_ms - vision_v2_time_sync.pending_t1_ms;
        if (elapsed_ms > INT32_MAX ||
            elapsed_ms > VISION_V2_TIME_SYNC_RESPONSE_TIMEOUT_MS)
        {
            vision_v2_time_sync.request_pending = 0u;
            vision_v2_time_sync.reply_ready = 0u;
            vision_v2_time_sync.probe_timeouts = vision_v2_time_sync.probe_timeouts != UINT32_MAX ?
                vision_v2_time_sync.probe_timeouts + 1u : UINT32_MAX;
            vision_v2_time_sync.last_result = VISION_TIME_SYNC_RESULT_TIMEOUT;
        }
    }
    PlatformTaskCriticalExit();

    if (reset_mapping != 0u)
    {
        PlatformTaskCriticalEnter();
        (void)TimeMappingReset(&vision_v2_time_sync.mapping);
        PlatformTaskCriticalExit();
    }
    if (have_reply != 0u)
    {
        PlatformTaskCriticalEnter();
        if (vision_v2_time_sync.reset_requested == 0u &&
            reply_event.generation == vision_v2_time_sync.sync_generation)
        {
            const TimeMappingStatus_t status = TimeMappingObserveExchange(
                &vision_v2_time_sync.mapping, reply_event.t1_ms,
                reply_event.reply.received_time_ms,
                reply_event.t3_ms,
                reply_event.t4_ms);
            if (status == TIME_MAPPING_OK)
            {
                if (vision_v2_time_sync.probes_accepted != UINT32_MAX)
                    ++vision_v2_time_sync.probes_accepted;
                vision_v2_time_sync.last_result = VISION_TIME_SYNC_RESULT_SAMPLE_ACCEPTED;
            }
            else
            {
                if (vision_v2_time_sync.rejected_replies != UINT32_MAX)
                    ++vision_v2_time_sync.rejected_replies;
                vision_v2_time_sync.last_result = VISION_TIME_SYNC_RESULT_RESPONSE_REJECTED;
            }
        }
        PlatformTaskCriticalExit();
    }
}

static uint8_t VisionV2TrySendTimeProbe(uint32_t now_ms)
{
    uint32_t generation = 0u;
    uint8_t ready = 0u;
    if (VisionV2GetTransport(&generation, &ready) == 0u || ready == 0u)
        return 0u;

    uint32_t request_id = 0u;
    PlatformTaskCriticalEnter();
    const uint8_t period_elapsed = (uint8_t)(vision_v2_time_sync.probe_attempted == 0u ||
        (uint32_t)(now_ms - vision_v2_time_sync.last_probe_attempt_ms) >=
            VISION_V2_TIME_SYNC_PERIOD_MS);
    if (vision_v2_time_sync.request_pending != 0u || period_elapsed == 0u)
    {
        PlatformTaskCriticalExit();
        return 0u;
    }

    request_id = vision_v2_time_sync.next_request_id;
    if (request_id == 0u)
        request_id = 1u;
    vision_v2_time_sync.next_request_id = request_id + 1u;
    if (vision_v2_time_sync.next_request_id == 0u)
        vision_v2_time_sync.next_request_id = 1u;
    vision_v2_time_sync.pending_request_id = request_id;
    vision_v2_time_sync.pending_t1_ms = now_ms;
    vision_v2_time_sync.pending_generation = generation;
    vision_v2_time_sync.request_pending = 1u;
    vision_v2_time_sync.last_probe_attempt_ms = now_ms;
    vision_v2_time_sync.probe_attempted = 1u;
    vision_v2_time_sync.last_result = VISION_TIME_SYNC_RESULT_WAITING;
    PlatformTaskCriticalExit();

    const VisionV2TimeSyncProbe_t probe = {.request_id = request_id};
    uint8_t payload[4];
    if (VisionV2EncodeTimeSyncProbe(&probe, payload, sizeof(payload)) != VISION_V2_OK)
    {
        PlatformTaskCriticalEnter();
        if (vision_v2_time_sync.request_pending != 0u &&
            vision_v2_time_sync.pending_request_id == request_id)
            vision_v2_time_sync.request_pending = 0u;
        vision_v2_time_sync.last_result = VISION_TIME_SYNC_RESULT_SEND_REJECTED;
        PlatformTaskCriticalExit();
        return 1u;
    }
    const uint8_t accepted = VisionV2SubmitFrameAt(VISION_V2_TIME_SYNC_PROBE,
        now_ms, payload, sizeof(payload));
    if (accepted == 0u)
    {
        PlatformTaskCriticalEnter();
        if (vision_v2_time_sync.request_pending != 0u &&
            vision_v2_time_sync.pending_request_id == request_id)
            vision_v2_time_sync.request_pending = 0u;
        vision_v2_time_sync.last_result = VISION_TIME_SYNC_RESULT_SEND_REJECTED;
        PlatformTaskCriticalExit();
    }
    return 1u;
}

static void VisionSendV2(void)
{
    const uint32_t now_ms = PlatformTimeNowMs();
    VisionExpireIfStale(now_ms);
    // 先收取单槽回应并检查超时，避免50ms状态发送节流影响映射更新。
    VisionV2ProcessTimeSync(now_ms);
    if (VisionV2TrySendTimeProbe(now_ms) != 0u)
        return;
    if (vision_v2_has_tx != 0u && (uint32_t)(now_ms - vision_v2_last_tx_ms) < 50u)
        return;
    vision_v2_has_tx = 1u;
    vision_v2_last_tx_ms = now_ms;

    const uint8_t report_type = vision_v2_next_tx_type;
    vision_v2_next_tx_type = (uint8_t)((vision_v2_next_tx_type + 1u) % 3u);

    uint8_t payload[VISION_V2_MAX_PAYLOAD];
    size_t payload_length = 0u;
    if (report_type == 0u)
    {
        VisionV2PostureStatus_t posture;
        MessageFreshness_t freshness;
        if (MessageReadSnapshot(vision_v2_posture_subscriber, &posture, sizeof(posture),
                                now_ms, &freshness) != MESSAGE_OK ||
            VisionV2EncodePosture(&posture, payload, sizeof(payload)) != VISION_V2_OK)
        {
            VisionV2NoteTxResult(0u);
            return;
        }
        (void)VisionV2GetPayloadSize(VISION_V2_POSTURE_STATUS, &payload_length);
        (void)VisionV2SubmitFrameAt(VISION_V2_POSTURE_STATUS, now_ms,
                                    payload, payload_length);
    }
    else if (report_type == 1u)
    {
        VisionV2RefereeSummary_t summary;
        if (VisionV2BuildRefereeSummary(&summary) == 0u ||
            VisionV2EncodeRefereeSummary(&summary, payload, sizeof(payload)) != VISION_V2_OK)
        {
            VisionV2NoteTxResult(0u);
            return;
        }
        (void)VisionV2GetPayloadSize(VISION_V2_REFEREE_SUMMARY, &payload_length);
        (void)VisionV2SubmitFrameAt(VISION_V2_REFEREE_SUMMARY, now_ms,
                                    payload, payload_length);
    }
    else
    {
        VisionIMUSample_t sample;
        const MessageStatus_t sample_status = MessageReadSnapshot(
            vision_v2_imu_sample_subscriber, &sample, sizeof(sample), now_ms, NULL);
        if (sample_status != MESSAGE_OK && sample_status != MESSAGE_ERR_EMPTY &&
            sample_status != MESSAGE_ERR_EXPIRED)
        {
            VisionV2NoteTxResult(0u);
            return;
        }

        VisionV2IMUSampleStatus_t status = {0};
        uint32_t source_time_ms = 0u;
        // 话题尚无样本或本地期限已过时仍发送明确无效帧，远端可撤销旧数值。
        if (sample_status == MESSAGE_OK && sample.valid == 1u && sample.sample_sequence != 0u &&
            (uint32_t)(now_ms - sample.sample_time_ms) <=
                VISION_V2_IMU_SAMPLE_MAX_SOURCE_AGE_MS)
        {
            status.valid = 1u;
            status.sample_sequence = sample.sample_sequence;
            memcpy(status.acceleration_m_s2, sample.acceleration_m_s2,
                   sizeof(status.acceleration_m_s2));
            source_time_ms = sample.sample_time_ms;
        }
        if (VisionV2EncodeIMUSampleStatus(&status, payload, sizeof(payload)) != VISION_V2_OK)
        {
            VisionV2NoteTxResult(0u);
            return;
        }
        (void)VisionV2GetPayloadSize(VISION_V2_IMU_SAMPLE_STATUS, &payload_length);
        (void)VisionV2SubmitFrameAt(VISION_V2_IMU_SAMPLE_STATUS, source_time_ms,
                                    payload, payload_length);
    }
}
#endif

void VisionSend(void)
{
#if defined(MC02_VISION_PROTOCOL_V2)
    VisionSendV2();
    return;
#elif MC02_BENCH_SMC_OBSERVER
    // 裸板试算只接收。临界区内复制完整记录，退出后再计算，不向 USB 提交任何包。
    PlatformTaskCriticalEnter();
    const uint32_t now_ms = PlatformTimeNowMs(); // 接收回调不能在取时刻与复制之间换帧。
    const uint8_t current = !vision_stream_reset_requested &&
        USBTransportGenerationIsCurrent(vision_protocol_observer.generation); // 断链后先清有效数据。
    VisionProtocolObserverPoll(now_ms, current, vision_crc_error_count); // CRC 错误也会打断连续样本。
    const VisionProtocolObserver_t record = vision_protocol_observer;
    PlatformTaskCriticalExit();
    VisionSmcObserverStep(&record, now_ms);
#else
    VisionExpireIfStale(PlatformTimeNowMs());
#if MC02_BENCH_PROTOCOL_OBSERVER
    // 无主机打开串口时，主动IN发送会超时并耗尽USB恢复次数；诊断版先收有效帧再回报。
    if (vision_protocol_observer.fresh == 0u)
        return; // 原接收超过50ms或断链后也停止回包，不为无人读取持续建立发送。
#endif
    // 两种传输都在提交时复制；组包使用本次独占的局部内容。
    Vision_Send_s tx_pkt;
    PlatformTaskCriticalEnter();
    tx_pkt = send_data;
    PlatformTaskCriticalExit();
    tx_pkt.head[0] = 'S';
    tx_pkt.head[1] = 'P';
    uint32_t crc;
    // CRC 失败时不提交本帧，旧缓冲区不能冒充本次有效状态。
    if (CRCCompute(CRC16_SP_REFEREE, (const uint8_t *)&tx_pkt,
                   sizeof(Vision_Send_s) - 2u, &crc) != CRC_OK)
        return;
    tx_pkt.crc16 = (uint16_t)crc;

#ifdef VISION_USE_VCP
    uint32_t id;
    USBStatus_t usb_status = USBTransportSubmit((const uint8_t *)&tx_pkt, sizeof(tx_pkt), &id);
    PlatformTaskCriticalEnter();
    if (usb_status == USB_ACCEPTED)
        vision_tx_count++;
    else
        vision_tx_drop_count++;
    PlatformTaskCriticalExit();
#elif defined(VISION_USE_UART)
    uint32_t id;
    USARTTxRequest_t request={(const uint8_t *)&tx_pkt,sizeof(tx_pkt),USART_TRANSFER_DMA,
        20u,VisionTxCompleted,NULL,NULL};
    if(PlatformUartSubmit(vision_usart_instance,&request,&id)==USART_SEND_ACCEPTED)
        vision_tx_count++;
    else { PlatformTaskCriticalEnter();++vision_tx_drop_count;PlatformTaskCriticalExit(); }
#endif
#endif
}

void VisionGetStatus(Vision_Status_t *status)
{
    VisionGetSnapshot(NULL, status);
}

void VisionGetSnapshot(Vision_Recv_s *frame, Vision_Status_t *status)
{
    VisionExpireIfStale(PlatformTimeNowMs());
    PlatformTaskCriticalEnter();
    // 两个输出可各自省略；需要哪份数据就复制哪份，整个复制过程放在一起。
    if (frame != NULL)
        *frame = recv_data;
    if (status != NULL)
    {
        status->has_valid_frame = vision_has_valid_frame;
        status->online = (vision_has_valid_frame != 0u && vision_daemon_instance != NULL &&
                          DaemonIsOnline(vision_daemon_instance) > 0) ? 1 : 0;
        status->mode = recv_data.mode;
        status->last_rx_ms = vision_last_rx_ms;
        status->rx_count = vision_rx_count;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
        status->mode2_count = vision_mode2_count;
        status->request_count = vision_request_count; // 和最新帧一起读，避免跨两次接收判断。
#endif
        status->tx_count = vision_tx_count;
        status->tx_drop_count = vision_tx_drop_count;
        status->crc_error_count = vision_crc_error_count;
#ifdef VISION_USE_UART
        status->uart_last_tx = vision_uart_last_tx;
#else
        memset(&status->uart_last_tx,0,sizeof(status->uart_last_tx));
#endif
        status->bullet_speed = send_data.bullet_speed;
        status->bullet_count = send_data.bullet_count;
    }
    PlatformTaskCriticalExit();
}

VisionTimeSyncStatus_t VisionGetTimeSyncSnapshot(VisionTimeSyncSnapshot_t *output)
{
    if (output == NULL)
        return VISION_TIME_SYNC_ERR_ARGUMENT;
#if defined(MC02_VISION_PROTOCOL_V2)
    TimeMapping_t mapping;
    VisionTimeSyncSnapshot_t candidate = {0};
    uint8_t initialized = 0u;
    PlatformTaskCriticalEnter();
    initialized = vision_v2_time_sync.mapping_initialized;
    if (initialized != 0u)
    {
        mapping = vision_v2_time_sync.mapping;
        candidate.request_pending = vision_v2_time_sync.request_pending;
        candidate.request_id = vision_v2_time_sync.request_pending != 0u ?
            vision_v2_time_sync.pending_request_id : 0u;
        candidate.probes_accepted = vision_v2_time_sync.probes_accepted;
        candidate.probe_timeouts = vision_v2_time_sync.probe_timeouts;
        candidate.rejected_replies = vision_v2_time_sync.rejected_replies;
        candidate.transport_generation = vision_v2_time_sync.sync_generation;
        candidate.last_result = vision_v2_time_sync.last_result;
    }
    PlatformTaskCriticalExit();
    if (initialized == 0u)
        return VISION_TIME_SYNC_ERR_NOT_INITIALIZED;

    TimeMappingState_t mapping_state = {0};
    if (TimeMappingGetState(&mapping, PlatformTimeNowMs(), &mapping_state) != TIME_MAPPING_OK)
        return VISION_TIME_SYNC_ERR_TIME;
    candidate.remote_minus_local_ms = mapping_state.remote_minus_local_ms;
    candidate.sample_age_ms = mapping_state.sample_age_ms;
    candidate.last_round_trip_ms = mapping_state.last_round_trip_ms;
    candidate.synchronized = mapping_state.synchronized;
    candidate.sample_count = mapping_state.sample_count;
    uint32_t current_generation = 0u;
    uint8_t transport_ready = 0u;
    if (VisionV2GetTransport(&current_generation, &transport_ready) == 0u ||
        transport_ready == 0u ||
        current_generation != candidate.transport_generation)
    {
        // 查询不执行复位，但连接已变时不把旧连接的偏差报告为可用。
        candidate.synchronized = 0u;
        candidate.sample_count = 0u;
    }
    *output = candidate;
    return VISION_TIME_SYNC_OK;
#else
    return VISION_TIME_SYNC_ERR_UNAVAILABLE;
#endif
}

VisionTimeSyncStatus_t VisionMapRemoteTime(uint32_t remote_ms,
                                           uint32_t now_local_ms,
                                           uint32_t *local_ms)
{
    if (local_ms == NULL)
        return VISION_TIME_SYNC_ERR_ARGUMENT;
#if defined(MC02_VISION_PROTOCOL_V2)
    TimeMapping_t mapping;
    uint32_t mapping_generation = 0u;
    uint8_t generation_valid = 0u;
    PlatformTaskCriticalEnter();
    const uint8_t initialized = vision_v2_time_sync.mapping_initialized;
    if (initialized != 0u)
    {
        mapping = vision_v2_time_sync.mapping;
        mapping_generation = vision_v2_time_sync.sync_generation;
        generation_valid = vision_v2_time_sync.generation_valid;
    }
    PlatformTaskCriticalExit();
    if (initialized == 0u)
        return VISION_TIME_SYNC_ERR_NOT_INITIALIZED;

    uint32_t current_generation = 0u;
    uint8_t transport_ready = 0u;
    if (VisionV2GetTransport(&current_generation, &transport_ready) == 0u ||
        transport_ready == 0u || generation_valid == 0u ||
        current_generation != mapping_generation)
        return VISION_TIME_SYNC_ERR_NOT_SYNCHRONIZED;

    const TimeMappingStatus_t status = TimeMappingRemoteToLocal(
        &mapping, remote_ms, now_local_ms, local_ms);
    switch (status)
    {
    case TIME_MAPPING_OK: return VISION_TIME_SYNC_OK;
    case TIME_MAPPING_ERR_ARGUMENT: return VISION_TIME_SYNC_ERR_ARGUMENT;
    case TIME_MAPPING_ERR_UNINITIALIZED: return VISION_TIME_SYNC_ERR_NOT_INITIALIZED;
    case TIME_MAPPING_ERR_NOT_SYNCHRONIZED: return VISION_TIME_SYNC_ERR_NOT_SYNCHRONIZED;
    case TIME_MAPPING_ERR_EXPIRED: return VISION_TIME_SYNC_ERR_EXPIRED;
    case TIME_MAPPING_ERR_TIME: return VISION_TIME_SYNC_ERR_TIME;
    default: return VISION_TIME_SYNC_ERR_TIME;
    }
#else
    (void)remote_ms;
    (void)now_local_ms;
    return VISION_TIME_SYNC_ERR_UNAVAILABLE;
#endif
}
