/** @file vision_protocol_observer.h
 * @brief 无执行器的SP接收诊断；只复制原始数据、检查范围和记录期限。
 * @note 调用方须串行调用或持有任务临界区；本模块不发布控制话题。
 */
#ifndef VISION_PROTOCOL_OBSERVER_H
#define VISION_PROTOCOL_OBSERVER_H
#include "vision_protocol.h"

#define VISION_OBSERVER_MAGIC 0x4f425331u // OBS1，供探针确认记录种类。
#define VISION_OBSERVER_MAX_AGE_MS 50u // 从首个接收字节的时刻计算。
// 下列范围仅筛查诊断输入，不代表机械行程或允许的运动速度。
#define VISION_OBSERVER_YAW_MAX_RAD 1000.0f
#define VISION_OBSERVER_PITCH_MAX_RAD 1.5707964f
#define VISION_OBSERVER_RATE_MAX_RAD_S 100.0f
#define VISION_OBSERVER_ACCEL_MAX_RAD_S2 10000.0f

typedef enum {
    VISION_OBSERVER_REJECT_MODE = 1u,
    VISION_OBSERVER_REJECT_NONFINITE = 2u,
    VISION_OBSERVER_REJECT_RANGE = 4u,
    VISION_OBSERVER_REJECT_AGE = 8u
} VisionObserverReject_t;

typedef struct {
    uint32_t sequence; // 写入前为奇数，完成后为偶数；读前后应一致。
    uint32_t magic;
    uint32_t schema_version;
    uint32_t accepted_count;
    uint32_t rejected_count;
    uint32_t crc_error_count;
    uint32_t expired_count;
    uint32_t disconnected_count;
    uint32_t last_frame_ms; // 最近一次CRC正确帧的首字节时间，包括字段被拒绝的帧。
    uint32_t last_accepted_ms;
    uint32_t generation; // 最近一次通过字段检查的数据所属连接。
    uint32_t last_reject_mask;
    uint32_t fresh; // 只表示诊断数据在50ms内，不表示任何控制许可。
    Vision_Recv_s last_frame; // 保留历史，超时后仍可查最近收到的字段。
    Vision_Recv_s sample; // 新鲜且通过字段检查时复制，超时或断链后全零。
} VisionProtocolObserver_t;
_Static_assert(sizeof(VisionProtocolObserver_t) == 112u, "Observer schema 1 must stay 112 bytes");
extern volatile VisionProtocolObserver_t vision_protocol_observer;

/** @brief 清空诊断记录；初始化链路时调用，无外部输出。 */
void VisionProtocolObserverInit(void);
/** @brief 记录CRC正确的帧，检查模式、有限数和诊断范围。
 * @param[in] frame 可读整帧，NULL时不操作；线上CRC由生产流解析器检查。
 * @param[in] received_ms 首字节接收时间，允许0及uint32回绕。
 * @param[in] generation 当前连接代号；调用方须先检查连接仍有效。
 * @param[in] now_ms 当前毫秒时间；超过50ms的输入不刷新有效数据。
 */
void VisionProtocolObserverReceive(const Vision_Recv_s *frame, uint32_t received_ms,
                                   uint32_t generation, uint32_t now_ms);
/** @brief 更新诊断新鲜度与CRC累计数，不刷新原接收时间。
 * @param[in] now_ms 当前毫秒时间。
 * @param[in] connection_current 最近一次有效数据的连接是否仍有效。
 * @param[in] crc_errors 生产解析器累计CRC错误数。
 */
void VisionProtocolObserverPoll(uint32_t now_ms, uint8_t connection_current, uint32_t crc_errors);
#endif
