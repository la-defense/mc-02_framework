/** @file vision_protocol_observer.c
 * @brief SP诊断记录，无电机、控制话题或发射接口依赖。
 */
#include "vision_protocol_observer.h"
#include <math.h>
#include <string.h>

volatile VisionProtocolObserver_t vision_protocol_observer;

// 诊断计数达到上限后保持，避免回绕被误读为清零。
static uint32_t Increment(uint32_t value) { return value == UINT32_MAX ? value : value + 1u; }

void VisionProtocolObserverInit(void)
{
    memset((void *)&vision_protocol_observer, 0, sizeof(vision_protocol_observer));
    vision_protocol_observer.magic = VISION_OBSERVER_MAGIC;
    vision_protocol_observer.schema_version = 1u;
}

void VisionProtocolObserverReceive(const Vision_Recv_s *frame, uint32_t received_ms,
                                   uint32_t generation, uint32_t now_ms)
{
    if (frame == NULL) return;
    uint32_t rejected = 0u;
    if (frame->mode > 2u) rejected |= VISION_OBSERVER_REJECT_MODE; // 只接受协议的三种模式值。
    if (!isfinite(frame->yaw) || !isfinite(frame->yaw_vel) || !isfinite(frame->yaw_acc) ||
        !isfinite(frame->pitch) || !isfinite(frame->pitch_vel) || !isfinite(frame->pitch_acc))
        rejected |= VISION_OBSERVER_REJECT_NONFINITE; // NaN或无穷大不进入有效记录。
    if (fabsf(frame->yaw) > VISION_OBSERVER_YAW_MAX_RAD ||
        fabsf(frame->pitch) > VISION_OBSERVER_PITCH_MAX_RAD ||
        fabsf(frame->yaw_vel) > VISION_OBSERVER_RATE_MAX_RAD_S ||
        fabsf(frame->pitch_vel) > VISION_OBSERVER_RATE_MAX_RAD_S ||
        fabsf(frame->yaw_acc) > VISION_OBSERVER_ACCEL_MAX_RAD_S2 ||
        fabsf(frame->pitch_acc) > VISION_OBSERVER_ACCEL_MAX_RAD_S2)
        rejected |= VISION_OBSERVER_REJECT_RANGE; // 范围仅用于发现协议或单位错误。
    if ((uint32_t)(now_ms - received_ms) > VISION_OBSERVER_MAX_AGE_MS)
        rejected |= VISION_OBSERVER_REJECT_AGE; // 派发延迟也计入原始期限。

    ++vision_protocol_observer.sequence; // 标记记录正在修改。
    vision_protocol_observer.last_frame = *frame; // 保存被拒绝字段，便于定位发送端问题。
    vision_protocol_observer.last_frame_ms = received_ms;
    vision_protocol_observer.last_reject_mask = rejected;
    if (rejected != 0u) {
        vision_protocol_observer.rejected_count = Increment(vision_protocol_observer.rejected_count);
    } else {
        vision_protocol_observer.sample = *frame; // 只复制诊断值，不转成控制目标。
        vision_protocol_observer.last_accepted_ms = received_ms;
        vision_protocol_observer.generation = generation;
        vision_protocol_observer.accepted_count = Increment(vision_protocol_observer.accepted_count);
        vision_protocol_observer.fresh = 1u;
    }
    ++vision_protocol_observer.sequence; // 偶数表示本次写入完成。
}

void VisionProtocolObserverPoll(uint32_t now_ms, uint8_t connection_current, uint32_t crc_errors)
{
    const uint8_t expired = (uint8_t)((uint32_t)(now_ms - vision_protocol_observer.last_accepted_ms) >
                                     VISION_OBSERVER_MAX_AGE_MS); // 保留原接收时间，不以轮询续期。
    const uint8_t invalidate = (uint8_t)(vision_protocol_observer.fresh != 0u &&
                                         (connection_current == 0u || expired != 0u));
    if (invalidate == 0u && crc_errors == vision_protocol_observer.crc_error_count)
        return; // 没有变化时不改写记录，停止发送后可稳定地用探针读取历史。
    ++vision_protocol_observer.sequence; // 与接收入口共用同一写入序号。
    vision_protocol_observer.crc_error_count = crc_errors;
    if (vision_protocol_observer.fresh != 0u && (connection_current == 0u || expired != 0u)) {
        if (connection_current == 0u)
            vision_protocol_observer.disconnected_count = Increment(vision_protocol_observer.disconnected_count);
        else
            vision_protocol_observer.expired_count = Increment(vision_protocol_observer.expired_count);
        vision_protocol_observer.sample = (Vision_Recv_s){0}; // 清有效数据，保留历史字段和计数。
        vision_protocol_observer.fresh = 0u;
    }
    ++vision_protocol_observer.sequence;
}
