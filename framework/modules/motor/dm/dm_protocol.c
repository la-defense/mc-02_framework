/** @file dm_protocol.c
 * @brief 对称P/V/T量程的MIT直接力矩编解码；只操作调用者提供的内存。
 */
#include "dm_protocol.h"
#include <float.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

// 16位字段的最大乘数为65535*2，先限制量程，避免中间乘法溢出。
static uint8_t MaximumIsValid(float maximum)
{
    return (uint8_t)(isfinite(maximum) && maximum >= FLT_MIN && maximum <= FLT_MAX / 131072.0f);
}

uint8_t DMProtocolRangeIsValid(const DMProtocolRange_t *range)
{
    return (uint8_t)(range != NULL && MaximumIsValid(range->position_max) &&
        MaximumIsValid(range->velocity_max) && MaximumIsValid(range->torque_max));
}

// 保留原驱动的向零取整规则，端点先判断，避免超范围目标进入浮点运算。
static uint16_t EncodeSymmetric(float value, float maximum, uint8_t bits)
{
    const uint32_t last = (1u << bits) - 1u; // 位置16位，速度和力矩12位。
    if (value <= -maximum) return 0u; // 小于负端点时取报文最小值。
    if (value >= maximum) return (uint16_t)last; // 大于正端点时取报文最大值。
    const float mapped = (value + maximum) * (float)last / (2.0f * maximum); // 使用本台电机量程。
    return (uint16_t)mapped; // 映射值在0到last内，按旧协议取整数部分。
}

uint8_t DMProtocolEncodeTorque(const DMProtocolRange_t *range, float torque, uint8_t frame[8])
{
    if (frame == NULL || !DMProtocolRangeIsValid(range) || !isfinite(torque)) return 0u;
    const uint16_t p = EncodeSymmetric(0.0f,range->position_max,16u); // 直接力矩时不设位置目标。
    const uint16_t v = EncodeSymmetric(0.0f,range->velocity_max,12u); // 直接力矩时不设速度目标。
    const uint16_t t = EncodeSymmetric(torque,range->torque_max,12u); // 本台TMAX决定力矩编码。
    const uint8_t candidate[8] = {
        (uint8_t)(p >> 8u), (uint8_t)p, // 位置高、低字节。
        (uint8_t)(v >> 4u), (uint8_t)((v & 0x0fu) << 4u), // 速度占12位，KP高位为0。
        0u, 0u, // KP余位和KD高位均为0；未读取未知的KP_MAX/KD_MAX。
        (uint8_t)(t >> 8u), (uint8_t)t // KD低位为0，力矩占末12位。
    };
    memcpy(frame,candidate,sizeof(candidate)); // 全部编码成功才改写调用者缓冲。
    return 1u;
}

uint8_t DMProtocolDecodeFeedback(const DMProtocolRange_t *range, const uint8_t *frame,
                                 uint8_t length, DMProtocolFeedback_t *feedback)
{
    if (frame == NULL || feedback == NULL || length != 8u || !DMProtocolRangeIsValid(range)) return 0u;
    const uint16_t p = (uint16_t)(((uint16_t)frame[1] << 8u) | frame[2]); // 提取16位位置。
    const uint16_t v = (uint16_t)(((uint16_t)frame[3] << 4u) | (frame[4] >> 4u)); // 提取12位速度。
    const uint16_t t = (uint16_t)(((uint16_t)(frame[4] & 0x0fu) << 8u) | frame[5]); // 提取12位力矩。
    const DMProtocolFeedback_t candidate = {
        .position = (float)p * (2.0f * range->position_max) / 65535.0f - range->position_max,
        .velocity = (float)v * (2.0f * range->velocity_max) / 4095.0f - range->velocity_max,
        .torque = (float)t * (2.0f * range->torque_max) / 4095.0f - range->torque_max,
        .state = frame[0] >> 4u, // 状态与低四位的电机编号分别保留。
        .motor_id = frame[0] & 0x0fu,
        .mos_temperature = frame[6],
        .rotor_temperature = frame[7]
    };
    *feedback = candidate; // 同一帧的全部字段一起交付，不修改配置或电机。
    return 1u;
}
