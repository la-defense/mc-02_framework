/** @file sentry_navigation.c
 * @brief 对接 sentry_serial_bridge/protocol.hpp。电机任务按 USB 块顺序收帧，诊断任务回传。
 */
#include "sentry_navigation.h"
#include "crc.h"
#include "platform_irq.h"
#include "platform_sync.h"
#include "usb_transport.h"
#include <math.h>
#include <string.h>

enum {
    SOF = 0x5a, COMMAND = 0x01, JOINT = 0x1d, MOTION = 0x1e,
    HEADER = 4, TAIL = 2, COMMAND_BYTES = 43, FRAME = HEADER + COMMAND_BYTES + TAIL
};
_Static_assert(sizeof(float) == 4 && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__,
               "sentry_serial_bridge requires little-endian float32");

// 只有 USB 接收任务修改组帧区。滑动查找下一个帧头时保留每个候选字节的原时刻。
static struct {
    uint8_t data[FRAME];
    uint32_t stamp[FRAME];
    size_t used;
    uint32_t sequence, generation;
} stream;
static NavigationCommand_t latest;
static uint8_t have_command;

uint8_t NavigationCurrent(const NavigationCommand_t *command, uint32_t now_ms)
{
    return command != NULL && now_ms - command->received_ms <= NAVIGATION_MAX_AGE_MS &&
           USBTransportGenerationIsCurrent(command->generation);
}

uint8_t NavigationRead(NavigationCommand_t *out)
{
    if (out == NULL) return 0u;
    const PlatformIrqState_t saved = PlatformIrqSaveAndDisable(); // 跨任务复制完整的一帧。
    const uint8_t valid = have_command && NavigationCurrent(&latest, PlatformTimeNowMs());
    if (valid) *out = latest;
    else have_command = 0u; // 避免长时间离线后毫秒计数绕回又读到旧速度。
    PlatformIrqRestore(saved);
    return valid;
}

// 校验通过后才读取三个速度。上位机的云台回填值、保留字段和末尾三个标志都不参与控制。
static void AcceptCommand(void)
{
    NavigationCommand_t cmd = {.received_ms = stream.stamp[0], .generation = stream.generation};
    const uint8_t *payload = stream.data + HEADER;
    memcpy(&cmd.vx_m_s, payload + 4, 4);  // 跳过上位机启动毫秒数。
    memcpy(&cmd.vy_m_s, payload + 8, 4);  // 未对齐的字节串不能直接转为 float 指针。
    memcpy(&cmd.wz_rad_s, payload + 12, 4);
    if (!isfinite(cmd.vx_m_s) || !isfinite(cmd.vy_m_s) || !isfinite(cmd.wz_rad_s) ||
        fabsf(cmd.vx_m_s) > 2.5f || fabsf(cmd.vy_m_s) > 2.5f || fabsf(cmd.wz_rad_s) > 3.0f)
        return; // 超出桥接节点默认发送范围的帧不能续期，车型还有更低的运动上限。
    const PlatformIrqState_t saved = PlatformIrqSaveAndDisable();
    if (NavigationCurrent(&cmd, PlatformTimeNowMs())) // 解析期间也可能发生 USB 复位。
    {
        latest = cmd;
        have_command = 1u;
    }
    PlatformIrqRestore(saved);
    USBTransportReportValidCommand(cmd.generation, cmd.received_ms);
}

// 只接收固定的 49 字节下行。长度或校验失败时保留后面的候选帧头，避免吞掉紧跟的好帧。
static void ConsumeByte(uint8_t byte, uint32_t received_ms)
{
    if (!stream.used && byte != SOF) return; // 噪声不进入组帧区。
    stream.data[stream.used] = byte;
    stream.stamp[stream.used++] = received_ms;
    while (stream.used != 0u)
    {
        uint32_t crc;
        if (stream.data[0] == SOF)
        {
            if (stream.used < HEADER) return; // 等下一块补齐帧头。
            if (stream.data[1] == COMMAND_BYTES && stream.data[2] == COMMAND &&
                CRCCompute(CRC8_REFEREE, stream.data, 3, &crc) == CRC_OK && crc == stream.data[3])
            {
                if (stream.used < FRAME) return; // 载荷中出现 0x5A 也要等完整帧再判断。
                const uint16_t expected = stream.data[FRAME - 2] | ((uint16_t)stream.data[FRAME - 1] << 8);
                if (CRCCompute(CRC16_SP_REFEREE, stream.data, FRAME - TAIL, &crc) == CRC_OK && crc == expected)
                {
                    AcceptCommand();
                    stream.used = 0u;
                    return;
                }
            }
        }
        size_t skip = 1u; // 当前起点已经失败，从下一个字节重新查找。
        while (skip < stream.used && stream.data[skip] != SOF) ++skip;
        stream.used -= skip;
        memmove(stream.data, stream.data + skip, stream.used);
        memmove(stream.stamp, stream.stamp + skip, stream.used * sizeof(stream.stamp[0]));
    }
}

static void Receive(void *context, const USBRxBlock_t *block)
{
    (void)context;
    if (stream.generation != block->generation || stream.sequence + 1u != block->sequence ||
        (stream.used && block->received_ms - stream.stamp[0] > NAVIGATION_MAX_AGE_MS))
        stream.used = 0u; // 不跨重连、丢块或超时拼包。
    stream.generation = block->generation;
    stream.sequence = block->sequence;
    for (size_t i = 0; i < block->length; ++i)
        ConsumeByte(block->data[i], block->received_ms); // 一个 USB 块也可能含多条指令。
}

uint8_t NavigationInit(void)
{
    const USBTransportConfig_t config = {.receive = Receive};
    return USBTransportInit(&config) == USB_OK;
}

// 前四字节为帧头，载荷首项为毫秒数，其后按协议顺序放 2 个角度或 3 个速度。
static size_t Encode(uint8_t *dst, uint8_t id, uint32_t time_ms, const float *values, size_t count)
{
    for (size_t i = 0; i < count; ++i)
        if (!isfinite(values[i])) return 0u;
    const size_t length = sizeof(time_ms) + count * sizeof(float);
    dst[0] = SOF;
    dst[1] = (uint8_t)length; // 长度不包括帧头和 CRC16。
    dst[2] = id;
    uint32_t crc;
    if (CRCCompute(CRC8_REFEREE, dst, 3, &crc) != CRC_OK) return 0u;
    dst[3] = (uint8_t)crc;
    memcpy(dst + HEADER, &time_ms, sizeof(time_ms));
    memcpy(dst + HEADER + sizeof(time_ms), values, count * sizeof(float));
    if (CRCCompute(CRC16_SP_REFEREE, dst, HEADER + length, &crc) != CRC_OK) return 0u;
    dst[HEADER + length] = (uint8_t)crc; // CRC16 低字节先发。
    dst[HEADER + length + 1] = (uint8_t)(crc >> 8);
    return HEADER + length + TAIL;
}

uint8_t NavigationSend(const NavigationFeedback_t *feedback)
{
    NavigationCommand_t command;
    if (!feedback || !NavigationRead(&command)) return 0u; // 主机未开串口时不主动占用 IN 端点。
    uint8_t packet[18 + 22]; // 两帧共用一次 USB 提交，不争用唯一在途缓冲。
    size_t used = 0u;
    if (feedback->joint_valid)
    {
        const float joint[] = {feedback->pitch_rad, feedback->yaw_rad};
        used = Encode(packet, JOINT, feedback->joint_ms, joint, 2u);
    }
    if (feedback->motion_valid)
    {
        const float motion[] = {feedback->vx_m_s, feedback->vy_m_s, feedback->wz_rad_s};
        used += Encode(packet + used, MOTION, feedback->motion_ms, motion, 3u);
    }
    uint32_t id;
    return used && NavigationCurrent(&command, PlatformTimeNowMs()) &&
           USBTransportSubmit(packet, used, &id) == USB_ACCEPTED;
}
