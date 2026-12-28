/** @file dbus_decode.h
 * @brief 两种板卡共用的 DT7 / DR16 解包，不授予运动许可。
 * 沿用 remote_control.c 的 DJI 2016 解码和 neozng 的通道布局。
 */
#ifndef MC02_DBUS_DECODE_H
#define MC02_DBUS_DECODE_H
#include "remote_control.h"
#include <string.h>

/** @brief 将已检查帧长的 DBUS 数据解到临时对象。
 * @param[in] b 完整 18 字节；由串口驱动先检查长度和串口错误。
 * @param[out] c 与输入分开存放的临时对象，只在成功时使用。
 * @return 1 表示通道、开关和按键都在范围内；空指针或坏帧返回 0。
 */
static inline uint8_t RemoteDecodeDbus(const uint8_t *b, RC_ctrl_t *c)
{
    if (b == NULL || c == NULL) return 0u;
    memset(c, 0, sizeof(*c));
    // 前 44 位依次放右横、右竖、左横、左竖，每路无符号 11 位。
    const uint16_t raw[5] = {
        (b[0] | (b[1] << 8)) & 0x07ff, // 右杆水平，第 0 位起。
        ((b[1] >> 3) | (b[2] << 5)) & 0x07ff, // 右杆竖直，第 11 位起。
        ((b[2] >> 6) | (b[3] << 2) | (b[4] << 10)) & 0x07ff, // 左杆水平，第 22 位起。
        ((b[4] >> 1) | (b[5] << 7)) & 0x07ff, // 左杆竖直，第 33 位起。
        (b[16] | (b[17] << 8)) & 0x07ff, // 拨轮使用最后两个字节。
    };
    // 任一通道越界就拒绝整帧，不用限幅掩盖错位。
    for (unsigned i = 0; i < 5; ++i)
        if (raw[i] < RC_CH_VALUE_MIN || raw[i] > RC_CH_VALUE_MAX)
            return 0u;
    // 第六个字节的高四位给两个开关；零档和非法的鼠标按键都表示坏帧。
    c->rc.switch_right = (b[5] >> 4) & 3u;
    c->rc.switch_left = (b[5] >> 6) & 3u;
    if (c->rc.switch_right == 0u || c->rc.switch_left == 0u || b[12] > 1u || b[13] > 1u)
        return 0u;
    // 去掉摇杆与拨轮的中点值 1024，保留有符号的偏移量。
    c->rc.rocker_r_ = (int16_t)raw[0] - RC_CH_VALUE_OFFSET;
    c->rc.rocker_r1 = (int16_t)raw[1] - RC_CH_VALUE_OFFSET;
    c->rc.rocker_l_ = (int16_t)raw[2] - RC_CH_VALUE_OFFSET;
    c->rc.rocker_l1 = (int16_t)raw[3] - RC_CH_VALUE_OFFSET;
    c->rc.dial = (int16_t)raw[4] - RC_CH_VALUE_OFFSET;
    // 鼠标位移和键位沿用小端布局，按键组合仍由遥控任务计数。
    c->mouse.x = (int16_t)(b[6] | (b[7] << 8));
    c->mouse.y = (int16_t)(b[8] | (b[9] << 8));
    c->mouse.press_l = b[12]; c->mouse.press_r = b[13];
    c->key[KEY_PRESS].keys = (uint16_t)(b[14] | (b[15] << 8));
    if (c->key[KEY_PRESS].ctrl)
        c->key[KEY_PRESS_WITH_CTRL] = c->key[KEY_PRESS];
    if (c->key[KEY_PRESS].shift)
        c->key[KEY_PRESS_WITH_SHIFT] = c->key[KEY_PRESS];
    return 1u;
}
#endif
