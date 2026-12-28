/** @file transmit.c
 * @brief 仅限幅联调版链接。CAN1 的 0x200、0x1FE 和 CAN2 的 0x1FE 是全部允许的发送帧。
 */
#include "board.h"
#include "stm32f4xx.h"
#include <string.h>

enum { BASE_GROUPS = 1, AXIS_GROUPS = 6, ZERO_REPEATS = 12 };
static unsigned previous, stopping, zeros_left;
static unsigned in_flight;

// CAN1 邮箱 0 发四轮、邮箱 1 发 Yaw；CAN2 邮箱 0 发 Pitch。
static CAN_TypeDef *Port(unsigned group) { return group == GROUP_PITCH ? CAN2 : CAN1; }
static unsigned Mailbox(unsigned group) { return group == GROUP_YAW ? 1u : 0u; }

static bool FinishLast(void)
{
    bool complete = true;
    for (unsigned g = 0; g < GROUP_COUNT; ++g) {
        if (!(in_flight & (1u << g))) continue;
        CAN_TypeDef *can = Port(g);
        unsigned slot = Mailbox(g);
        uint32_t status = can->TSR;
        // 上一拍没有正常完成时，先撤销尚未发送的请求，不能无限重发旧目标。
        if (!(status & (CAN_TSR_TME0 << slot)) || !(status & (CAN_TSR_TXOK0 << (8u * slot)))) {
            if (!(status & (CAN_TSR_TME0 << slot))) can->TSR = CAN_TSR_ABRQ0 << (8u * slot);
            complete = false;
        }
        can->TSR = CAN_TSR_RQCP0 << (8u * slot);
    }
    in_flight = 0;
    return complete;
}

static bool SlotsReady(unsigned mask)
{
    for (unsigned g = 0; g < GROUP_COUNT; ++g) {
        if (!(mask & (1u << g))) continue;
        CAN_TypeDef *can = Port(g);
        if (!(can->TSR & (CAN_TSR_TME0 << Mailbox(g))) ||
            (can->ESR & (CAN_ESR_BOFF | CAN_ESR_EPVF))) return false;
    }
    return true;
}

// 只按固定端口与固定组号发送。即使上层出错，CAN2 也没有 0x200 或 0x1FF 的发送入口。
static void Send(unsigned g, const CanCommand *cmd)
{
    CAN_TxMailBox_TypeDef *mb = &Port(g)->sTxMailBox[Mailbox(g)];
    uint32_t low, high;
    memcpy(&low, cmd->data, 4);
    memcpy(&high, cmd->data + 4, 4);
    mb->TDTR = 8;
    mb->TDLR = low;
    mb->TDHR = high;
    mb->TIR = ((g == GROUP_WHEELS ? 0x200u : 0x1feu) << 21) | CAN_TI0R_TXRQ;
    in_flight |= 1u << g;
    ++board_status.sent[g];
}

void Transmit(Infantry *c)
{
    if (!FinishLast()) {
        ++board_status.tx_faults;
        if (previous) InfantryStop(c, STOP_CAN);
    }
    CanCommand out[GROUP_COUNT];
    bool valid = InfantryFrames(c, Millis(), out);
    unsigned groups = (UsesWheels(c->mode) ? BASE_GROUPS : 0u) |
                      (UsesAxes(c->mode) ? AXIS_GROUPS : 0u);
    // 正常切档需要的居中时间长于停机窗口。若意外绕过等待也先停完旧组。
    if (groups && (zeros_left || (previous && previous != groups))) {
        InfantryStop(c, STOP_SWITCH);
        groups = 0;
    }
    if (groups && (!valid || !SlotsReady(groups))) {
        InfantryStop(c, valid ? STOP_CAN : STOP_OUTPUT);
        ++board_status.tx_faults;
        groups = 0;
    }
    if (groups != previous && previous) {
        stopping |= previous; // 只给本次曾控制过的组发停机零帧。
        zeros_left = ZERO_REPEATS;
    }
    previous = groups;
    if (!groups) {
        if (!zeros_left) return;
        --zeros_left;
        // 一条总线失效时，另一条仍要尝试关断。失联总线不能宣称已收到。
        for (unsigned g = 0; g < GROUP_COUNT; ++g) {
            if ((stopping & (1u << g)) && SlotsReady(1u << g)) {
                memset(out[g].data, 0, sizeof out[g].data);
                Send(g, &out[g]);
            }
        }
        if (!zeros_left) stopping = 0;
        return;
    }
    __disable_irq();
    // 计算期间如果又收到一帧 DBUS 或接收队列报错，本拍不给旧输入补发指令。
    if (!InputPending() && Millis() - c->last_ms < PERIOD_MS && !UserKey() &&
        (!c->vision.tracking || UsbSessionCurrent())) {
        for (unsigned g = 0; g < GROUP_COUNT; ++g)
            if (groups & (1u << g)) Send(g, &out[g]);
    }
    __enable_irq();
}
