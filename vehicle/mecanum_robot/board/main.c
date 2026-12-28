/** @file main.c
 * @brief 大疆 C 板单板入口。观察版不编译 CAN 发送驱动，联调版冷启动也保持锁定。
 */
#include "board.h"
#include "stm32f4xx.h"

// 供 SWD 只读查看，不靠改内存使能；抽离的控制代码同时用于主机回放。
Infantry vehicle;

int main(void)
{
    if (!BoardInit() || !InfantryInit(&vehicle)) {
        BoardLed(RED);
        for (;;) {} // 时钟或车型不符合时不启动 CAN 控制。
    }
    board_status.imu_configured = ImuInit();
    StartWatchdog();
    board_status.usb_configured = UsbInit();
    StartReceivers();
    uint32_t last = Millis();
    uint32_t last_us = Micros();
    for (;;) {
        // 高频排空接收队列，不让遥控失能等到下一次慢速日志。
        (void)BoardReceive(&vehicle);
        if (board_status.usb_configured) UsbPoll(&vehicle);
        if (Millis() - last < PERIOD_MS) {
            __WFI();
            continue;
        }
        uint32_t begin = Micros();
        PollImu(&vehicle);
        unsigned buses = BoardReceive(&vehicle);
        last = Millis();
        uint32_t interval = begin - last_us;
        last_us = begin;
        // 即使系统节拍遗漏，也用另一只硬件计数器拒绝拖得太久的动作。
        if (interval > 4000u || interval < 900u) {
            ++board_status.late;
            vehicle.input_lost = 1;
        }
        InfantryStep(&vehicle, last, buses, UserKey(), ENABLE_JOINT != 0);
#if ENABLE_JOINT
        Transmit(&vehicle);
#endif
        Diagnostic(&vehicle, last);
        uint32_t used = Micros() - begin;
        if (used > board_status.max_step_us) board_status.max_step_us = used;
        FeedWatchdog();
    }
}
