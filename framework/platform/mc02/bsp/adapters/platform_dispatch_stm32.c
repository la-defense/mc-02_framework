/** @file platform_dispatch_stm32.c
 * @brief 将任务派发入口绑定到 H723 的现有通信队列。
 */
#include "../../../api/platform_dispatch.h"
#include "bsp_can.h"
#include "bsp_usart.h"
#include <stddef.h>

void PlatformDispatchCanRx(void)
{
    CANProcessRx(); // 保留原有逐总线接收顺序及处理上限。
}

void PlatformDispatchUartRx(void)
{
    USARTProcessRx(); // 保留原有串口接收和错误恢复流程。
}

void PlatformDispatchCanTx(CAN_TxCheckStartFn_t check, void *context)
{
    CANProcessTxChecked(NULL, check, context); // 每条启用的总线都检查实际提交时刻。
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) || defined(MC02_PROFILE_COMMISSIONING_FRICTION)
    // 云台每拍需小yaw与DM两帧；独立摩擦轮需0x1FF与0x200两帧，单次派发会让第二组持续等待。
    CANProcessTxChecked(NULL, check, context); // 第二次仍逐帧复查预算，预算不足时不会交给 HAL。
#endif
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
    // CAN2每拍有小yaw、DM、0x1FF摩擦轮／拨弹和0x200右轮四组，不能沿用单项测试的两次派发。
    CANProcessTxChecked(NULL, check, context); // 第三次仍受同一个2ms任务期限检查。
    CANProcessTxChecked(NULL, check, context); // 第四次不给预算不足的报文额外放行。
#endif
}
