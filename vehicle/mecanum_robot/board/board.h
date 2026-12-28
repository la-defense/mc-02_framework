/** @file board.h
 * @brief DJI C 型开发板：硬件只负责带时间的收发、定时和指示，不在中断中计算 PID。
 */
#ifndef DJI_C_BOARD_H
#define DJI_C_BOARD_H
#include "infantry.h"

enum { LED_OFF, BLUE = 1, GREEN = 2, CYAN = 3, RED = 4, PURPLE = 5, AMBER = 6, WHITE = 7 };

typedef struct {
    uint32_t rx_drops, can_overrun[2], can_fault[2], serial_errors;
    uint32_t imu_errors, tx_faults, sent[3], max_step_us, late;
    uint32_t reset_flags;
    uint8_t imu_configured, buses, usb_configured;
    uint32_t usb_tx, usb_drop;
} BoardStatus;
extern volatile BoardStatus board_status;

/** @brief 上电时调用一次，准备 168 MHz 时钟、GPIO、计时器和串口。
 * @return 失败时禁止启动电机控制。
 */
bool BoardInit(void);
/** @brief 初始化 micro USB 数据脚和 48 MHz 外设时钟，不占 PA9 日志口。 */
void BoardUsbPins(void);
/** @brief 读取芯片唯一号，给复合串口生成稳定的序列号。@param[in] i 第 0～11 字节。 */
uint8_t BoardUid(unsigned i);
/** @brief 启动 USB 设备栈。@return 能进入非阻塞前台服务为 true。 */
bool UsbInit(void);
/** @brief 只从主循环调用，排队和处理 CDC 收发，不等待主机。@param[in,out] c 车型状态。 */
void UsbPoll(Infantry *c);
/** @brief 检查中断是否刚刚撤销了本次 USB 会话。@return 仍是本连接为 true。 */
bool UsbSessionCurrent(void);
/** @brief 在耗时的传感器配置结束后启动 CAN 与 DBUS 中断。 */
void StartReceivers(void);
/** @brief 启动独立看门狗；只在进入周期控制前调用一次。 */
void StartWatchdog(void);
/** @brief 只在主循环完成本拍后喂狗。 */
void FeedWatchdog(void);
/** @brief 获取可自然回绕的毫秒计数。 @return 本次启动后的毫秒。 */
uint32_t Millis(void);
/** @brief 读取 TIM2，用于短间隔和超时。 @return 1 MHz 计数。 */
uint32_t Micros(void);
/** @brief 读取 PA0 实际电平。 @return 按下为 true。 */
bool UserKey(void);
/** @brief 设置 PH10..12 指示灯。 @param[in] color RGB 三位掩码。 */
void BoardLed(unsigned color);
/** @brief 非阻塞串口诊断。 @param[in] line 小于 512 字节的零结尾文本，忙时放弃本行。 */
void BoardLog(const char *line);
/** @brief 按接收顺序处理队列，遇串口、FIFO 或队列错误撤销旧输入。
 * @param[in,out] c 前台独占的车辆状态。
 * @return 当前总线的可用位。
 */
unsigned BoardReceive(Infantry *c);
/** @brief 在提交命令前检查中断是否又收到遥控或发生接收错误。
 * @return 需要先处理新输入为 true。
 */
bool InputPending(void);
/** @brief 检查 BMI088 芯片 ID 和启动配置。 @return 写入并读回正确才为 true。 */
bool ImuInit(void);
/** @brief 仅在两组新样本都到达时提交。
 * @param[in,out] c 带原始轴测量和时间的车辆状态。
 */
void PollImu(Infantry *c);
/** @brief 选择 LED，并每 200 ms 尝试发送一次只读诊断。
 * @param[in] c 完成本拍控制的状态。
 * @param[in] ms 当前毫秒。
 */
void Diagnostic(const Infantry *c, uint32_t ms);
#if ENABLE_JOINT
/** @brief 仅限幅联调版链接，发送有限的白名单帧并处理失败。
 * @param[in,out] c 本拍控制结果；异常会立即失能。
 */
void Transmit(Infantry *c);
#endif
#endif
