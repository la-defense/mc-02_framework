/** @file bench_board.h
 * @brief 两平台最小裸板通信适配；不提供电机、受控电源或发射入口。
 */
#ifndef BENCH_BOARD_H
#define BENCH_BOARD_H
#include "dual_can_bench.h"
/** @brief 初始化时钟和唯一测试CAN，成功返回0，失败返回阶段编号并保持输出关闭。 */
uint32_t BenchBoardInit(DualBenchDiagnostics *diagnostics);
/** @brief 返回本机毫秒时刻；分辨率1ms，允许32位回绕。 */
uint32_t BenchBoardNow(void);
/** @brief 取一帧；1成功，0为空，负值表示已消费但无效。 */
int BenchBoardReceive(DualBenchFrame *frame);
/** @brief 提交一帧；1硬件接受，0忙，负值失败；不表示对端收到。 */
int BenchBoardSend(const DualBenchFrame *frame);
/** @brief 复制硬件错误和总线状态，必要时有界恢复bus-off，不使能其他总线。 */
void BenchBoardPoll(DualBenchDiagnostics *diagnostics);
/** @brief 按原绝对期限提交一帧，成功时返回真实硬件位置。
 * @param[in] frame 非NULL标准数据帧，后端复制字节。
 * @param[in] expiry_ms 原本机截止时刻，不得续期。
 * @param[out] slot 非NULL；成功时写入硬件位置0～15。
 * @return 1硬件接受，0忙，负值错误；不代表传输完成。
 */
int BenchBoardSendUntil(const DualBenchFrame *frame,uint32_t expiry_ms,uint8_t *slot);
/** @brief 消费真实发送完成/中止证据；无通知返回0，完成1，失败-1。
 * @param[out] slot,error 非NULL，只有返回非0时有效。
 */
int BenchBoardTxOutcome(uint8_t *slot,uint32_t *error);
/** @brief 返回1表示尚有未归还的硬件位置，包括已完成但尚未消费通知的情况。 */
uint8_t BenchBoardTxBusy(void);
/** @brief 请求取消当前在途帧；仍须等待真实完成或中止通知，不能立即复用位置。 */
void BenchBoardAbortPending(void);
/** @brief 1为普通任务，0为中断；平台队列提交拒绝中断上下文。 */
uint8_t BenchBoardIsTask(void);
/** @brief 启动阶段开启/关闭唯一接收过滤器，真实硬件操作成功返回1。
 * @param[in] enable 1允许固定对端标准ID，0关闭该过滤器；中断及调度尚未启动时调用。
 */
uint8_t BenchBoardConfigureEndpoint(uint8_t enable);
/** @brief 资源封闭、RTOS任务句柄有效后开启唯一CAN的RX和TX结束中断。 */
void BenchBoardEnableInterrupts(void);
/** @brief 读取32位CPU周期计数；仅短间隔相减使用，允许回绕。 */
uint32_t BenchBoardCycles(void);
/** @brief 当前已校验CPU频率对应的每微秒周期数。 */
uint32_t BenchBoardCyclesPerUs(void);
#endif
