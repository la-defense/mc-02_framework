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
#endif
