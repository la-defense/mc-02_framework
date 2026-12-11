/** @file bench_runtime.h
 * @brief 两板共用的FreeRTOS启动、ISR通知与诊断入口；不提供执行器接口。
 */
#ifndef BENCH_RUNTIME_H
#define BENCH_RUNTIME_H
#include "dual_can_bench.h"
/** @brief 创建通信任务和1kHz无动作应用任务并启动内核；返回表示启动失败。 */
uint8_t BenchRuntimeStart(DualBench *bench);
/** @brief 每次SysTick在HAL毫秒增加后调用；调度前不运行内核tick。 */
void BenchRuntimeTick(void);
/** @brief CAN中断只通知通信任务，不解析协议；内核启动前忽略通知。 */
void BenchRuntimeWakeFromISR(void);
/** @brief 通信任务每轮有界处理入口，由main.c提供。 */
void BenchCommunicationStep(void);
/** @brief 4Hz读取栈余量、最小堆及两个任务的计数，diagnostics非NULL。 */
void BenchRuntimeDiagnostics(DualBenchDiagnostics *diagnostics);
/** @brief 内核断言/栈溢出/分配失败时记录代码并停机；始终无运动输出。 */
void BenchRuntimeFault(uint32_t code);
#endif
