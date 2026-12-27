/** @file runtime_stats.h
 * @brief 台架任务运行计数和 CAN 耗时统计，不负责屏幕或按键。
 */
#ifndef FRAMEWORK_RUNTIME_STATS_H
#define FRAMEWORK_RUNTIME_STATS_H

/** @brief 等待系统允许任务运行后，按 200 ms 的周期整理统计，每 25 次采样一次。
 * @param[in] argument 保留的任务参数，不读取，可传空指针。
 * @note 由台架任务创建器调用，不返回，不提供运行许可。
 */
void StartRuntimeStatsTask(void const *argument);

#endif
