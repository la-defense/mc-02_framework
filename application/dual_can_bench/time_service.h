/** @file time_service.h
 * @brief 双板生产can_time_sync与诊断链路的连接；只有通信任务访问实例。
 */
#ifndef BENCH_TIME_SERVICE_H
#define BENCH_TIME_SERVICE_H
#include "dual_can_bench.h"
/** @brief 启动前登记接收端点、初始化生产对时并绑定时间回调；失败返回0。 */
uint8_t BenchTimeInit(DualBench *bench);
/** @brief 通信任务有界推进对时；暂停发送及启动前3秒不提交探测。 */
void BenchTimeService(uint32_t now_ms);
#endif
