/** @file platform_can_bench.h
 * @brief 双裸板平台服务；用共享生产队列实现PlatformCan批量请求，不提供运动入口。
 */
#ifndef MC02_PLATFORM_CAN_BENCH_H
#define MC02_PLATFORM_CAN_BENCH_H
#include "bench_board.h"
#include "../can/platform_can.h"
/** @brief 启动时绑定唯一总线并初始化共享生产队列。
 * @param[in,out] bench 非NULL长期通信对象，MC-02只绑定CAN2，C板只绑定CAN1。
 * @return 1成功，0配置错误；运行中不可重复初始化。
 */
uint8_t BenchCanInit(DualBench *bench);
/** @brief 输入失效/停发时清除旧组并请求硬件中止，保留在途结果等待通知。 */
void BenchCanCheckSession(void);
/** @brief 消费真实完成通知、检查期限并推进最多一帧；只在主循环调用。
 * @param[in] now_ms 本机毫秒时刻。
 */
void BenchCanService(uint32_t now_ms);
#endif
