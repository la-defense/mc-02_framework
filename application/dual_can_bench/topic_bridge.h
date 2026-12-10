/** @file topic_bridge.h
 * @brief 将裸板测试的有效入站消息交给原框架话题桥，再从实际订阅者读回。
 */
#ifndef BENCH_TOPIC_BRIDGE_H
#define BENCH_TOPIC_BRIDGE_H
#include "dual_can_bench.h"
/** @brief 初始化唯一接收话题；仅启动时调用。
 * @param[in,out] bench 已初始化、长期保存的通信对象，非NULL。
 * @return 1成功；0表示目录、句柄或桥接初始化失败，调用者应停止启动。
 */
uint8_t BenchTopicBridgeInit(DualBench *bench);
/** @brief 检查同步与来源期限，并从真实订阅者读取24字节数据。
 * @param[in] now_ms 本机当前毫秒时刻；仅主循环调用，不在中断调用。
 */
void BenchTopicBridgeService(uint32_t now_ms);
#endif
