/** @file bench_can_service.h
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
/** @brief 消费真实完成通知、检查期限并推进最多一帧；只在通信任务调用。
 * @param[in] now_ms 本机毫秒时刻。
 */
void BenchCanService(uint32_t now_ms);
/** @brief 调度器启动前初始化唯一总线的接收登记；不得在中断或运行期重绑。 */
void BenchCanRxInit(PlatformCanBus_t bus);
/** @brief 封闭启动登记，成功后配置只读；返回1才可开启板级CAN中断。 */
uint8_t BenchCanRxSeal(void);
/** @brief ISR复制一帧及原始接收时刻；无注册、错误ID/长度被丢弃，满环计数。
 * @param[in] id,data,length 标准ID和0～8字节有效数据，data非NULL。
 * @param[in] ms,ticks 入队时的本机毫秒及CPU周期；不调用业务回调。
 */
void BenchCanIngressFromISR(uint16_t id,const uint8_t *data,uint8_t length,uint32_t ms,uint32_t ticks);
/** @brief 记录一次硬件FIFO丢失事件；只从唯一CAN接收中断调用。 */
void BenchCanHardwareLossFromISR(void);
/** @brief 通信任务最多派发limit帧；返回实际帧数，回调在临界区外执行。 */
unsigned BenchCanDispatchRx(unsigned limit);
/** @brief 通信任务读取接收资源统计，diagnostics非NULL。 */
void BenchCanRxDiagnostics(DualBenchDiagnostics *diagnostics);
#endif
