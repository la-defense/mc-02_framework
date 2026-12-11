/** @file bench_can_rx.c
 * @brief 固定端点登记与ISR接收环；两板共用，回调只在通信任务中执行。
 * @note 本配置仅一个标准ID硬件过滤器；不宣称支持未配置的第二端点。
 */
#include "bench_can_service.h"
#include "platform_sync.h"
#include <string.h>
#define RX_CAPACITY 64u
static struct {
    PlatformCanRxPort_t *port;
    PlatformCanEndpoint_t endpoint;
    PlatformCanBus_t bus;
    PlatformCanRxFrame_t frames[RX_CAPACITY];
    volatile uint32_t head,tail,peak,overflow,hardware_lost;
    uint32_t max_lag;
    uint8_t sealed;
} rx;

void BenchCanRxInit(PlatformCanBus_t bus)
{
    memset(&rx,0,sizeof(rx)); // 调度及中断启动前清零，运行中不可重新绑定。
    rx.bus=bus;
}
uint8_t PlatformCanBusIsBound(PlatformCanBus_t bus) { return bus==rx.bus && bus!=PLATFORM_CAN_INVALID; }
uint8_t PlatformCanGetFilterCapacity(PlatformCanBus_t bus,PlatformCanFilterCapacity_t *capacity)
{
    if (!PlatformCanBusIsBound(bus) || !capacity) return 0u;
    *capacity=(PlatformCanFilterCapacity_t){1u,0u}; // 与板级实际安装的过滤器数量一致。
    return 1u;
}
uint8_t PlatformCanEndpointCapacity(void) { return 1u; }
uint8_t PlatformCanRxRegister(PlatformCanRxPort_t *port,const PlatformCanEndpoint_t *endpoint,
    PlatformCanRxCallback_t callback,void *context)
{
    if (!port || port->backend || !endpoint || !callback || rx.port || rx.sealed ||
        !PlatformCanBusIsBound(endpoint->can_bus) || endpoint->identifier_type!=CAN_TX_ID_STANDARD) return 0u;
    uint32_t tx=rx.bus==PLATFORM_CAN_BUS_2 ? 0x5a0u:0x5a1u;
    if (endpoint->tx_id!=tx || endpoint->rx_id!=(tx^1u)) return 0u; // 本裸板配置只安装这一组ID，不能登记未过滤的ID。
    if (!BenchBoardConfigureEndpoint(1u)) return 0u; // 硬件过滤器确认生效后才能发布软件句柄。
    rx.endpoint=*endpoint;
    port->callback=callback; port->context=context; port->backend=&rx;
    rx.port=port; // 完整登记后才允许派发。
    return 1u;
}
uint8_t PlatformCanRxIsRegistered(const PlatformCanRxPort_t *port)
{
    return port && port==rx.port && port->backend==&rx && port->callback;
}
uint8_t PlatformCanRxRollback(PlatformCanRxPort_t *port)
{
    if (!PlatformCanRxIsRegistered(port) || rx.sealed) return 0u; // 已运行的端点禁止注销，避免中断访问失效句柄。
    uint8_t closed=BenchBoardConfigureEndpoint(0u); // 硬件失败也要撤销软件句柄，不能伪报关闭成功。
    memset(port,0,sizeof(*port)); rx.port=NULL; rx.head=rx.tail=0u;
    return closed;
}
uint8_t BenchCanRxSeal(void)
{
    if (!PlatformCanRxIsRegistered(rx.port) || rx.sealed) return 0u;
    rx.sealed=1u; // 封闭登记后配置只读，再由板级开启中断。
    return 1u;
}
void BenchCanIngressFromISR(uint16_t id,const uint8_t *data,uint8_t length,uint32_t ms,uint32_t ticks)
{
    if (!rx.sealed || !data || id!=rx.endpoint.rx_id || length>8u) return;
    uint32_t head=rx.head,used=head-rx.tail; // 单一RX中断生产者；通信任务是唯一消费者。
    if (used>=RX_CAPACITY) { rx.overflow++; return; } // 丢新帧并留证据，不能覆盖尚未派发的时间戳。
    PlatformCanRxFrame_t *frame=&rx.frames[head%RX_CAPACITY];
    *frame=(PlatformCanRxFrame_t){.length=length,.received_ms=ms,.received_ticks=ticks};
    memcpy(frame->data,data,length);
    PlatformMemoryBarrier(); // 先写内容与ISR时刻，再发布队尾。
    rx.head=head+1u;
    if (used+1u>rx.peak) rx.peak=used+1u;
}
void BenchCanHardwareLossFromISR(void) { rx.hardware_lost++; }
unsigned BenchCanDispatchRx(unsigned limit)
{
    unsigned count=0u;
    while (count<limit) {
        PlatformCanRxFrame_t frame;
        PlatformTaskCriticalEnter(); // RX中断优先级必须可被FreeRTOS任务临界区屏蔽。
        if (rx.head==rx.tail || !rx.port) { PlatformTaskCriticalExit(); break; }
        frame=rx.frames[rx.tail%RX_CAPACITY];
        rx.tail++; // 在同一短临界区归还已复制的位置。
        PlatformTaskCriticalExit();
        uint32_t lag=BenchBoardNow()-frame.received_ms;
        if (lag>rx.max_lag) rx.max_lag=lag;
        rx.port->callback(rx.port->context,&frame); // 解析、分包和话题发布均在通信任务中进行。
        count++;
    }
    return count;
}
void BenchCanRxDiagnostics(DualBenchDiagnostics *d)
{
    d->rx_queue_peak=rx.peak; d->rx_queue_overflow=rx.overflow;
    d->hardware_rx_lost=rx.hardware_lost; d->rx_dispatch_lag_ms=rx.max_lag;
    d->rx_registered=PlatformCanRxIsRegistered(rx.port);
}
