/** @file dual_can_rx_registry_test.c
 * @brief 验证真实平台端点的登记失败不改输出、封闭登记、ISR时间保留和满环不覆盖。
 */
#include "bench_can_service.h"
#include "test_check.h"
static uint32_t now_ms,received,critical;
static PlatformCanRxFrame_t last;
static uint8_t hardware_ok=1u,hardware_enabled;
uint8_t BenchBoardConfigureEndpoint(uint8_t enable)
{
    if (!hardware_ok) return 0u;
    hardware_enabled=enable; return 1u;
}
uint32_t BenchBoardNow(void) { return now_ms; }
void PlatformTaskCriticalEnter(void) { critical++; }
void PlatformTaskCriticalExit(void) { TEST_CHECK(critical); critical--; }
static void Receive(void *context,const PlatformCanRxFrame_t *frame)
{
    TEST_CHECK(context==&received && !critical); // 业务回调不占用中断屏蔽区。
    last=*frame; received++;
}
int main(void)
{
    PlatformCanRxPort_t port={0},extra={0};
    PlatformCanEndpoint_t endpoint={PLATFORM_CAN_BUS_1,0x5a1u,0x5a0u,CAN_TX_ID_STANDARD};
    BenchCanRxInit(PLATFORM_CAN_BUS_1);
    TEST_CHECK(!PlatformCanBusIsBound(PLATFORM_CAN_BUS_2));
    endpoint.rx_id=0x600u;
    TEST_CHECK(!PlatformCanRxRegister(&port,&endpoint,Receive,&received) && !port.backend);
    endpoint.rx_id=0x5a0u;
    hardware_ok=0u;
    TEST_CHECK(!PlatformCanRxRegister(&port,&endpoint,Receive,&received) && !port.backend);
    hardware_ok=1u;
    TEST_CHECK(PlatformCanRxRegister(&port,&endpoint,Receive,&received) && hardware_enabled);
    TEST_CHECK(!PlatformCanRxRegister(&extra,&endpoint,Receive,&received));
    hardware_ok=0u;
    TEST_CHECK(!PlatformCanRxRollback(&port) && !PlatformCanRxIsRegistered(&port)); // 硬件失败不能伪报关闭成功，软件仍须撤销。
    hardware_ok=1u;
    TEST_CHECK(PlatformCanRxRegister(&port,&endpoint,Receive,&received));
    TEST_CHECK(PlatformCanRxRollback(&port) && !PlatformCanRxIsRegistered(&port) && !hardware_enabled);
    TEST_CHECK(PlatformCanRxRegister(&port,&endpoint,Receive,&received));
    TEST_CHECK(BenchCanRxSeal() && !BenchCanRxSeal() && !PlatformCanRxRollback(&port));
    uint8_t data[8]={9u};
    BenchCanIngressFromISR(0x500u,data,8u,10u,123u); // 未声明ID不能进入队列。
    TEST_CHECK(!BenchCanDispatchRx(1u));
    for (unsigned i=0u;i<65u;++i) {
        data[0]=(uint8_t)i;
        BenchCanIngressFromISR(0x5a0u,data,8u,10u+i,100u+i);
    }
    now_ms=100u;
    TEST_CHECK(BenchCanDispatchRx(1u)==1u && last.data[0]==0u && last.received_ms==10u && last.received_ticks==100u);
    TEST_CHECK(BenchCanDispatchRx(100u)==63u && last.data[0]==63u); // 满环拒绝第65帧，不能覆盖第1帧。
    TEST_CHECK(received==64u);
    DualBenchDiagnostics diag={0}; BenchCanRxDiagnostics(&diag);
    TEST_CHECK(diag.rx_queue_peak==64u && diag.rx_queue_overflow==1u && diag.rx_registered && diag.rx_dispatch_lag_ms==90u);
    now_ms=0u; // 毫秒回绕附近的排队年龄仍按无符号差值计算。
    BenchCanIngressFromISR(0x5a0u,data,8u,UINT32_MAX,0u);
    TEST_CHECK(BenchCanDispatchRx(1u)==1u && last.received_ms==UINT32_MAX);
    return 0;
}
