/** @file bench_runtime_freertos.c
 * @brief 共用真实FreeRTOS同步与任务接口；用消息复制及低频CAN请求检验任务抢占。
 */
#include "bench_runtime.h"
#include "bench_board.h"
#include "bench_can_service.h"
#include "platform_os.h"
#include "platform_sync.h"
#include "message_center.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
extern volatile DualBenchDiagnostics g_bench_diag;
volatile uint32_t g_bench_switches;
static PlatformTaskHandle_t communication_task,application_task;
static MessagePublisher_t *stress_publisher;
static MessageSubscriber_t *stress_subscriber;
static DualBench *owner;
static volatile uint32_t idle_runs,comm_runs,app_runs,comm_gap_us,app_jitter_us;
static volatile uint32_t app_submitted,app_completed,app_failed;
static uint32_t message_checks,message_corrupt;
static const uint8_t application_source;

void PlatformTaskCriticalEnter(void) { taskENTER_CRITICAL(); }
void PlatformTaskCriticalExit(void) { taskEXIT_CRITICAL(); }
uint32_t PlatformTimeNowMs(void) { return BenchBoardNow(); }
void BenchRuntimeTick(void)
{
    extern void xPortSysTickHandler(void);
    if (xTaskGetSchedulerState()!=taskSCHEDULER_NOT_STARTED) xPortSysTickHandler();
}
void BenchRuntimeWakeFromISR(void)
{
    if (!communication_task || xTaskGetSchedulerState()==taskSCHEDULER_NOT_STARTED) return;
    BaseType_t woken=pdFALSE;
    vTaskNotifyGiveFromISR((TaskHandle_t)communication_task,&woken); // 不读取队列结果，也不运行协议。
    portYIELD_FROM_ISR(woken); // 比当前任务优先级高时，退出ISR后运行通信任务。
}
void vApplicationIdleHook(void) { idle_runs++; }
void BenchRuntimeFault(uint32_t code)
{
    g_bench_diag.rtos_fault=code; g_bench_diag.init_error=code;
    taskDISABLE_INTERRUPTS(); // 保存故障现场，不从未知内核状态继续执行。
    for (;;) { }
}
void vApplicationMallocFailedHook(void) { BenchRuntimeFault(0xf003u); }
void vApplicationStackOverflowHook(TaskHandle_t task,char *name)
{
    (void)task; (void)name; BenchRuntimeFault(0xf004u);
}
static void CommunicationTask(const void *argument)
{
    (void)argument;
    uint32_t previous=BenchBoardCycles();
    for (;;) {
        uint32_t now=BenchBoardCycles();
        uint32_t gap=(now-previous)/BenchBoardCyclesPerUs(); // 差值只用于相邻唤醒，允许CPU周期回绕。
        if (gap>comm_gap_us) comm_gap_us=gap;
        previous=now; comm_runs++;
        BenchCommunicationStep();
        uint32_t payload[4]; MessageFreshness_t freshness;
        if (MessageReadSnapshot(stress_subscriber,payload,sizeof(payload),BenchBoardNow(),&freshness)==MESSAGE_OK) {
            message_checks++;
            if (payload[1]!=~payload[0] || payload[3]!=(payload[0]^payload[2]^0x8123ba5cu)) message_corrupt++;
        }
        (void)ulTaskNotifyTake(pdTRUE,1u); // CAN收/发结束立即唤醒；无事件时至多等一个1ms tick。
    }
}
static void ApplicationTask(const void *argument)
{
    (void)argument;
    TickType_t release=xTaskGetTickCount();
    uint32_t previous=BenchBoardCycles(),sequence=0u,can_sequence=0u,next_can=BenchBoardNow()+3500u,id=0u;
    volatile float workload=0.25f; // 独立FPU负载验证上下文保存，不输出到任何电机。
    for (;;) {
        uint32_t cycles=BenchBoardCycles(),elapsed=(cycles-previous)/BenchBoardCyclesPerUs();
        uint32_t jitter=elapsed>1000u ? elapsed-1000u:1000u-elapsed;
        if (app_runs && jitter>app_jitter_us) app_jitter_us=jitter;
        previous=cycles; app_runs++;
        sequence++;
        uint32_t now=BenchBoardNow(),payload[4]={sequence,~sequence,now,sequence^now^0x8123ba5cu};
        if (MessagePublishAt(stress_publisher,payload,now,now,now,MESSAGE_CLOCK_LOCAL)!=MESSAGE_OK) app_failed++;
        for (unsigned i=0u;i<80u;++i) workload=workload*0.999f+0.001f; // 有界应用计算，CAN ISR仍可抢占。
        if (id) {
            CAN_TxResult_t result;
            if (!PlatformCanGetRequest(id,&result)) { app_failed++; id=0u; }
            else if (!result.pending_frames && result.state>=CAN_TX_RESULT_COMPLETE) {
                if (result.state==CAN_TX_RESULT_COMPLETE) app_completed++; else app_failed++;
                id=0u;
            }
        }
        if (!id && (int32_t)(now-next_can)>=0) {
            uint8_t data[8]={0x40u,(uint8_t)owner->diagnostics.role,(uint8_t)can_sequence,(uint8_t)(can_sequence>>8u)};
            uint32_t check=(can_sequence&0xffffu)^0x6192a5c3u;
            for (unsigned i=0u;i<4u;++i) data[4u+i]=(uint8_t)(check>>(8u*i));
            CAN_TxFrame_t frame={owner->diagnostics.role==1u ? 0x5a0u:0x5a1u,CAN_TX_ID_STANDARD,data,8u};
            CAN_TxSubmitStatus_t result=PlatformCanSubmitOneShot(owner->diagnostics.role==1u ? PLATFORM_CAN_BUS_2:PLATFORM_CAN_BUS_1,
                &application_source,&frame,CAN_TX_PRIORITY_BACKGROUND,50u,&id);
            if (result==CAN_TX_SUBMIT_ACCEPTED) { app_submitted++; can_sequence++; }
            else if (result!=CAN_TX_SUBMIT_NOT_READY) app_failed++;
            next_can=now+100u; // 10Hz跨任务提交；暂停期间不突发补发。
        }
        vTaskDelayUntil(&release,1u); // 固定1kHz唤醒，不使用忙等占据通信任务的时间。
    }
}
uint8_t BenchRuntimeStart(DualBench *b)
{
    if (!b || owner) return 0u;
    owner=b;
    stress_publisher=MessagePublisherRegister(0x72f0u,5u);
    stress_subscriber=MessageSubscriberRegister(0x72f0u,6u);
    if (!stress_publisher || !stress_subscriber) return 0u;
    const PlatformTaskConfig_t comm={"can-comm",CommunicationTask,NULL,1024u,PLATFORM_TASK_ABOVE_NORMAL};
    const PlatformTaskConfig_t app={"no-motion",ApplicationTask,NULL,512u,PLATFORM_TASK_NORMAL};
    if (!PlatformTaskCreateTracked(&comm,&communication_task) || !PlatformTaskCreateTracked(&app,&application_task)) return 0u;
    if (!BenchCanRxSeal()) return 0u;
    BenchBoardEnableInterrupts(); // 只有句柄、回调和登记都有效后才能让ISR生产数据。
    return (uint8_t)(osKernelStart()==osOK); // 正常启动不返回；main将任何返回视为失败。
}
void BenchRuntimeDiagnostics(DualBenchDiagnostics *d)
{
    PlatformTaskCriticalEnter();
    d->rtos_comm_runs=comm_runs; d->rtos_app_runs=app_runs; d->rtos_switches=g_bench_switches;
    d->rtos_idle_runs=idle_runs; d->rtos_comm_gap_us=comm_gap_us; d->rtos_app_jitter_us=app_jitter_us;
    d->app_can_submitted=app_submitted; d->app_can_completed=app_completed; d->app_can_failed=app_failed;
    d->app_message_checks=message_checks; d->app_message_corrupt=message_corrupt;
    PlatformTaskCriticalExit();
    d->rtos_comm_stack_free=(uint32_t)uxTaskGetStackHighWaterMark((TaskHandle_t)communication_task);
    d->rtos_app_stack_free=(uint32_t)uxTaskGetStackHighWaterMark((TaskHandle_t)application_task);
    d->rtos_min_heap=(uint32_t)xPortGetMinimumEverFreeHeapSize();
}
