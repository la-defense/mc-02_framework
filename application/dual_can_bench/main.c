/** @file main.c
 * @brief 仅CAN与计时的双板入口；两端链接同一份通信核心，不链接整车应用。
 */
#include "bench_board.h"
#include "topic_bridge.h"
#include "bench_can_service.h"
#include "bench_runtime.h"
#include "time_service.h"
#include <stdint.h>
#include "platform_sync.h"

volatile DualBenchDiagnostics g_bench_diag;
volatile DualBenchCommand g_bench_command;
const char g_bench_identity[] __attribute__((used,section(".bench_identity")))="MC02-0173 RTOS dual-can-only; board=" BENCH_BOARD_NAME "; source=" BENCH_SOURCE_HASH "; actuators=absent";
static struct { uint32_t magic, count, inverse; } boot_epoch __attribute__((section(".noinit")));
static DualBench bench;
static uint32_t next_publish,publish_sequence;

void _init(void) { }
void _fini(void) { }
void HardFault_Handler(void)
{
    g_bench_diag.init_error=0xf001u; // 不尝试从未知故障继续收发。
    for (;;) { }
}
int main(void)
{
    DualBenchDiagnostics hardware={0};
    uint32_t error=BenchBoardInit(&hardware);
    if (error) {
        g_bench_diag.magic=DUAL_BENCH_MAGIC;
        g_bench_diag.init_error=error;
        for (;;) { } // 初始化失败时只供调试器读取阶段号。
    }
    if (boot_epoch.magic!=0xb007faceu || boot_epoch.inverse!=~boot_epoch.count) boot_epoch.count=0u;
    boot_epoch.count++; // 保留热复位代次；冷启动不是安全认证会话。
    boot_epoch.inverse=~boot_epoch.count;
    boot_epoch.magic=0xb007faceu;
    uint32_t boot_id=boot_epoch.count^(uint32_t)BENCH_FIRMWARE_TAG;
    if (!boot_id) boot_id=1u;
    (void)DualBenchInit(&bench,BENCH_ROLE,boot_id,BenchBoardNow());
    if (!BenchCanInit(&bench) || !BenchTimeInit(&bench) || !BenchTopicBridgeInit(&bench)) {
        g_bench_diag.init_error=0xb001u;
        for (;;) { } // 话题登记失败时不发送测试帧。
    }
    bench.diagnostics.system_clock_hz=hardware.system_clock_hz;
    bench.diagnostics.can_clock_hz=hardware.can_clock_hz;
    bench.diagnostics.reset_flags=hardware.reset_flags;
    bench.diagnostics.firmware_tag=BENCH_FIRMWARE_TAG;
    next_publish=BenchBoardNow();
    (void)BenchRuntimeStart(&bench);
    g_bench_diag.init_error=0xb002u; // 内核正常启动不返回。
    for (;;) { }
}

void BenchCommunicationStep(void)
{
    DualBenchCommand command=g_bench_command; // 三个32位字段；主机最后写request提交。
    DualBenchTick(&bench,BenchBoardNow(),&command);
    (void)BenchCanDispatchRx(64u); // 唯一通信任务派发ISR接收队列，不在中断运行协议。
    BenchTimeService(BenchBoardNow());
    for (unsigned i=0u;i<16u;++i) {
        DualBenchFrame frame;
        if (!DualBenchPeek(&bench,BenchBoardNow(),&frame)) break;
        CAN_TxFrame_t queued={frame.id,CAN_TX_ID_STANDARD,frame.data,frame.length};
        uint32_t request;
        CAN_TxSubmitStatus_t status=PlatformCanSubmitBatchUntil(
            BENCH_ROLE==1 ? PLATFORM_CAN_BUS_2:PLATFORM_CAN_BUS_1,&bench,&queued,1u,
            CAN_TX_PRIORITY_BACKGROUND,frame.expiry_ms,&request);
        if (status==CAN_TX_SUBMIT_FULL) break; // 原队首保留，下一轮仍按原截止时刻尝试。
        DualBenchTxResult(&bench,status==CAN_TX_SUBMIT_ACCEPTED ? 1:-1);
    }
    BenchBoardPoll(&bench.diagnostics);
    BenchCanRxDiagnostics(&bench.diagnostics);
    BenchCanService(BenchBoardNow());
    BenchTopicBridgeService(BenchBoardNow());
    if ((int32_t)(BenchBoardNow()-next_publish)>=0) {
        BenchRuntimeDiagnostics(&bench.diagnostics);
        g_bench_diag.rtos_publish_sequence=publish_sequence+1u;
        g_bench_diag.publish_sequence=publish_sequence+1u; // 先标记复制中，主机不能接受这一轮。
        PlatformMemoryBarrier();
        publish_sequence+=2u;
        bench.diagnostics.publish_sequence=publish_sequence;
        bench.diagnostics.rtos_publish_sequence=publish_sequence;
        g_bench_diag=bench.diagnostics; // 最后一个字段写入偶数，表示整份统计已经复制完。
        PlatformMemoryBarrier();
        next_publish=BenchBoardNow()+250u; // 4Hz诊断发布，不影响CAN和控制协议的拍点。
    }
}
