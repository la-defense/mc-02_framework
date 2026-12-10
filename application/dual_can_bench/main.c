/** @file main.c
 * @brief 仅CAN与计时的双板入口；两端链接同一份通信核心，不链接整车应用。
 */
#include "bench_board.h"
#include "topic_bridge.h"
#include <stdint.h>

volatile DualBenchDiagnostics g_bench_diag;
volatile DualBenchCommand g_bench_command;
const char g_bench_identity[] __attribute__((used,section(".bench_identity")))="MC02-0172 dual-can-only; board=" BENCH_BOARD_NAME "; source=" BENCH_SOURCE_HASH "; actuators=absent";
static struct { uint32_t magic, count, inverse; } boot_epoch __attribute__((section(".noinit")));
static DualBench bench;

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
    if (!BenchTopicBridgeInit(&bench)) {
        g_bench_diag.init_error=0xb001u;
        for (;;) { } // 话题登记失败时不发送测试帧。
    }
    bench.diagnostics.system_clock_hz=hardware.system_clock_hz;
    bench.diagnostics.can_clock_hz=hardware.can_clock_hz;
    bench.diagnostics.reset_flags=hardware.reset_flags;
    bench.diagnostics.firmware_tag=BENCH_FIRMWARE_TAG;
    uint32_t next_publish=BenchBoardNow();
    for (;;) {
        DualBenchCommand command=g_bench_command; // 三个32位字段；主机最后写request提交。
        DualBenchTick(&bench,BenchBoardNow(),&command);
        for (unsigned i=0u;i<32u;++i) {
            DualBenchFrame received;
            int status=BenchBoardReceive(&received);
            if (status==0) break;
            if (status>0) DualBenchReceive(&bench,&received,BenchBoardNow());
            else bench.diagnostics.rx_invalid++;
        }
        for (unsigned i=0u;i<16u;++i) {
            DualBenchFrame frame;
            if (!DualBenchPeek(&bench,BenchBoardNow(),&frame)) break;
            int status=BenchBoardSend(&frame);
            DualBenchTxResult(&bench,status);
            if (status==0) break; // 忙时让下一轮处理，不能无界等待邮箱。
        }
        BenchTopicBridgeService(BenchBoardNow());
        BenchBoardPoll(&bench.diagnostics);
        if ((int32_t)(BenchBoardNow()-next_publish)>=0) {
            g_bench_diag=bench.diagnostics; // 降至10Hz发布，避免读块跨过持续变化的副本。
            next_publish=BenchBoardNow()+100u;
        }
    }
}
