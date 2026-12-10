/** @file dual_can_bench_test.c
 * @brief 两份真实通信核心互连，检查排队、对时、过期与恢复行为；不接硬件。
 */
#include "dual_can_bench.h"
#include "test_check.h"
#include <stdio.h>
#include <string.h>

static DualBench a,b;
static DualBenchCommand ca,cb;
static uint32_t clock_ms;
static void Transfer(DualBench *from, DualBench *to, uint32_t from_now, uint32_t to_now)
{
    DualBenchFrame frame;
    for (unsigned n=0u;n<64u && DualBenchPeek(from,from_now,&frame);++n) {
        DualBenchTxResult(from,1); // 先模拟硬件接受，再交付给对端，不能把入队视为接收。
        DualBenchReceive(to,&frame,to_now);
    }
}
static void Run(unsigned duration)
{
    for (unsigned i=0;i<duration;++i,++clock_ms) {
        DualBenchTick(&a,clock_ms,&ca);
        DualBenchTick(&b,clock_ms+123u,&cb); // 两板时钟故意相差123ms。
        Transfer(&a,&b,clock_ms,clock_ms+123u);
        Transfer(&b,&a,clock_ms+123u,clock_ms);
        Transfer(&a,&b,clock_ms,clock_ms+123u); // 派发本轮新产生的响应。
    }
}
static void Command(DualBenchCommand *c, uint32_t opcode, uint32_t argument)
{
    c->opcode=opcode; c->argument=argument; c->request++; // request最后发布。
}
int main(void)
{
    TEST_CHECK(!DualBenchInit(NULL,1u,1u,0u));
    TEST_CHECK(!DualBenchInit(&a,0u,1u,0u));
    TEST_CHECK(DualBenchInit(&a,1u,11u,0u));
    TEST_CHECK(DualBenchInit(&b,2u,22u,123u));
    Run(5000u);
    TEST_CHECK(a.diagnostics.online && b.diagnostics.online);
    TEST_CHECK(a.diagnostics.sync_offset_ms==123 && b.diagnostics.sync_offset_ms==-123);
    TEST_CHECK(a.diagnostics.topic_rx>100u && b.diagnostics.topic_rx>50u);
    TEST_CHECK(!a.diagnostics.permission && !b.diagnostics.permission);
    TEST_CHECK(!a.diagnostics.raw_gaps && !b.diagnostics.raw_gaps);
    TEST_CHECK(!a.diagnostics.raw_order && !b.diagnostics.raw_order);
    Command(&ca,2u,1u); Command(&cb,2u,1u); Run(50u);
    TEST_CHECK(a.diagnostics.permission && b.diagnostics.permission);
    Command(&ca,1u,1u); Run(200u); // 单向停发，两端都必须撤销许可。
    TEST_CHECK(!a.diagnostics.permission && !b.diagnostics.permission);
    Command(&ca,1u,0u); Run(500u);
    TEST_CHECK(a.diagnostics.online && b.diagnostics.online);
    TEST_CHECK(!a.diagnostics.permission && !b.diagnostics.permission); // 恢复不会复用旧使能编号。
    Command(&ca,2u,2u); Command(&cb,2u,2u); Run(50u);
    TEST_CHECK(a.diagnostics.permission && b.diagnostics.permission);
    uint32_t stale=b.diagnostics.topic_stale;
    Command(&ca,3u,1u); Run(50u);
    TEST_CHECK(b.diagnostics.topic_stale>stale && !b.diagnostics.permission);
    uint32_t orders=b.diagnostics.topic_order;
    Command(&ca,3u,2u); Run(50u);
    Command(&ca,3u,3u); Run(50u);
    TEST_CHECK(b.diagnostics.topic_order>orders);
    uint32_t crcs=b.diagnostics.topic_crc;
    Command(&ca,3u,4u); Run(50u);
    TEST_CHECK(b.diagnostics.topic_crc>crcs);
    Command(&ca,3u,5u); Run(100u);
    TEST_CHECK(b.diagnostics.online); // 丢片后正常消息仍能重新开始拼接。
    TEST_CHECK(DualBenchInit(&b,2u,23u,clock_ms+123u)); // 模拟对端重启且时钟重新起步。
    memset(&cb,0,sizeof(cb));
    Run(4000u);
    TEST_CHECK(a.diagnostics.online && b.diagnostics.online);
    TEST_CHECK(!a.diagnostics.permission && !b.diagnostics.permission);
    TEST_CHECK(a.diagnostics.peer_boot_id==23u);
    DualBench isolated;
    TEST_CHECK(DualBenchInit(&isolated,1u,1u,0xfffff800u));
    DualBenchTick(&isolated,0xfffff800u+3000u,NULL);
    DualBenchFrame frame;
    TEST_CHECK(DualBenchPeek(&isolated,0xfffff800u+3000u,&frame));
    DualBenchTxResult(&isolated,0);
    TEST_CHECK(DualBenchPeek(&isolated,0xfffff800u+3000u,&frame)); // busy不能出队。
    TEST_CHECK(!DualBenchPeek(&isolated,0xfffff800u+3100u,&frame));
    TEST_CHECK(isolated.diagnostics.tx_expired>0u); // 旧帧在回绕附近也不能续期。
    puts("dual_can_bench: transport, mapping, expiry, replay, restart and rearm passed");
    return 0;
}
