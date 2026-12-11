/** @file dual_can_production_bridge_test.c
 * @brief 用真实话题桥与消息中心核对有效发布、过期撤销及重启后的小来源时刻。
 */
#include "topic_bridge.h"
#include "test_check.h"
#include <string.h>
static uint32_t now_ms;
uint32_t BenchBoardNow(void) { return now_ms; }
static void Synchronize(DualBench *b,uint32_t local,uint32_t remote)
{
    TEST_CHECK(TimeMappingReset(&b->time)==TIME_MAPPING_OK);
    for (unsigned i=0u;i<3u;++i)
        TEST_CHECK(TimeMappingObserveExchange(&b->time,local+i,remote+i,remote+i,local+i)==TIME_MAPPING_OK);
}
int main(void)
{
    DualBench b;
    TEST_CHECK(DualBenchInit(&b,2u,22u,200u));
    TEST_CHECK(BenchTopicBridgeInit(&b));
    b.diagnostics.peer_boot_id=11u;
    Synchronize(&b,200u,100u);
    CanTopicMessage_t message={.topic_id=0x7201u,.length=24u,.source_ms=100u,.first_rx_ms=202u};
    message.payload[8]=7u;
    TEST_CHECK(b.topic_observer(&b,&message,202u));
    BenchTopicBridgeService(202u);
    TEST_CHECK(b.diagnostics.bridge_published==1u && b.diagnostics.bridge_valid);
    TEST_CHECK(b.diagnostics.bridge_read_sequence==7u);
    TEST_CHECK(!b.topic_observer(&b,&message,203u)); // 相同来源时刻不能覆盖已发布值。
    TEST_CHECK(b.diagnostics.bridge_rejected==1u);
    b.peer_generation++; // 启动编号没有变化，但输入已被通信核心判为失效。
    BenchTopicBridgeService(204u);
    TEST_CHECK(!b.diagnostics.bridge_valid); // 原值还未过期，也必须立即撤销。
    BenchTopicBridgeService(260u);
    TEST_CHECK(!b.diagnostics.bridge_valid); // 消息中心不允许读取旧值。
    b.peer_generation++; // 模拟同编号冷启动，来源毫秒数重新从1开始。
    TEST_CHECK(b.diagnostics.peer_boot_id==11u);
    Synchronize(&b,400u,1u);
    message.source_ms=1u;
    message.first_rx_ms=402u;
    message.payload[8]=1u;
    TEST_CHECK(b.topic_observer(&b,&message,402u)); // 新启动段允许来源毫秒数重新从小值开始。
    BenchTopicBridgeService(402u);
    TEST_CHECK(b.diagnostics.bridge_valid && b.diagnostics.bridge_read_sequence==1u);
    TEST_CHECK(TimeMappingReset(&b.time)==TIME_MAPPING_OK);
    BenchTopicBridgeService(403u);
    TEST_CHECK(!b.diagnostics.bridge_valid); // 映射失效立即撤销旧话题。
    return 0;
}
