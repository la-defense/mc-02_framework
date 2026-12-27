/** @file runtime_stats_test.c
 * @brief 用受控时间和两项记录驱动真实的台架任务，验证发布边界及旧日志编号。
 */
#include "runtime_stats.h"
#include "../../test_check.h"
#include "bsp_log.h"
#include "bsp_observation.h"
#include "platform_os.h"
#include "platform_probe.h"
#include "platform_sync.h"
#include "platform_task_stats.h"
#include "task_monitor.h"
#include <setjmp.h>
#include <string.h>

extern volatile uint32_t runtime_stats_generation, runtime_stats_sample_id, runtime_stats_task_total;
extern volatile uint8_t runtime_stats_count, runtime_stats_truncated;
extern volatile uint16_t runtime_stats_stack[];
extern volatile uint32_t runtime_stats_runtime[];
extern volatile char runtime_stats_name[][PLATFORM_TASK_STATS_NAME_SIZE];

volatile PlatformProbe_t motor_prof_all, motor_prof_dji, motor_prof_lk;
volatile PlatformProbe_t dji_prof_pid, dji_prof_send;
volatile PlatformProbe_t ins_prof_all, ins_prof_read, ins_prof_ekf, ins_prof_temp;
volatile PlatformProbe_t can_prof_tx, can_prof_rx_isr;
volatile uint32_t can_prof_tx_spins, can_prof_tx_full, can_prof_rx_frames;

static jmp_buf stopped; // 台架任务不返回，只由测试替身在指定时间退出。
static unsigned ticks, releases, captures, published, logs;

uint8_t TaskMonitorRuntimeReleased(void) { return ++releases > 2u; }
uint32_t PlatformTimeNowMs(void) { return ticks * 200u; }
void PlatformTaskDelayMs(uint32_t ms)
{
    if (ms == 1u)
    {
        TEST_CHECK(releases <= 2u && !captures);
        return;
    }
    TEST_CHECK(ms == 200u && releases == 3u);
    if (++ticks == 151u)
        longjmp(stopped, 1);
}

uint8_t PlatformTaskStatsCapture(PlatformTaskStatsInfo_t *info)
{
    ++captures;
    TEST_CHECK(ticks == 25u * captures);
    if (captures >= 3u)
    {
        // 容量越界、读到一半失败、整张表失败，都不能破坏第二份读数。
        TEST_CHECK(runtime_stats_generation == 4u && runtime_stats_sample_id == 2u);
        TEST_CHECK(runtime_stats_count == 2u && runtime_stats_task_total == 3u);
        TEST_CHECK(runtime_stats_truncated && runtime_stats_stack[0] == 45u);
        TEST_CHECK(runtime_stats_runtime[0] == 230u && runtime_stats_name[0][0] == 'B');
    }
    info->captured_count = captures == 3u ? PLATFORM_TASK_STATS_MAX_COUNT + 1u :
                           captures == 6u ? 1u : 2u;
    info->total_task_count = captures == 2u ? 3u : info->captured_count;
    return captures != 5u;
}

uint8_t PlatformTaskStatsGetEntry(uint32_t index, PlatformTaskStatsEntry_t *entry)
{
    TEST_CHECK(index < 2u && captures != 3u);
    if (captures == 4u && index == 1u)
        return 0u;
    const uint8_t task_b = captures == 2u ? index == 0u : index == 1u; // 刻意交换任务顺序。
    *entry = (PlatformTaskStatsEntry_t){0};
    entry->name[0] = task_b ? 'B' : 'A';
    entry->priority = 1u;
    entry->runtime_counter = task_b ? (captures == 1u ? 200u : 230u) :
                                       (captures == 1u ? UINT32_MAX - 4u : 5u); // 回绕后差值为 10。
    entry->stack_high_water_words = task_b ? 45u : 72u;
    return 1u;
}

void BSPObservationCapture(void)
{
    ++published;
    TEST_CHECK(runtime_stats_generation == 2u * published);
    TEST_CHECK(runtime_stats_sample_id == published);
}

BSPLogStatus_t BSPLogSubmit(BSPLogEventId_t event, const BSPLogField_t *fields, uint8_t count)
{
    TEST_CHECK(count == 8u && (unsigned)event != 0x1E09u);
    if (captures == 2u)
    {
        TEST_CHECK((unsigned)event == 0x1E01u + logs + (logs >= 8u)); // 跳过旧屏幕事件。
        if (logs == 0u)
            TEST_CHECK(fields[1].value.u32 == 750u && fields[3].value.u32 == 250u);
        if (logs == 6u)
            TEST_CHECK(fields[1].value.u32 == 123u && fields[3].value.u32 == 2u); // 逻辑 CAN。
        if (logs == 8u)
            TEST_CHECK(fields[1].value.u32 == 45u && fields[3].value.u32 == 72u);
    }
    ++logs;
    return BSP_LOG_STATUS_QUEUED;
}

int main(void)
{
    can_prof_tx.calls = 123u;
    can_prof_tx_full = 2u;
    if (!setjmp(stopped))
        StartRuntimeStatsTask(NULL);
    TEST_CHECK(captures == 6u && published == 3u && logs == 12u);
    TEST_CHECK(runtime_stats_count == 1u && !runtime_stats_truncated);
    TEST_CHECK(!runtime_stats_stack[1] && !runtime_stats_runtime[1] && !runtime_stats_name[1][0]);
    return 0;
}
