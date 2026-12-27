/** @file runtime_stats.c
 * @brief 从原面板任务提取台架统计。采样失败时保留上次完整读数。
 */
#include "runtime_stats.h"
#include "bsp_log.h"
#include "bsp_observation.h"
#include "platform_os.h"
#include "platform_probe.h"
#include "platform_sync.h"
#include "platform_task_stats.h"
#include "task_monitor.h"
#include "config/build_selection.h"
#include <string.h>

// 每 25 个采样周期记录一次任务运行计数，供调试读取；任务耗时比例用前后差值计算。
// 原始计数来自 getRunTimeCounterValue()，当前返回 CYCCNT/1000。
#define RUNTIME_STATS_PERIOD 25u /* 25 个 200ms 周期 = 5s */
#define RUNTIME_STATS_MAX PLATFORM_TASK_STATS_MAX_COUNT
#define RUNTIME_STATS_LAYOUT 0x52543102u
volatile uint32_t runtime_stats_layout = RUNTIME_STATS_LAYOUT;
volatile uint32_t runtime_stats_generation = 0u;
volatile uint32_t runtime_stats_sample_id = 0u;
volatile uint32_t runtime_stats_captured_ms = 0u;
volatile uint32_t runtime_stats_task_total = 0u;
volatile uint8_t runtime_stats_truncated = 0u;
volatile uint32_t runtime_stats_total = 0;
volatile uint8_t runtime_stats_count = 0;
_Alignas(uint32_t) volatile uint32_t runtime_stats_runtime[RUNTIME_STATS_MAX] = {0};
_Alignas(uint32_t) volatile uint8_t runtime_stats_prio[RUNTIME_STATS_MAX] = {0};
_Alignas(uint32_t) volatile char runtime_stats_name[RUNTIME_STATS_MAX][PLATFORM_TASK_STATS_NAME_SIZE] = {{0}};
/* 各任务"历史最小剩余栈"（word, 4 字节/word；0 = 已经溢出）。
   统计由平台任务接口读取，当前 FreeRTOS 后端映射 usStackHighWaterMark。
   顺序与 runtime_stats_name[] / [cpu] 那一行一致 —— 改动任务栈大小前先看这个数字。 */
_Alignas(uint32_t) volatile uint16_t runtime_stats_stack[RUNTIME_STATS_MAX] = {0};

/* 其它模块的分段探针(定义见各自的 .c), 用于 RTT 汇总行 */
#if MC02_FEATURE_MOTOR_CONTROL
extern volatile PlatformProbe_t motor_prof_all, motor_prof_dji, motor_prof_lk;
#endif
#if MC02_SELECTED_DRIVER_DJI
extern volatile PlatformProbe_t dji_prof_pid, dji_prof_send;
#endif
extern volatile PlatformProbe_t ins_prof_all, ins_prof_read, ins_prof_ekf, ins_prof_temp;
extern volatile PlatformProbe_t can_prof_tx, can_prof_rx_isr;
extern volatile uint32_t can_prof_tx_spins, can_prof_tx_full, can_prof_rx_frames;

/* RTOS 计时单位: getRunTimeCounterValue() 返回 CYCCNT/1000, 即"千周期",
   480MHz 下一单位 = 1/480 ms ≈ 2.083us。换算成 us 用 *1000/480。 */
typedef struct
{
    char name[PLATFORM_TASK_STATS_NAME_SIZE];
    uint32_t runtime;
} PreviousTask_t;

// 每 200 ms 至多提交一条统计事件，保留原有日志编号，便于读取旧记录。
#define STATS_LOG_GROUPS 12u
static const BSPLogEventId_t runtime_stats_log_events[STATS_LOG_GROUPS] = {
    EV_MODULES_LCD_LCD_STATS_C_01, EV_MODULES_LCD_LCD_STATS_C_02,
    EV_MODULES_LCD_LCD_STATS_C_03, EV_MODULES_LCD_LCD_STATS_C_04,
    EV_MODULES_LCD_LCD_STATS_C_05, EV_MODULES_LCD_LCD_STATS_C_06,
    EV_MODULES_LCD_LCD_STATS_C_07, EV_MODULES_LCD_LCD_STATS_C_08,
    EV_MODULES_LCD_LCD_STATS_C_09, EV_MODULES_LCD_LCD_STATS_C_10,
    EV_MODULES_LCD_LCD_STATS_C_11, EV_MODULES_LCD_LCD_STATS_C_12};
static BSPLogField_t runtime_stats_log_fields[STATS_LOG_GROUPS][8];
static uint8_t runtime_stats_log_next_group;
static uint8_t runtime_stats_log_pending;

static size_t runtime_stats_text_length(const char *text, size_t limit)
{
    size_t length = 0u;
    if (text == NULL)
        return 0u;
    while (length < limit && text[length] != '\0')
        ++length;
    return length;
}

static void runtime_stats_set_pair(uint8_t group, uint8_t pair, const char *name,
                               size_t name_length, uint32_t value)
{
    uint8_t field = (uint8_t)(pair * 2u);
    runtime_stats_log_fields[group][field] = BSP_LOG_FIELD_TEXT(name, name_length);
    runtime_stats_log_fields[group][field + 1u] = BSP_LOG_FIELD_U32(value);
}

static void runtime_stats_set_literal(uint8_t group, uint8_t pair, const char *name, uint32_t value)
{
    runtime_stats_set_pair(group, pair, name, runtime_stats_text_length(name, BSP_LOG_TEXT_MAX), value);
}

static void runtime_stats_prepare_logs(uint32_t delta_total, const uint32_t *deltas)
{
    static const char *const segment_names[9] = {
        "mot_all", "mot_dji", "mot_lk", "dji_pid", "dji_send",
        "ins_all", "ins_read", "ins_ekf", "ins_temp"};
    static const char *const can_names[6] = {
        "tx_calls", "tx_full", "tx_spins", "tx_max", "rx_frames", "rx_isr_max"};
    uint32_t segment_values[9] = {
#if MC02_FEATURE_MOTOR_CONTROL
        motor_prof_all.last_us, motor_prof_dji.last_us, motor_prof_lk.last_us,
#else
        0u, 0u, 0u,
#endif
#if MC02_SELECTED_DRIVER_DJI
        dji_prof_pid.last_us, dji_prof_send.last_us, ins_prof_all.last_us,
#else
        0u, 0u, ins_prof_all.last_us,
#endif
        ins_prof_read.last_us, ins_prof_ekf.last_us, ins_prof_temp.last_us};
    uint32_t can_values[6] = {
        can_prof_tx.calls, can_prof_tx_full, can_prof_tx_spins, can_prof_tx.max_us,
        can_prof_rx_frames, can_prof_rx_isr.max_us};
    for (uint8_t group = 0u; group < STATS_LOG_GROUPS; ++group)
    {
        for (uint8_t pair = 0u; pair < 4u; ++pair)
        {
            runtime_stats_log_fields[group][pair * 2u] = BSP_LOG_FIELD_TEXT_LITERAL("");
            runtime_stats_log_fields[group][pair * 2u + 1u] = BSP_LOG_FIELD_U32(0u);
        }
    }

    for (uint8_t i = 0u; i < runtime_stats_count; ++i)
    {
        uint32_t permille = (delta_total != 0u)
                                ? (uint32_t)(((uint64_t)deltas[i] * 1000u) / delta_total)
                                : 0u;
        runtime_stats_set_pair((uint8_t)(i / 4u), (uint8_t)(i % 4u),
                           (const char *)runtime_stats_name[i],
                           runtime_stats_text_length((const char *)runtime_stats_name[i],
                                                 PLATFORM_TASK_STATS_NAME_SIZE - 1u), permille);
    }
    for (uint8_t i = 0u; i < 9u; ++i)
        runtime_stats_set_literal((uint8_t)(3u + i / 4u), (uint8_t)(i % 4u),
                              segment_names[i], segment_values[i]);
    for (uint8_t i = 0u; i < 6u; ++i)
        runtime_stats_set_literal((uint8_t)(6u + i / 4u), (uint8_t)(i % 4u),
                              can_names[i], can_values[i]);
    for (uint8_t i = 0u; i < runtime_stats_count; ++i)
        runtime_stats_set_pair((uint8_t)(9u + i / 4u), (uint8_t)(i % 4u),
                           (const char *)runtime_stats_name[i],
                           runtime_stats_text_length((const char *)runtime_stats_name[i],
                                                 PLATFORM_TASK_STATS_NAME_SIZE - 1u),
                           runtime_stats_stack[i]);

    runtime_stats_log_next_group = 0u;
    runtime_stats_log_pending = STATS_LOG_GROUPS;
}

static void runtime_stats_log_step(void)
{
    if (runtime_stats_log_pending == 0u)
        return;

    uint8_t group = runtime_stats_log_next_group;
    // 旧事件 0x1E09 只记录面板耗时，保留编号但不再发布。
    if (group != 8u)
        (void)BSPLogSubmit(runtime_stats_log_events[group], runtime_stats_log_fields[group], 8u);
    ++runtime_stats_log_next_group;
    --runtime_stats_log_pending;
}
// 记录各任务计数与剩余栈；第一次只保存基数，从第二次开始报告这一段时间的占用。
static void capture_runtime_stats(void)
{
    static PreviousTask_t prev[RUNTIME_STATS_MAX];
    static uint8_t prev_cnt = 0;
    PlatformTaskStatsInfo_t task_info;

    if (runtime_stats_layout != RUNTIME_STATS_LAYOUT)
        return; // 调试工具声明了不兼容的布局时，不覆盖它正在读取的数组。

    // 后端可能只成功读出半张表。在本任务的栈中收齐后再改公开数组，
    // 否则某一项读取失败会使旧样本永久处于写入状态。
    if (!PlatformTaskStatsCapture(&task_info) ||
        task_info.captured_count > RUNTIME_STATS_MAX ||
        task_info.captured_count > task_info.total_task_count)
        return;
    const uint32_t n = task_info.captured_count;
    PlatformTaskStatsEntry_t staged[RUNTIME_STATS_MAX];
    for (uint32_t i = 0u; i < n; ++i)
    {
        if (!PlatformTaskStatsGetEntry(i, &staged[i]))
            return;
    }

    uint32_t generation = (runtime_stats_generation + 1u) | 1u; // 奇数表示正在更新。
    runtime_stats_generation = generation;
    PlatformMemoryBarrier(); // 让读取者先看到写入标记，再看到数组的变化。

    // 总量取各任务累计计数之和，计数单位沿用 CYCCNT/1000，下面按同名任务求差。
    uint32_t sum = 0u; // 在逐项复制时累计被记录任务的运行计数。
    runtime_stats_count = (uint8_t)n; // 发布本次数组中实际记录的任务数。
    runtime_stats_task_total = task_info.total_task_count; // 保存捕获前后观察到的任务总数。
    runtime_stats_truncated = (uint8_t)(task_info.total_task_count > n); // 标记固定容量未能容纳全部任务。
    runtime_stats_captured_ms = PlatformTimeNowMs(); // 为本次统计附上平台毫秒时间。
    ++runtime_stats_sample_id; // 每次成功捕获都推进样本编号。
    if (runtime_stats_sample_id == 0u)
        runtime_stats_sample_id = 1u; // 0 保留为尚未发布统计的标记。

    uint32_t deltas[RUNTIME_STATS_MAX] = {0}; // 任务索引对应的占用差值先清零。
    uint32_t delta_total = 0u; // 汇总本轮能与旧任务名匹配的运行计数差。

    // 按任务逐项保存名称、优先级和剩余栈，再与上次记录配对。
    for (uint32_t i = 0; i < n; ++i)
    {
        const PlatformTaskStatsEntry_t entry = staged[i]; // 条目已全部读取成功。
        runtime_stats_runtime[i] = entry.runtime_counter; // 保存任务累计运行计数。
        runtime_stats_prio[i] = (uint8_t)entry.priority; // 保留原调试布局中的8位优先级。
        runtime_stats_stack[i] = (uint16_t)entry.stack_high_water_words; // 保留原布局的剩余栈字数。
        memcpy((void *)runtime_stats_name[i], entry.name, sizeof(entry.name)); // 连同结束符复制完整任务名。
        sum += entry.runtime_counter; // 计算被捕获任务的累计运行计数之和。

        // 任务排列可能变化，按名字查找上一次记录，找到后只计算这一对的差值。
        for (uint8_t k = 0; k < prev_cnt; ++k)
        {
            if (strncmp((const char *)runtime_stats_name[i], prev[k].name, sizeof(prev[k].name)) == 0)
            {
                deltas[i] = runtime_stats_runtime[i] - prev[k].runtime;
                delta_total += deltas[i]; // 只累计同名任务两次快照之间的无符号差值。
                break; // 每条当前任务最多匹配一条历史记录。
            }
        }
    }
    runtime_stats_total = sum; // 完成逐条复制后再发布运行计数总量。

    if (prev_cnt != 0u)
        runtime_stats_prepare_logs(delta_total, deltas); // 首次只建立基线，之后才生成差值日志。

    // 本次结果作为下一轮的比较起点，名称连同结尾 0 一起保存。
    for (uint32_t i = 0; i < n; ++i)
    {
        for (uint8_t k = 0; k < PLATFORM_TASK_STATS_NAME_SIZE; ++k)
            prev[i].name[k] = (char)runtime_stats_name[i][k];
        prev[i].runtime = runtime_stats_runtime[i]; // 保存同一任务本次的累计计数基线。
    }
    prev_cnt = (uint8_t)n; // 下一次统计只匹配本次确实捕获到的任务。

    /* 清掉旧任务留下的尾项，避免调试器把缩短后的列表误读成完整快照。 */
    for (uint32_t i = n; i < RUNTIME_STATS_MAX; ++i)
    {
        runtime_stats_runtime[i] = 0u; // 清除上次比本次更多的任务运行计数。
        runtime_stats_prio[i] = 0u; // 清除对应的旧优先级。
        runtime_stats_stack[i] = 0u; // 清除对应的旧栈余量。
        memset((void *)runtime_stats_name[i], 0, sizeof(runtime_stats_name[i])); // 清除旧名称避免误读。
    }

    PlatformMemoryBarrier(); // 确保数组先写完，再让调试读取者看到偶数版本。
    runtime_stats_generation = generation + 1u; // 偶数版本表示本次统计可以完整读取。
    BSPObservationCapture(); // 同步更新供现有只读工具读取的通用观测记录。
}

void StartRuntimeStatsTask(void const *argument)
{
    (void)argument;
    while (!TaskMonitorRuntimeReleased())
        PlatformTaskDelayMs(1u); // 启动协调完成前不读取其他任务。

    uint8_t ticks = 0u;
    for (;;)
    {
        PlatformTaskDelayMs(200u); // 沿用台架日志间隔，不占用控制任务的时间片。
        if (++ticks == RUNTIME_STATS_PERIOD)
        {
            ticks = 0u;
            capture_runtime_stats(); // 发布任务计数、栈余量和各模块耗时。
        }
        runtime_stats_log_step(); // 分批提交，避免一次占满日志队列。
    }
}
