/** @file task_monitor_progress_test.c
 * @brief 用生产任务监控实现检查配置、任务进度、总期限及核心／辅助故障处理。
 * @note 测试替换 HAL 时钟、RTOS 等待和安全寄存器，不连接开发板。
 */
#include <stdint.h>
#include <string.h>

#include "main.h"
#include "task_monitor.h"
#include "bsp_reset_recovery.h"
#include "../../test_check.h"

GPIO_TypeDef mc02_test_gpiob;
GPIO_TypeDef mc02_test_gpioc;
TIM_TypeDef mc02_test_tim3;
RCC_TypeDef mc02_test_rcc;
uint32_t mc02_test_irq_disabled;
uint32_t mc02_test_primask;
uint32_t mc02_test_tick;
uint32_t mc02_test_ipsr;

static uint32_t watchdog_feed_count;
static uint32_t task_health_calls;
static uint8_t reported_task_health;
static uint32_t degrade_count;
static uint32_t degraded_id;
static uint32_t degraded_mask;
static uint32_t rtos_delay_count;
static uint8_t scheduler_running;

void MC02TestRecordFault(ResetRecoveryCause_e cause)
{
    (void)cause; // 此测试只观察任务状态和降级，不校验故障记录的具体内容。
}

uint8_t osKernelRunning(void)
{
    return scheduler_running;
}

void osDelay(uint32_t milliseconds)
{
    rtos_delay_count++;
    mc02_test_tick += milliseconds;
}

void DWT_Delay(float seconds)
{
    mc02_test_tick += (uint32_t)(seconds * 1000.0f);
}

void BSP_WatchdogFeed(void)
{
    watchdog_feed_count++;
}

void RobotSafetySetTaskHealthy(uint8_t healthy)
{
    task_health_calls++;
    reported_task_health = healthy;
}

void MC02TestLogError(void)
{
}

static void DegradeDependency(TaskMonitor_Id_e id, uint32_t mask, void *context)
{
    uint32_t *callback_count = (uint32_t *)context;
    (*callback_count)++;
    degraded_id = (uint32_t)id;
    degraded_mask = mask;
}

static TaskMonitor_Result_e InitConfiguredForTest(const TaskMonitorTaskConfig_t *configs,
                                                  uint32_t count)
{
    // 生产初始化要求调度器尚未运行；测试在调用后再模拟任务运行期。
    scheduler_running = 0u;
    const TaskMonitor_Result_e result = TaskMonitorInitConfigured(configs, count);
    scheduler_running = 1u;
    return result;
}

static uint8_t OutputsAreOff(void)
{
    const uint32_t power_pins = POWER_24V_1_Pin | POWER_24V_2_Pin | POWER_5V_Pin;
    return (uint8_t)(mc02_test_gpiob.BSRR == (1u << 17u) &&
                     mc02_test_gpioc.BSRR == (power_pins << 16u) &&
                     mc02_test_tim3.CCR4 == 0u &&
                     (mc02_test_tim3.CCER & TIM_CCER_CC4E) == 0u &&
                     (mc02_test_tim3.CR1 & TIM_CR1_CEN) == 0u);
}

static const TaskMonitorTaskConfig_t core_and_event_configs[] = {
    {.id = TASK_MONITOR_INS,
     .name = "CORE_TEST",
     .mode = TASK_MONITOR_MODE_PERIODIC,
     .role = TASK_MONITOR_ROLE_CORE,
     .period_ms = 5u,
     .deadline_ms = 10u,
     .startup_grace_ms = 5u},
    {.id = TASK_MONITOR_MOTOR,
     .name = "CORE_MOTOR_TEST",
     .mode = TASK_MONITOR_MODE_PERIODIC,
     .role = TASK_MONITOR_ROLE_CORE,
     .period_ms = 5u,
     .deadline_ms = 10u,
     .startup_grace_ms = 5000u},
    {.id = TASK_MONITOR_OPTIONAL_0,
     .name = "EVENT_TEST",
     .mode = TASK_MONITOR_MODE_EVENT,
     .role = TASK_MONITOR_ROLE_AUXILIARY,
     .period_ms = 0u,
     .deadline_ms = 20u,
     .startup_grace_ms = 5u,
     .dependency_mask = 0x04u,
     .degrade_callback = DegradeDependency,
     .callback_context = &degrade_count},
};

static const TaskMonitorTaskConfig_t event_only_config = {
    .id = TASK_MONITOR_OPTIONAL_1,
    .name = "EVENT_ONLY",
    .mode = TASK_MONITOR_MODE_EVENT,
    .role = TASK_MONITOR_ROLE_AUXILIARY,
    .period_ms = 0u,
    .deadline_ms = 10u,
    .startup_grace_ms = 5u,
    .dependency_mask = 0x20u,
    .degrade_callback = DegradeDependency,
    .callback_context = &degrade_count,
};

static void ResetFakes(uint32_t now)
{
    mc02_test_gpiob = (GPIO_TypeDef){0};
    mc02_test_gpioc = (GPIO_TypeDef){0};
    mc02_test_tim3 = (TIM_TypeDef){0};
    mc02_test_rcc = (RCC_TypeDef){0};
    mc02_test_irq_disabled = 0u;
    mc02_test_primask = 0u;
    mc02_test_ipsr = 0u;
    mc02_test_tick = now;
    watchdog_feed_count = 0u;
    task_health_calls = 0u;
    reported_task_health = 1u;
    degrade_count = 0u;
    degraded_id = UINT32_MAX;
    degraded_mask = 0u;
    rtos_delay_count = 0u;
    scheduler_running = 0u;
}

int main(void)
{
    ResetFakes(100u);
    TaskMonitorProgressState_t before = {.begin_count = 77u};
    TEST_CHECK(TaskMonitorGetProgressState(TASK_MONITOR_INS, &before) ==
               TASK_MONITOR_RESULT_NOT_INITIALIZED);
    TEST_CHECK(before.begin_count == 77u);

    TEST_CHECK(InitConfiguredForTest(core_and_event_configs, 3u) == TASK_MONITOR_RESULT_OK);
    TaskMonitorProgressState_t core_state = {0};
    TEST_CHECK(TaskMonitorGetProgressState(TASK_MONITOR_INS, &core_state) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(core_state.mode == TASK_MONITOR_MODE_PERIODIC);
    TEST_CHECK(core_state.state == TASK_MONITOR_STATE_NOT_STARTED);
    TEST_CHECK(core_state.started == 0u && core_state.has_completed == 0u);
    mc02_test_primask = 1u; // 模拟调用者在进入前已经屏蔽中断。
    TEST_CHECK(TaskMonitorGetProgressState(TASK_MONITOR_INS, &core_state) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(mc02_test_primask == 1u && mc02_test_irq_disabled == 1u); // 返回后继续保持屏蔽。
    mc02_test_primask = 0u; // 后续测试恢复普通任务状态。
    mc02_test_irq_disabled = 0u;

    // 调度器已运行时拒绝重置，不能借重初始化清除活动状态或锁存故障。
    TEST_CHECK(TaskMonitorInitConfigured(core_and_event_configs, 3u) ==
               TASK_MONITOR_RESULT_SCHEDULER_RUNNING);
    TaskMonitorTaskConfig_t invalid_duplicate[2] = {
        core_and_event_configs[0], core_and_event_configs[0]};
    TEST_CHECK(InitConfiguredForTest(invalid_duplicate, 2u) ==
               TASK_MONITOR_RESULT_BAD_CONFIGURATION);
    TaskMonitorProgressState_t after_invalid_init = {0};
    TEST_CHECK(TaskMonitorGetProgressState(TASK_MONITOR_INS, &after_invalid_init) ==
               TASK_MONITOR_RESULT_OK);
    TEST_CHECK(after_invalid_init.state == TASK_MONITOR_STATE_NOT_STARTED);

    mc02_test_ipsr = 7u; // 任意非零异常编号都必须拒绝任务进度更新。
    TEST_CHECK(TaskMonitorBeginWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_CONTEXT);
    TEST_CHECK(TaskMonitorReportProgress(TASK_MONITOR_INS, 1u) == TASK_MONITOR_RESULT_CONTEXT);
    TEST_CHECK(TaskMonitorSetWaiting(TASK_MONITOR_INS, TASK_MONITOR_WAIT_EVENT) ==
               TASK_MONITOR_RESULT_CONTEXT);
    TEST_CHECK(TaskMonitorCompleteWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_CONTEXT);
    mc02_test_ipsr = 0u;

    // 事件任务已经进入等待状态；等待很久也不会因没有新事件而超时。
    TEST_CHECK(TaskMonitorSetWaiting(TASK_MONITOR_OPTIONAL_0,
                                     TASK_MONITOR_WAIT_EVENT) == TASK_MONITOR_RESULT_OK);
    TaskMonitorProgressState_t waiting_state = {0};
    TEST_CHECK(TaskMonitorGetProgressState(TASK_MONITOR_OPTIONAL_0, &waiting_state) ==
               TASK_MONITOR_RESULT_OK);
    TEST_CHECK(waiting_state.wait_reason == TASK_MONITOR_WAIT_EVENT);
    TEST_CHECK(waiting_state.waiting_since_ms == 100u);
    mc02_test_tick = 105u;
    TaskMonitorTick();
    TEST_CHECK(TaskMonitorAllAlive() == 1u);
    TEST_CHECK(watchdog_feed_count == 1u);
    TEST_CHECK(degrade_count == 0u);
    mc02_test_tick = 106u;
    TaskMonitorTick();
    TEST_CHECK(TaskMonitorAllAlive() == 0u);
    TEST_CHECK(watchdog_feed_count == 1u);
    TEST_CHECK(reported_task_health == 0u);
    TEST_CHECK(OutputsAreOff() != 0u);

    // 工作中的重复进度只记录阶段；固定总期限仍从 BeginWork 时计算。
    ResetFakes(200u);
    TEST_CHECK(InitConfiguredForTest(core_and_event_configs, 3u) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorSetWaiting(TASK_MONITOR_OPTIONAL_0,
                                     TASK_MONITOR_WAIT_EVENT) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorBeginWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_OK);
    for (uint32_t step = 1u; step <= 6u; ++step)
    {
        mc02_test_tick += 2u;
        TEST_CHECK(TaskMonitorReportProgress(TASK_MONITOR_INS, step) == TASK_MONITOR_RESULT_OK);
    }
    TaskMonitorTick();
    TEST_CHECK(TaskMonitorAllAlive() == 0u);
    TEST_CHECK(watchdog_feed_count == 0u);
    TEST_CHECK(reported_task_health == 0u);
    TEST_CHECK(OutputsAreOff() != 0u);
    TEST_CHECK(TaskMonitorBeginWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_BUSY);
    TEST_CHECK(TaskMonitorBeginWork(TASK_MONITOR_MOTOR) == TASK_MONITOR_RESULT_BUSY);
    TEST_CHECK(TaskMonitorCompleteWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_NOT_RUNNING);

    // 恰好到期限仍接受完成；周期任务随后必须按期限开始下一轮。
    ResetFakes(300u);
    TEST_CHECK(InitConfiguredForTest(core_and_event_configs, 3u) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorSetWaiting(TASK_MONITOR_OPTIONAL_0,
                                     TASK_MONITOR_WAIT_EVENT) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorBeginWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_OK);
    mc02_test_tick = 310u;
    TEST_CHECK(TaskMonitorCompleteWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorGetProgressState(TASK_MONITOR_INS, &core_state) ==
               TASK_MONITOR_RESULT_OK);
    TEST_CHECK(core_state.job_started_ms == 300u);
    TEST_CHECK(core_state.last_completed_ms == 310u);
    TEST_CHECK(core_state.complete_count == 1u);
    TEST_CHECK(core_state.has_completed != 0u);
    mc02_test_tick = 320u;
    TaskMonitorTick();
    TEST_CHECK(TaskMonitorAllAlive() == 1u);
    const uint32_t completed_count_before_query = core_state.complete_count;
    TEST_CHECK(TaskMonitorGetProgressState(TASK_MONITOR_INS, &core_state) ==
               TASK_MONITOR_RESULT_OK);
    TEST_CHECK(core_state.complete_count == completed_count_before_query);
    mc02_test_tick = 321u;
    TaskMonitorTick();
    TEST_CHECK(TaskMonitorAllAlive() == 0u);

    // 辅助事件空闲无期限；事件开始后期限不随进度续期，故障只降级配置依赖。
    ResetFakes(400u);
    TEST_CHECK(InitConfiguredForTest(&event_only_config, 1u) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorSetWaiting(TASK_MONITOR_OPTIONAL_1,
                                     TASK_MONITOR_WAIT_EVENT) == TASK_MONITOR_RESULT_OK);
    mc02_test_tick = 4400u;
    TaskMonitorTick();
    TEST_CHECK(TaskMonitorAllAlive() == 1u);
    TEST_CHECK(watchdog_feed_count == 1u);
    TEST_CHECK(TaskMonitorBeginWork(TASK_MONITOR_OPTIONAL_1) == TASK_MONITOR_RESULT_OK);
    for (uint32_t step = 0u; step < 4u; ++step)
    {
        mc02_test_tick += 3u;
        TEST_CHECK(TaskMonitorReportProgress(TASK_MONITOR_OPTIONAL_1, step + 1u) ==
                   TASK_MONITOR_RESULT_OK);
    }
    TaskMonitorTick();
    TEST_CHECK(TaskMonitorAllAlive() == 1u);
    TEST_CHECK(watchdog_feed_count == 2u);
    TEST_CHECK(degrade_count == 1u);
    TEST_CHECK(degraded_id == TASK_MONITOR_OPTIONAL_1);
    TEST_CHECK(degraded_mask == 0x20u);
    uint32_t degraded = 0u;
    TEST_CHECK(TaskMonitorGetDegradedDependencies(&degraded) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(degraded == 0x20u);
    TaskMonitorProgressState_t auxiliary_state = {0};
    TEST_CHECK(TaskMonitorGetProgressState(TASK_MONITOR_OPTIONAL_1, &auxiliary_state) ==
               TASK_MONITOR_RESULT_OK);
    TEST_CHECK(auxiliary_state.state == TASK_MONITOR_STATE_FAULTED);
    TEST_CHECK(auxiliary_state.fault_reason == TASK_MONITOR_FAULT_WORK_DEADLINE);

    // 无符号时差同时覆盖 tick 回绕；完成迟到一毫秒会立即关断核心输出。
    ResetFakes(UINT32_MAX - 5u);
    TaskMonitorTaskConfig_t wrap_config = core_and_event_configs[0];
    wrap_config.startup_grace_ms = 10u;
    TEST_CHECK(InitConfiguredForTest(&wrap_config, 1u) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorBeginWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_OK);
    mc02_test_tick = 4u;
    TEST_CHECK(TaskMonitorCompleteWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorBeginWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_OK);
    mc02_test_tick = 15u;
    TEST_CHECK(TaskMonitorCompleteWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_BUSY);
    TEST_CHECK(TaskMonitorAllAlive() == 0u);
    TEST_CHECK(reported_task_health == 0u);
    TEST_CHECK(OutputsAreOff() != 0u);

    // 配置到调度器启动之间的耗时不应消耗任务自己的启动宽限。
    ResetFakes(600u);
    const TaskMonitorTaskConfig_t startup_configs[] = {
        {.id = TASK_MONITOR_INS,
         .name = "STARTED_CORE",
         .mode = TASK_MONITOR_MODE_PERIODIC,
         .role = TASK_MONITOR_ROLE_CORE,
         .period_ms = 5u,
         .deadline_ms = 10u,
         .startup_grace_ms = 5u},
        {.id = TASK_MONITOR_MOTOR,
         .name = "LATE_CORE",
         .mode = TASK_MONITOR_MODE_PERIODIC,
         .role = TASK_MONITOR_ROLE_CORE,
         .period_ms = 5u,
         .deadline_ms = 10u,
         .startup_grace_ms = 5u},
    };
    TEST_CHECK(TaskMonitorInitConfigured(startup_configs, 2u) == TASK_MONITOR_RESULT_OK);
    mc02_test_tick += 1000u;
    scheduler_running = 1u;
    TEST_CHECK(TaskMonitorBeginWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorCompleteWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_OK);
    mc02_test_tick += 5u;
    TaskMonitorTick();
    TEST_CHECK(TaskMonitorAllAlive() == 1u);
    mc02_test_tick += 1u;
    TaskMonitorTick();
    TEST_CHECK(TaskMonitorAllAlive() == 0u);
    TEST_CHECK(OutputsAreOff() != 0u);

    // 多次有界等待会产生进度记录，但不能把仍未完成的周期工作续期。
    ResetFakes(500u);
    TaskMonitorTaskConfig_t delay_config = core_and_event_configs[0];
    delay_config.startup_grace_ms = 100u;
    TEST_CHECK(InitConfiguredForTest(&delay_config, 1u) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorBeginWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_OK);
    TaskMonitorDelayMs(TASK_MONITOR_INS, 11u);
    TEST_CHECK(rtos_delay_count == 11u);
    TEST_CHECK(TaskMonitorGetProgressState(TASK_MONITOR_INS, &core_state) ==
               TASK_MONITOR_RESULT_OK);
    TEST_CHECK(core_state.job_started_ms == 500u);
    TEST_CHECK(core_state.progress_count == 11u);
    TaskMonitorTick();
    TEST_CHECK(TaskMonitorAllAlive() == 0u);

    // 监控任务停更时旧快照仍显示健康；恢复额度必须核对当前时刻的任务期限。
    ResetFakes(700u);
    const TaskMonitorTaskConfig_t recovery_health_configs[] = {
        {.id = TASK_MONITOR_INS,
         .name = "INS_HEALTH",
         .mode = TASK_MONITOR_MODE_PERIODIC,
         .role = TASK_MONITOR_ROLE_CORE,
         .period_ms = 5u,
         .deadline_ms = 10u,
         .startup_grace_ms = 100u},
        {.id = TASK_MONITOR_DAEMON,
         .name = "DAEMON_HEALTH",
         .mode = TASK_MONITOR_MODE_PERIODIC,
         .role = TASK_MONITOR_ROLE_CORE,
         .period_ms = 5u,
         .deadline_ms = 10u,
         .startup_grace_ms = 100u},
    };
    TEST_CHECK(InitConfiguredForTest(recovery_health_configs, 2u) ==
               TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorBeginWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorCompleteWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorBeginWork(TASK_MONITOR_DAEMON) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorCompleteWork(TASK_MONITOR_DAEMON) == TASK_MONITOR_RESULT_OK);
    TaskMonitorTick();
    TEST_CHECK(TaskMonitorAllAlive() != 0u);
    mc02_test_tick += 11u;
    TEST_CHECK(TaskMonitorAllAlive() != 0u);
    TEST_CHECK(TaskMonitorAllCoreHealthyNow() == 0u);

    // 协调任务先完成传感器初始化；周期任务的启动宽限从明确放行时开始。
    ResetFakes(900u);
    TEST_CHECK(TaskMonitorInitConfigured(startup_configs, 2u) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorDeferRuntime() == TASK_MONITOR_RESULT_OK); // 调度器启动前声明延迟放行。
    TEST_CHECK(!TaskMonitorRuntimeReleased()); // 调度器尚未启动，业务入口保持关闭。
    scheduler_running = 1u; // 模拟默认任务开始运行，但控制任务尚未创建。
    TEST_CHECK(!TaskMonitorRuntimeReleased()); // 调度器运行不代表启动协调已完成。
    mc02_test_tick += 1000u; // 启动耗时不能消耗控制任务的首次运行宽限。
    TaskMonitorTick(); // 即使误调用监控，也不能因未放行任务超时或喂狗。
    TEST_CHECK(watchdog_feed_count == 0u && TaskMonitorAllAlive() == 0u);
    TEST_CHECK(TaskMonitorBeginWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_NOT_RUNNING);
    TaskMonitorDelayMs(TASK_MONITOR_INS, 2u); // 启动协调中的等待不能冒充 INS 心跳。
    TEST_CHECK(TaskMonitorGetProgressState(TASK_MONITOR_INS, &core_state) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(core_state.started == 0u && core_state.begin_count == 0u && core_state.progress_count == 0u);
    TEST_CHECK(TaskMonitorBeginLongOperation(TASK_MONITOR_INS, TASK_MONITOR_LONG_OPERATION_CALIBRATION));
    TEST_CHECK(TaskMonitorStartupCalibrationSample(1u) == TASK_MONITOR_RESULT_OK); // 第一份样本接受但不足喂狗间隔。
    TEST_CHECK(TaskMonitorStartupCalibrationSample(1u) == TASK_MONITOR_RESULT_BAD_ARGUMENT); // 重复数据不能制造进度。
    TEST_CHECK(watchdog_feed_count == 0u);
    mc02_test_tick += 100u; // 时钟前进且新样本到达时才允许重载。
    TEST_CHECK(TaskMonitorStartupCalibrationSample(2u) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(watchdog_feed_count == 1u);
    TEST_CHECK(TaskMonitorStartupCalibrationSample(3u) == TASK_MONITOR_RESULT_OK); // 相同时间的新样本不再喂狗。
    TEST_CHECK(watchdog_feed_count == 1u);
    mc02_test_ipsr = 1u; // 模拟中断试图借用启动进度。
    TEST_CHECK(TaskMonitorStartupCalibrationSample(4u) == TASK_MONITOR_RESULT_CONTEXT);
    mc02_test_ipsr = 0u;
    TEST_CHECK(TaskMonitorReleaseRuntime() == TASK_MONITOR_RESULT_BUSY); // 标定未结束不得放行。
    mc02_test_tick += 1000u; // 标定时长属于启动阶段，不计入未运行任务的宽限。
    TEST_CHECK(TaskMonitorEndLongOperation(TASK_MONITOR_INS, TASK_MONITOR_LONG_OPERATION_CALIBRATION));
    TEST_CHECK(TaskMonitorStartupCalibrationSample(4u) == TASK_MONITOR_RESULT_NOT_RUNNING); // 标定结束后不可继续喂狗。
    TEST_CHECK(TaskMonitorReleaseRuntime() == TASK_MONITOR_RESULT_OK); // 此时固定所有任务的首次期限。
    TEST_CHECK(TaskMonitorRuntimeReleased()); // 明确放行后业务入口才能继续。
    TEST_CHECK(TaskMonitorReleaseRuntime() == TASK_MONITOR_RESULT_NOT_RUNNING); // 放行操作不可再次重设期限。
    TEST_CHECK(TaskMonitorBeginWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorCompleteWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_OK);
    mc02_test_tick += 5u; TaskMonitorTick(); // 仍在第二个任务的启动宽限内。
    TEST_CHECK(TaskMonitorAllAlive() != 0u);
    mc02_test_tick += 1u; TaskMonitorTick(); // 宽限到期后未启动的核心任务应失效。
    TEST_CHECK(TaskMonitorAllAlive() == 0u && OutputsAreOff() != 0u);

    ResetFakes(UINT32_MAX - 50u); // 启动标定跨毫秒计数回绕时仍按实际间隔判断。
    TEST_CHECK(TaskMonitorInitConfigured(startup_configs, 2u) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorDeferRuntime() == TASK_MONITOR_RESULT_OK);
    scheduler_running = 1u;
    TEST_CHECK(TaskMonitorBeginLongOperation(TASK_MONITOR_INS, TASK_MONITOR_LONG_OPERATION_CALIBRATION));
    mc02_test_tick = 49u; // 无符号差值恰为 100 ms。
    TEST_CHECK(TaskMonitorStartupCalibrationSample(0u) == TASK_MONITOR_RESULT_BAD_ARGUMENT);
    TEST_CHECK(TaskMonitorStartupCalibrationSample(1u) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(watchdog_feed_count == 1u); // 时钟回绕后仍只依据新样本喂狗。
    TEST_CHECK(TaskMonitorEndLongOperation(TASK_MONITOR_INS, TASK_MONITOR_LONG_OPERATION_CALIBRATION));

    ResetFakes(200u); // 申请新窗口时发现旧标定超期，也不能放行新操作。
    TEST_CHECK(TaskMonitorInitConfigured(startup_configs, 2u) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorDeferRuntime() == TASK_MONITOR_RESULT_OK);
    scheduler_running = 1u;
    TEST_CHECK(TaskMonitorBeginLongOperation(TASK_MONITOR_INS, TASK_MONITOR_LONG_OPERATION_CALIBRATION));
    mc02_test_tick += 15000u;
    TEST_CHECK(!TaskMonitorBeginLongOperation(TASK_MONITOR_INS, TASK_MONITOR_LONG_OPERATION_FLASH));
    TEST_CHECK(TaskMonitorStartupCalibrationSample(1u) == TASK_MONITOR_RESULT_BUSY);
    TEST_CHECK(OutputsAreOff() && watchdog_feed_count == 0u); // 样本报告发布已发现的超期故障。

    ResetFakes(100u); // 另起一次启动，检查延迟放行不会放宽标定自身期限。
    TEST_CHECK(TaskMonitorInitConfigured(startup_configs, 2u) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorDeferRuntime() == TASK_MONITOR_RESULT_OK);
    scheduler_running = 1u;
    TEST_CHECK(TaskMonitorBeginLongOperation(TASK_MONITOR_INS, TASK_MONITOR_LONG_OPERATION_CALIBRATION));
    mc02_test_tick += 15000u; // 标定达到不可续期的总时限。
    TEST_CHECK(TaskMonitorStartupCalibrationSample(1u) == TASK_MONITOR_RESULT_BUSY); // 超期样本触发固定期限检查。
    TEST_CHECK(OutputsAreOff() != 0u && watchdog_feed_count == 0u); // 超时关断且不喂狗。
    TEST_CHECK(TaskMonitorReleaseRuntime() == TASK_MONITOR_RESULT_BUSY); // 故障锁存后不能放行。
    TEST_CHECK(!TaskMonitorEndLongOperation(TASK_MONITOR_INS, TASK_MONITOR_LONG_OPERATION_CALIBRATION));

    // 辅助任务在启动期失败后移除监控，核心任务及其期限保持不变。
    ResetFakes(300u);
    TEST_CHECK(TaskMonitorInitConfigured(core_and_event_configs, 3u) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorRemoveDeferredAuxiliary(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_BUSY); // 启动前同样不能移除核心任务。
    TEST_CHECK(TaskMonitorRemoveDeferredAuxiliary(TASK_MONITOR_OPTIONAL_0) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorGetProgressState(TASK_MONITOR_OPTIONAL_0, &auxiliary_state) == TASK_MONITOR_RESULT_BAD_ARGUMENT);
    TEST_CHECK(TaskMonitorInitConfigured(core_and_event_configs, 3u) == TASK_MONITOR_RESULT_OK); // 重建配置，继续检查调度器运行后的情况。
    TEST_CHECK(TaskMonitorDeferRuntime() == TASK_MONITOR_RESULT_OK);
    scheduler_running = 1u;
    TEST_CHECK(TaskMonitorRemoveDeferredAuxiliary(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_BUSY); // 核心监控不得移除。
    mc02_test_ipsr = 1u;
    TEST_CHECK(TaskMonitorRemoveDeferredAuxiliary(TASK_MONITOR_OPTIONAL_0) == TASK_MONITOR_RESULT_CONTEXT);
    mc02_test_ipsr = 0u;
    TEST_CHECK(TaskMonitorRemoveDeferredAuxiliary(TASK_MONITOR_OPTIONAL_0) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorRemoveDeferredAuxiliary(TASK_MONITOR_OPTIONAL_0) == TASK_MONITOR_RESULT_BAD_ARGUMENT);
    TEST_CHECK(TaskMonitorGetProgressState(TASK_MONITOR_OPTIONAL_0, &auxiliary_state) == TASK_MONITOR_RESULT_BAD_ARGUMENT);
    TEST_CHECK(TaskMonitorGetProgressState(TASK_MONITOR_INS, &core_state) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorReleaseRuntime() == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorRemoveDeferredAuxiliary(TASK_MONITOR_MOTOR) == TASK_MONITOR_RESULT_NOT_RUNNING);
    TEST_CHECK(TaskMonitorBeginWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorCompleteWork(TASK_MONITOR_INS) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorBeginWork(TASK_MONITOR_MOTOR) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorCompleteWork(TASK_MONITOR_MOTOR) == TASK_MONITOR_RESULT_OK);
    TaskMonitorTick();
    TEST_CHECK(TaskMonitorAllAlive() && watchdog_feed_count == 1u); // 其他核心任务可正常运行和喂狗。

    ResetFakes(300u); // 已确认的周期故障不等待监控轮询或毫秒期限到达。
    TEST_CHECK(TaskMonitorInitConfigured(core_and_event_configs, 3u) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorDeferRuntime() == TASK_MONITOR_RESULT_OK);
    scheduler_running = 1u;
    TEST_CHECK(TaskMonitorReportTimingFailure(TASK_MONITOR_MOTOR, TASK_MONITOR_FAULT_PERIOD_CLOCK) == TASK_MONITOR_RESULT_NOT_RUNNING);
    TEST_CHECK(!OutputsAreOff()); // 放行前拒绝任务报告，启动协调路径独立处理。
    TEST_CHECK(TaskMonitorReleaseRuntime() == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorReportTimingFailure(TASK_MONITOR_OPTIONAL_0, TASK_MONITOR_FAULT_PERIOD_CLOCK) == TASK_MONITOR_RESULT_BAD_ARGUMENT);
    TEST_CHECK(TaskMonitorReportTimingFailure(TASK_MONITOR_MOTOR, TASK_MONITOR_FAULT_NONE) == TASK_MONITOR_RESULT_BAD_ARGUMENT);
    mc02_test_ipsr = 1u; // 同一请求来自中断时也不能锁存任务故障。
    TEST_CHECK(TaskMonitorReportTimingFailure(TASK_MONITOR_MOTOR, TASK_MONITOR_FAULT_PERIOD_CLOCK) == TASK_MONITOR_RESULT_CONTEXT);
    mc02_test_ipsr = 0u;
    TEST_CHECK(TaskMonitorBeginWork(TASK_MONITOR_MOTOR) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorReportTimingFailure(TASK_MONITOR_MOTOR, TASK_MONITOR_FAULT_PERIOD_CLOCK) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(OutputsAreOff() && !reported_task_health && watchdog_feed_count == 0u); // 同一次调用关断并撤销核心健康。
    TEST_CHECK(TaskMonitorGetProgressState(TASK_MONITOR_MOTOR, &core_state) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(core_state.state == TASK_MONITOR_STATE_FAULTED && !core_state.work_active &&
               core_state.fault_reason == TASK_MONITOR_FAULT_PERIOD_CLOCK && core_state.complete_count == 0u);
    const uint32_t health_before = task_health_calls; // 重复报告既不改原因也不重新执行动作。
    TEST_CHECK(TaskMonitorReportTimingFailure(TASK_MONITOR_MOTOR, TASK_MONITOR_FAULT_WORK_DEADLINE) == TASK_MONITOR_RESULT_BUSY);
    TEST_CHECK(task_health_calls == health_before);
    TEST_CHECK(TaskMonitorGetProgressState(TASK_MONITOR_MOTOR, &core_state) == TASK_MONITOR_RESULT_OK &&
               core_state.fault_reason == TASK_MONITOR_FAULT_PERIOD_CLOCK);
    TaskMonitorTick(); // 即使现在没有任何自然超期，已经锁存的故障也禁止继续喂狗。
    TEST_CHECK(watchdog_feed_count == 0u && TaskMonitorAllAlive() == 0u);

    ResetFakes(300u); // 记录容量按编译配置收紧后，任务编号仍使用原有范围。
    TaskMonitorTaskConfig_t compact[MC02_MONITOR_CONFIGURED_CAPACITY + 1u];
    for (unsigned i = 0u; i < sizeof(compact) / sizeof(compact[0]); ++i)
    {
        compact[i] = startup_configs[0]; // 复用已经通过的核心周期参数。
        compact[i].id = (TaskMonitor_Id_e)i; // 每个测试项使用独立编号。
    }
    compact[MC02_MONITOR_CONFIGURED_CAPACITY - 1u].id = TASK_MONITOR_SHOOTER; // 该编号大于固件记录表的下标范围。
    TEST_CHECK(TaskMonitorInitConfigured(compact, MC02_MONITOR_CONFIGURED_CAPACITY) == TASK_MONITOR_RESULT_OK);
    TEST_CHECK(TaskMonitorInitConfigured(compact, MC02_MONITOR_CONFIGURED_CAPACITY + 1u) == TASK_MONITOR_RESULT_BAD_ARGUMENT);
    TEST_CHECK(TaskMonitorGetProgressState(TASK_MONITOR_SHOOTER, &core_state) == TASK_MONITOR_RESULT_OK); // 超容量重配后保留旧表。

    puts("PASS: configured task progress, fixed deadlines, event idle, and role-specific faults");
    return 0;
}
