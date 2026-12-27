/** @file pre_scheduler.c
 * @brief 先恢复锁定信息，再逐项检查任务周期、资源和监控启动条件。
 */
#include "pre_scheduler.h"
#include "robot_monitor_plan.h"
#include "vehicle_selection.h"
#include "bsp_reset_recovery.h"
#include "robot_safety.h"
#include "init_diagnostic.h"
#include <stddef.h>

uint8_t RobotPrepareMonitoring(const Robot_Config_s *robot_config)
{
    if (robot_config == NULL)
        return 0u;

    BSP_ResetRecoveryState_t recovery_state = {0};
    const uint8_t recovery_state_valid = BSP_ResetRecoveryGetState(&recovery_state);
    if (recovery_state_valid == 0u || recovery_state.locked_out != 0u)
        RobotFaultReport(ROBOT_FAULT_RESET_LOCKOUT);
    if (recovery_state_valid != 0u && recovery_state.manual_estop_latched != 0u)
        EstopRequest(ESTOP_REASON_MANUAL);
#if defined(MC02_CONFIG_GENERATED)
    const RobotModulePlan_t *task_modules = RobotBuildGetPlan(); // 监控和启动检查使用相同模块选择。
#else
    const RobotModulePlan_t *task_modules = NULL; // 旧配置保留默认启用组合。
#endif
#if MC02_TASK_MOTOR_SPLIT
    if (RobotPrepareMotorTaskPeriods(&robot_config->motor_periods) != PLATFORM_PERIODIC_READY)
    {
        InitDiagnosticReportFailure(INIT_STAGE_BSP, INIT_MODULE_TASKS,
                                    INIT_FAILURE_TASK_TIMING, INIT_RESOURCE_TASK_MOTOR);
        return 0u; // 两个周期缺失或不可表示时，不启动硬件设备。
    }
#endif
#if MC02_TASK_FIXED_REGULAR_PERIODS
    static const uint16_t task_resources[ROBOT_PERIODIC_COUNT] = {
        [ROBOT_PERIODIC_DIAGNOSTIC] = INIT_RESOURCE_TASK_ROBOT, // 整车诊断。
        [ROBOT_PERIODIC_INS] = INIT_RESOURCE_TASK_INS, // 姿态采样。
        [ROBOT_PERIODIC_COMM] = INIT_RESOURCE_TASK_MOTOR, // 通信派发沿用任务资源编号。
        [ROBOT_PERIODIC_DAEMON] = INIT_RESOURCE_TASK_DAEMON, // 设备维护和监控。
#if MC02_BENCH_TIM5_DIAGNOSTICS
        [ROBOT_PERIODIC_TIM5_PROBE] = INIT_RESOURCE_TASK_TIM5_PROBE, // 专用定时自测。
#endif
    };
    RobotPeriodicTask_t failed_period; // 预检失败时取得具体任务。
    const PlatformPeriodicResult_t timing_status = RobotValidateTaskPeriods(task_modules, &failed_period);
    if (timing_status != PLATFORM_PERIODIC_READY) // 时基或硬件通道不满足要求时不启动任务。
    {
        const InitDiagnosticReason_e reason = timing_status == PLATFORM_PERIODIC_RESOURCE
            ? INIT_FAILURE_RESOURCE : INIT_FAILURE_TASK_TIMING; // 区分资源不可用与时间配置无效。
        InitDiagnosticReportFailure(INIT_STAGE_BSP, INIT_MODULE_TASKS, reason, task_resources[failed_period]);
        return 0u; // 沿用现有启动失能路径。
    }
#endif
    RobotControlTimingFailure_t control_failure; // 保留联合预检返回的具体失败任务。
    if (RobotConfigureTaskMonitor(task_modules, robot_config->control_tasks, &control_failure) != TASK_MONITOR_RESULT_OK)
    {
#if MC02_TASK_CONTROL
        static const uint16_t control_resources[ROBOT_CONTROL_TASK_COUNT] = {
            [ROBOT_CONTROL_TASK_CHASSIS] = INIT_RESOURCE_TASK_CHASSIS, // 底盘独立任务。
            [ROBOT_CONTROL_TASK_GIMBAL] = INIT_RESOURCE_TASK_GIMBAL, // 云台独立任务。
            [ROBOT_CONTROL_TASK_SHOOTER] = INIT_RESOURCE_TASK_SHOOTER, // 发射模块独立任务。
        };
        if ((unsigned)control_failure.task < ROBOT_CONTROL_TASK_COUNT)
        {
            const InitDiagnosticReason_e reason = control_failure.reason == PLATFORM_PERIODIC_RESOURCE
                ? INIT_FAILURE_RESOURCE : INIT_FAILURE_TASK_TIMING; // 区分定时器通道不足与周期或预算无效。
            InitDiagnosticReportFailure(INIT_STAGE_BSP, INIT_MODULE_TASKS,
                                        reason, control_resources[control_failure.task]);
            return 0u; // 不通过时不进入设备初始化。
        }
#endif
        InitDiagnosticReportFailure(INIT_STAGE_BSP, INIT_MODULE_TASKS,
                                    INIT_FAILURE_DEPENDENCY, 0u);
        return 0u;
    }
    if (TaskMonitorDeferRuntime() != TASK_MONITOR_RESULT_OK)
    {
        InitDiagnosticReportFailure(INIT_STAGE_BSP, INIT_MODULE_TASKS,
                                    INIT_FAILURE_DEPENDENCY, 0u); // 无法推迟监控时禁止启动。
        return 0u; // 不让周期任务在设备准备前运行。
    }
    return 1u;
}
