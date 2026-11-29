/**
 * @file chassis.c
 * @author NeoZeng neozng1@hnu.edu.cn
 * @brief 接收 robot_cmd 的控制命令，计算轮速目标并读取本地底盘反馈。
 *        旧命令的横向为右，轮组计算和反馈使用前左上坐标。
 *
 * @version 0.1
 * @date 2022-12-04
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "chassis.h"
#include "chassis_motion.h"
#include "platform_analog.h"
#include "platform_sync.h"
#include "robot_def.h"
#include "config.h"
#include "config/build_selection.h"
#include "dji_motor.h"
#if MC02_FEATURE_SUPERCAP
#include "chassis_supercap_legacy.h"
#endif
#include "message_center.h"
#include "topics/robot_topics.h"
#include "referee_task.h"
#include "bsp_log.h"
#include "general_def.h"
#include <math.h>
#ifdef CHASSIS_BOARD
#include "robot_safety.h"
#endif
#include <string.h>

/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体 */
#ifdef CHASSIS_BOARD // 如果是底盘板,使用板载IMU获取底盘转动角速度
#include "ins_task.h"
attitude_t *Chassis_IMU_data;
#endif // CHASSIS_BOARD
#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
static MessagePublisher_t *chassis_pub;              // 用于发布底盘的数据
static MessageSubscriber_t *chassis_sub;             // 用于订阅底盘的控制命令
#endif
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;         // 底盘接收到的控制命令
#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
static Chassis_Upload_Data_s chassis_feedback_data; // 底盘回传的反馈数据
#endif

static const Chassis_Config_s *chassis_config;
static ChassisMotionPrepared_s chassis_motion; // 启动后只读的轮速投影和减速比。
static DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb; // left right forward back
static uint8_t chassis_rollback_failed; // 记录启动时无法撤销的设备资源。
static ChassisVelocityFeedback_t chassis_velocity; // 底盘任务更新，其他任务只读取完整副本。
static uint8_t chassis_velocity_valid; // 时间戳零也可有效，单独记录。
static ChassisOdometryFeedback_t chassis_odometry; // 与速度在同一临界区交付。
static uint8_t chassis_odometry_valid;
static uint32_t chassis_feedback_generations[CHASSIS_WHEEL_COUNT]; // 与发布的估计一同记录各轮是否连续。
static ChassisVelocityEstimator_t velocity_estimator; // 启动时按车型准备，底盘任务只读。
typedef struct {
    uint32_t time_ms; // 轮速的原始接收时刻，允许毫秒回绕。
    uint32_t sequence; // 该轮本次反馈序号，零表示没有样本。
    uint32_t continuity_generation; // 短暂断流恢复后仍保留变化记录。
} ChassisWheelObservation_t;

#if !defined(MC02_CONFIG_GENERATED) || MC02_CHASSIS_IS_OMNI
typedef struct {
    ChassisOdometryFeedback_t anchor; // 上次成功积分的位姿、时刻和段号。
    ChassisTwist_t anchor_twist; // 与上次积分终点对应的速度。
    ChassisWheelObservation_t anchor_wheels[CHASSIS_WHEEL_COUNT]; // 上次积分使用的样本及最近处理的间断代次。
    uint32_t restart_ms; // 新段的每轮采样都必须达到这个时刻。
    uint8_t restart_pending; // 时刻 0 也可以作为重建起点。
    uint8_t anchor_known; // 时间为零也能成为有效样本。
    uint8_t integrating; // 收到无效数据后等待新样本开启新段。
} ChassisOdometryState_t;
static ChassisOdometryState_t odometry_state; // 底盘任务独占，启动阶段负责清理。
#endif

// 调用者已进入临界区，四轮须保持估计时使用的连续区间。
static uint8_t MotionWheelsAreCurrent(const uint32_t generations[CHASSIS_WHEEL_COUNT], uint32_t now_ms)
{
    DJIMotorInstance *const motors[CHASSIS_WHEEL_COUNT] = {motor_lf, motor_rf, motor_lb, motor_rb};
    for (unsigned i = 0u; i < CHASSIS_WHEEL_COUNT; ++i) // 每轮都必须与估计所用的连续区间一致。
        if (!DJIMotorSpeedFeedbackIsContinuous(motors[i], generations[i], now_ms))
            return 0u;
    return 1u;
}

// 在同一个短临界区复查和交付速度、里程计，返回候选轮速是否仍可用。
static uint8_t PublishMotionFeedback(const ChassisVelocityFeedback_t *velocity, const ChassisOdometryFeedback_t *odometry,
                                  const ChassisWheelObservation_t wheels[CHASSIS_WHEEL_COUNT])
{
    PlatformTaskCriticalEnter(); // 计算已完成，派发任务不能在最终检查和复制之间更新反馈。
    if (velocity != NULL)
    {
        const uint32_t now_ms = PlatformTimeNowMs(); // 估速和积分耗时不能延长原始反馈期限。
        uint32_t generations[CHASSIS_WHEEL_COUNT]; // 保存本轮计算对应的四轮连续区间。
        for (unsigned i = 0u; i < CHASSIS_WHEEL_COUNT; ++i)
            generations[i] = wheels[i].continuity_generation; // 即使电机中断后恢复，也会带着新的代次。
        if (now_ms - velocity->source_time_ms > DJI_FEEDBACK_MAX_AGE_MS ||
            !MotionWheelsAreCurrent(generations, now_ms))
        {
            velocity = NULL; // 候选轮速已不可信，撤销旧速度。
            odometry = NULL; // 依赖同一批轮速的里程计也不能交付。
        }
        else
        {
            memcpy(chassis_feedback_generations, generations, sizeof(generations)); // 随结果保存实际通过的四轮区间。
            if (odometry != NULL && now_ms - odometry->source_time_ms > DJI_FEEDBACK_MAX_AGE_MS)
                odometry = NULL; // 保留的旧位姿可能比本轮速度更早到期。
        }
    }
    chassis_velocity = velocity != NULL ? *velocity : (ChassisVelocityFeedback_t){0}; // 无效时一起清除三个分量。
    chassis_velocity_valid = (uint8_t)(velocity != NULL); // 读者不会误用已清除的值。
    chassis_odometry = odometry != NULL ? *odometry : (ChassisOdometryFeedback_t){0}; // 断流时撤销已发布位姿。
    chassis_odometry_valid = (uint8_t)(odometry != NULL); // 单独标记，关闭里程计不影响速度。
    PlatformTaskCriticalExit(); // 读者现在可取得完整副本。
    return (uint8_t)(velocity != NULL); // 只有已发布的有效候选才能推进积分基准。
}

// 底盘尚未运行时调用；保留段号，使重启底盘模块后的新段可以识别。
static void ResetMotionFeedback(void)
{
    velocity_estimator.ready = 0u; // 启动或撤销设备后，旧几何的系数不能再使用。
#if !defined(MC02_CONFIG_GENERATED) || MC02_CHASSIS_IS_OMNI
    odometry_state.anchor_known = 0u; // 初始化前的时间不再用于比较。
    odometry_state.integrating = 0u; // 下一个可信样本从零开始。
    odometry_state.restart_pending = 0u; // 新实例没有上一段的重建要求。
#endif
    PublishMotionFeedback(NULL, NULL, NULL);
}

uint8_t ChassisInitRollbackFailed(void)
{
    return chassis_rollback_failed; // 启动协调任务读取最近一次回退结果。
}
#ifdef CHASSIS_BOARD
static uint8_t chassis_command_rearm_required = 1u;
static uint8_t chassis_rearm_sequence_valid = 0u;
static uint8_t chassis_rearm_tracking = 0u;
static uint8_t chassis_inhibit_generation_valid = 0u;
static uint32_t chassis_rearm_sequence = 0u;
static uint32_t chassis_rearm_after_ms = 0u;
static uint32_t chassis_inhibit_generation = 0u;
#endif
#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
static uint32_t chassis_command_max_age_ms = 0u;
#endif

#if defined(ONE_BOARD)
// 底盘和驱动共用一套来源检查，驱动无需读取业务话题或裁判数据。
static uint8_t ChassisReferenceIsCurrent(DJIChassisReferenceKind_t kind, uint32_t sequence, uint32_t now_ms)
{
    if (kind == DJI_CHASSIS_SOURCE_DIRECTION)
        return MessageSnapshotSourceIsCurrent(ROBOT_TOPIC_GIMBAL_FEEDBACK, sequence, now_ms); // 人工平移依赖原方向。
#if defined(MC02_VISION_PROTOCOL_V2) && MC02_FEATURE_REFEREE
    if (kind == DJI_CHASSIS_SOURCE_REFEREE_POWER)
        return RefereeBufferedPowerIsCurrent(sequence, now_ms); // V2 本体导航依赖两组裁判数据。
#endif
    return 0u; // 未接入的来源不能授权轮组。
}
#endif

uint8_t ChassisInit(void)
{
    ResetMotionFeedback(); // 重新初始化时清除旧轮组估计及位姿。
    chassis_motion.projector.ready = 0u; // 准备失败时不能沿用上次的轮组投影。
    chassis_rollback_failed = 0u; // 本次初始化从无回退故障开始。
    chassis_config = ChassisConfigFeed();
    if (chassis_config == NULL || (chassis_config->wheel_type != OMNI_WHEEL && chassis_config->wheel_type != MECANUM_WHEEL) ||
        !ChassisOdometryGapIsValid(chassis_config->odometry_max_gap_ms,
                                                            chassis_config->wheel_type == OMNI_WHEEL))
        return 0u; // 轮组不支持时不登记设备或退回其他模型。
    const ChassisMotionGeometry_s geometry = {
        .reduction_ratio = chassis_config->chassis_motor_config.output_axis.gear_ratio, // 与电机反馈使用同一减速比。
        .model = chassis_config->wheel_type == OMNI_WHEEL ?
                     CHASSIS_MOTION_MODEL_OMNI : CHASSIS_MOTION_MODEL_MECANUM, // 使用本车型已选轮组。
        .mecanum = chassis_config->mecanum_geometry, // 麦轮半轴距、半轮距、计算中心偏移和轮径，m。
        .omni = chassis_config->omni_geometry, // 各全向轮相对底盘中心的轮位、方向和轮径，m。
    };
    if (!ChassisMotionPrepare(&geometry, &chassis_motion)) return 0u; // 启动时检查完整几何，再登记轮电机。
    if (ChassisMotionPrepareVelocityEstimator(&geometry, &velocity_estimator) != CHASSIS_KINEMATICS_OK)
        return 0u; // 几何退化时在登记话题和轮电机前退出。
    if (!RobotTopicsInit())
        return 0u;
#if defined(ONE_BOARD)
    if (!DJIMotorBindChassisReferenceSource(ChassisReferenceIsCurrent))
        return 0u; // 无法确定轮速依赖的检查函数时不登记电机。
#endif
    DJIMotorInstance *pending[4] = {NULL}; // 申请完成之前不发布轮电机实例。
#if MC02_FEATURE_SUPERCAP
    uint8_t pending_cap = 0u; // 标记本次底盘启动是否取得旧电容实例。
#endif
#ifdef CHASSIS_BOARD
    attitude_t *pending_imu = INS_GetStorage(); // 双板底盘需要预先取得姿态存储。
    if (pending_imu == NULL) return 0u; // 没有存储时不注册设备。
#endif
#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
    MessageTopicDescriptor_t descriptor = {0}; // 在登记端点之前核对命令话题期限。
    if (MessageTopicGetDescriptor(ROBOT_TOPIC_CHASSIS_COMMAND, &descriptor) != MESSAGE_OK ||
        descriptor.max_age_ms == 0u || descriptor.max_age_ms > INT32_MAX)
        return 0u; // 话题期限必须允许用 32 位本机计数比较。
#if defined(ONE_BOARD)
    if (descriptor.source_clock != MESSAGE_CLOCK_LOCAL) return 0u; // 单板截止点只采用同一个本机时钟。
#endif
#endif

#if defined(MC02_CONFIG_GENERATED)
    RefereeStatus_t referee_status = REFEREE_OK;
#else
    RefereeStatus_t referee_status = RefereeInit(PLATFORM_UART_1, NULL);
#if MC02_ENABLE_REFEREE_UI
    // UI只读取车型布局和裁判快照；绑定失败只停用显示，不撤销裁判接收。
    UIStatus_t ui_status = UITaskInit(RefereeUIConfigFeed());
    if (ui_status != UI_OK) BSP_LOG_EVENT_1(EV_APPLICATION_CHASSIS_CHASSIS_C_01, BSP_LOG_FIELD_I32((int)ui_status));
#endif
#endif

    if (referee_status != REFEREE_OK) return 0u; // 旧主机组合的裁判初始化失败时不申请电机。
    Motor_Init_Config_s chassis_motor_config = chassis_config->chassis_motor_config; // 复制公共电机参数。
    chassis_motor_config.output_role = MOTOR_OUTPUT_CHASSIS; // 四个轮电机使用底盘功能许可。
    for (uint8_t i = 0u; i < CHASSIS_WHEEL_COUNT; ++i) // 按左前、右前、左后、右后的固定轮序登记。
    {
        const ChassisWheelMotorConfig_t *wheel = &chassis_config->wheel_motors[i]; // 同一轮的编号和方向一起读取。
        chassis_motor_config.can_init_config.tx_id = wheel->device_id; // 配置的是 DJI 设备编号，由驱动换算帧 ID。
        chassis_motor_config.output_axis.direction = wheel->direction; // 由驱动在目标和反馈两处使用该安装方向。
        pending[i] = DJIMotorInit(&chassis_motor_config); // 暂存本次取得的实例。
        if (pending[i] == NULL) goto rollback; // 任意轮电机失败时撤销此前实例。
    }
#if MC02_FEATURE_SUPERCAP
    pending_cap = ChassisLegacySuperCapInit(); // 普通供电回退未实现前仍需检查旧电容。
    if (!pending_cap) goto rollback; // 电容失败时撤销四台轮电机。
#endif

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
    MessageSubscriber_t *pending_sub = NULL; // 暂存底盘命令订阅句柄。
    MessagePublisher_t *pending_pub = NULL; // 暂存底盘反馈发布句柄。
    if (MessageEndpointPairRegister(ROBOT_TOPIC_CHASSIS_FEEDBACK, ROBOT_TOPIC_CHASSIS_COMMAND,
                                    ROBOT_TOPIC_ENDPOINT_CHASSIS, &pending_pub, &pending_sub) != MESSAGE_OK)
        goto rollback; // 两个话题任一不足时不新增端点。
    chassis_sub = pending_sub; // 成功后发布命令订阅句柄。
    chassis_pub = pending_pub; // 同时发布反馈句柄。
    chassis_command_max_age_ms = descriptor.max_age_ms; // 使用事先检查的命令期限。
#endif
#ifdef CHASSIS_BOARD
    Chassis_IMU_data = pending_imu; // 发布已经确认存在的姿态存储。
#endif
    motor_lf = pending[0]; // 全部成功后发布左前轮。
    motor_rf = pending[1]; // 发布右前轮。
    motor_lb = pending[2]; // 发布左后轮。
    motor_rb = pending[3]; // 发布右后轮。
    return 1u; // 启动计划可接受底盘模块。

rollback:
#if MC02_FEATURE_SUPERCAP
    if (pending_cap && !ChassisLegacySuperCapRollbackStartup())
        chassis_rollback_failed = 1u; // 电容无法撤销时必须升级为整车故障。
#endif
    for (uint8_t i = 4u; i > 0u; --i)
        if (pending[i - 1u] != NULL && !DJIMotorRollbackStartup(pending[i - 1u]))
            chassis_rollback_failed = 1u; // 按申请逆序尽力撤销所有电机。
    return 0u; // 失败时不交付底盘模块。
}

uint8_t ChassisReleaseStartupDevices(void)
{
    ResetMotionFeedback(); // 资源撤销后不能再交付旧轮速或位姿。
    chassis_motion.projector.ready = 0u; // 撤销设备时同步撤销轮组投影。
    uint8_t released = 1u; // 汇总所有设备的撤销结果。
#if MC02_FEATURE_SUPERCAP
    if (!ChassisLegacySuperCapRollbackStartup()) released = 0u; // 旧电容由底盘持有，先撤销它。
#endif
    DJIMotorInstance **motors[] = {&motor_rb, &motor_lb, &motor_rf, &motor_lf}; // 按登记逆序处理四个轮电机。
    for (unsigned index = 0u; index < 4u; ++index) // 只访问本底盘持有的实例。
    {
        if (*motors[index] != NULL && !DJIMotorRollbackStartup(*motors[index])) released = 0u; // 单个失败后仍继续清理。
        *motors[index] = NULL; // 撤销失败也可能已释放软件实例，不再保留旧地址。
    }
    return released; // 底层无法安全清理时禁止启动后续任务。
}

static float chassis_power_scale = 1.0f; // 上一轮功率缩放，停止时恢复为 1。
static uint32_t chassis_power_last_ms; // 上一轮功率采样时刻，0 表示尚未采样。
volatile float chassis_diag_power_w; // 最近一次瞬时功率估计，单位 W。
volatile float chassis_diag_power_avg_100ms_w; // 一阶低通近似的 100 ms 平均功率，单位 W。
volatile float chassis_diag_power_peak_100ms_w; // 本次运行以来平均功率的最大值，单位 W。
volatile float chassis_diag_power_scale; // 最近一次功率缩放系数，1 表示未限幅。

// 用四轮电流反馈的绝对值和与母线电压估算底盘功率；任一路数据不可用时返回负值。
static float ChassisMeasuredPowerW(const ChassisMotionLimits_s *limits)
{
    DJIMotorInstance *const motors[] = {motor_lf, motor_rf, motor_lb, motor_rb};
    float total_current_a = 0.0f;
    for (unsigned index = 0u; index < 4u; ++index)
    {
        DJIMotorSummary_t summary;
        DJIMotorGetSummary(motors[index], &summary);
        if (!summary.online || summary.feedback_sample_count == 0u ||
            !summary.current_filter_valid || !isfinite(summary.current_feedback))
            return -1.0f; // 任一路数据不可用时不把估计值当作有效功率。
        total_current_a += fabsf(summary.current_feedback) / 16384.0f * 20.0f; // C620 原始电流到安培。
    }
    float vbus_v = 0.0f;
    if (!PlatformAdcReadVolts(PLATFORM_ADC_VCC_IN, &vbus_v) || !isfinite(vbus_v) || vbus_v <= 0.0f)
        vbus_v = limits->power.fallback_bus_voltage_v; // ADC 不可用时退回车型声明的电压。
    return vbus_v * total_current_a;
}

// 按功率估计缩放本轮轮速目标；数据无效时让缩放平滑回到 1，由静态限值兜底。
static void ChassisApplyPowerLimit(const ChassisMotionLimits_s *limits, ChassisMotionOutput_s *output,
    uint32_t now_ms)
{
    if (limits == NULL || output == NULL || output->valid == 0u || limits->power.limit_w <= 0.0f)
        return;
    const float measured_power_w = ChassisMeasuredPowerW(limits);
    const float usable_power_w = isfinite(measured_power_w) && measured_power_w > 0.0f
        ? measured_power_w : 0.0f; // 回馈或无效数据按 0 处理，不用负功率抬高限幅。
    const uint32_t previous_ms = chassis_power_last_ms;
    chassis_power_last_ms = now_ms;
    const float dt_s = previous_ms == 0u ? 0.0f : (float)(uint32_t)(now_ms - previous_ms) * 0.001f;
    chassis_power_scale = ChassisPowerLimitScale(&limits->power, usable_power_w,
                                                 chassis_power_scale, dt_s);
    chassis_diag_power_w = usable_power_w; // 诊断只读：瞬时功率估计。
    chassis_diag_power_avg_100ms_w = ChassisPowerAverage(chassis_diag_power_avg_100ms_w,
                                                         usable_power_w, dt_s, 100.0f); // 10 Hz 结算前的平均近似。
    if (chassis_diag_power_avg_100ms_w > chassis_diag_power_peak_100ms_w)
        chassis_diag_power_peak_100ms_w = chassis_diag_power_avg_100ms_w; // 保留本次运行的平均峰值。
    chassis_diag_power_scale = chassis_power_scale;
    for (unsigned index = 0u; index < 4u; ++index)
        output->motor_speed_deg_s[index] *= chassis_power_scale;
    output->wz_deg_s *= chassis_power_scale;
}

void ChassisStopAndClear(void)
{
    PlatformTaskCriticalEnter(); // 防止派发任务在部分轮位停用时读取另一部分旧目标。
    chassis_power_scale = 1.0f; // 停机后下一轮从无缩放开始，避免沿用旧限幅。
    chassis_power_last_ms = 0u;
    chassis_diag_power_w = 0.0f; // 诊断峰值按一次运行复位。
    chassis_diag_power_avg_100ms_w = 0.0f;
    chassis_diag_power_peak_100ms_w = 0.0f;
    chassis_diag_power_scale = 1.0f;
    DJIMotorStop(motor_lf);
    DJIMotorStop(motor_rf);
    DJIMotorStop(motor_lb);
    DJIMotorStop(motor_rb);
    DJIMotorSetRef(motor_lf, 0.0f);
    DJIMotorSetRef(motor_rf, 0.0f);
    DJIMotorSetRef(motor_lb, 0.0f);
    DJIMotorSetRef(motor_rb, 0.0f);
    PlatformTaskCriticalExit(); // 四个轮位均停用并清零后再允许派发。
}

#ifdef CHASSIS_BOARD
static uint8_t ChassisMotorFeedbackIsHealthy(void)
{
    DJIMotorInstance *motors[4] = {motor_lf, motor_rf, motor_lb, motor_rb};
    uint8_t healthy = 1u;
    for (size_t i = 0u; i < sizeof(motors) / sizeof(motors[0]); ++i)
    {
        // 每个电机读取前重新取时，避免遍历期间跨毫秒后沿用较早时刻。
        const uint32_t now_ms = PlatformTimeNowMs();
        Motor_Feedback_Snapshot_s feedback = {0};
        if (DJIMotorGetFeedbackSnapshot(motors[i], now_ms, &feedback) != MOTOR_FEEDBACK_OK ||
            feedback.speed.valid == 0u || feedback.current.valid == 0u)
            healthy = 0u;
    }
    if (healthy != 0u)
        RobotFaultClear(ROBOT_FAULT_MOTOR_OFFLINE);
    else
        RobotFaultReport(ROBOT_FAULT_MOTOR_OFFLINE);
    return healthy;
}
#endif

uint8_t Chassis_GetMotionFeedback(ChassisVelocityFeedback_t *velocity, ChassisOdometryFeedback_t *odometry)
{
    if (velocity == NULL && odometry == NULL) return 0u; // 无需进入临界区。
    PlatformTaskCriticalEnter(); // 取时、检查和复制之间不会切换到底盘或轮速派发任务。
    const uint32_t now_ms = PlatformTimeNowMs(); // 两项以同一时刻各自核对原始期限。
    uint8_t speed_current = velocity != NULL && chassis_velocity_valid &&
        now_ms - chassis_velocity.source_time_ms <= DJI_FEEDBACK_MAX_AGE_MS; // 新轮速不会延长已算出的速度。
    uint8_t pose_current = odometry != NULL && chassis_odometry_valid &&
        now_ms - chassis_odometry.source_time_ms <= DJI_FEEDBACK_MAX_AGE_MS; // 位姿可能比速度早，独立到期。
    if ((speed_current || pose_current) && !MotionWheelsAreCurrent(chassis_feedback_generations, now_ms))
    {
        speed_current = 0u; // 任一轮发生间断时撤销旧速度。
        pose_current = 0u; // 旧位姿也不能跨过同一次间断。
    }
    if (velocity != NULL) *velocity = speed_current ? chassis_velocity : (ChassisVelocityFeedback_t){0};
    if (odometry != NULL) *odometry = pose_current ? chassis_odometry : (ChassisOdometryFeedback_t){0};
    PlatformTaskCriticalExit(); // 对外只交付本轮得到的两份副本。
    return (uint8_t)(speed_current | (pose_current << 1u));
}

uint8_t Chassis_GetVelocityFeedback(ChassisVelocityFeedback_t *output)
{
    return Chassis_GetMotionFeedback(output, NULL);
}

uint8_t Chassis_GetOdometry(ChassisOdometryFeedback_t *output)
{
    return (uint8_t)(Chassis_GetMotionFeedback(NULL, output) >> 1u);
}

// 取四个已经换算到输出轴的轮速；不足四份时整个底盘速度无效。
static uint8_t EstimateChassisVelocity(ChassisVelocityFeedback_t *velocity,
                                       ChassisWheelObservation_t wheels[CHASSIS_WHEEL_COUNT])
{
    if (!velocity_estimator.ready) return 0u; // 尚未准备好时不读取轮电机。
    DJIMotorInstance *const motors[CHASSIS_WHEEL_COUNT] = {motor_lf, motor_rf, motor_lb, motor_rb}; // 与启动准备的电机槽位顺序相同。
    ChassisWheelSpeeds_t speeds;
    for (unsigned i = 0u; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        Motor_Feedback_Snapshot_s feedback = {0};
        if (DJIMotorGetFeedbackSnapshot(motors[i], PlatformTimeNowMs(), &feedback) != MOTOR_FEEDBACK_OK ||
            feedback.speed.valid != 1u || feedback.speed.unit != MOTOR_UNIT_RAD_S ||
            feedback.speed.reference != MOTOR_REFERENCE_OUTPUT_AXIS)
            return 0u; // 未接收、过期或错误单位的轮速均不能用来估算。
        speeds.rad_s[i] = feedback.speed.value; // 直接使用驱动输出轴转速，估速系数已处理模型对应的轮序和方向。
        wheels[i].time_ms = feedback.speed.source_time_ms; // 记录原始接收时间，不以本轮执行时间替代。
        wheels[i].sequence = feedback.speed.sequence; // 每轮单独保留驱动报告的原始反馈身份。
        wheels[i].continuity_generation = feedback.continuity_generation; // 与该轮速度来自同一次复制。
    }
    if (ChassisKinematicsEstimatePrepared(&speeds, &velocity_estimator, &velocity->twist) != CHASSIS_KINEMATICS_OK)
        return 0u; // 只使用启动时的有效系数，轮速数值异常时整组结果作废。
    const uint32_t now = PlatformTimeNowMs(); // 计算后检查最早轮速是否依然有效。
    uint32_t oldest_age = 0u;
    for (unsigned i = 0u; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        const uint32_t age = now - wheels[i].time_ms; // 无符号差值处理本机毫秒回绕。
        if (age > DJI_FEEDBACK_MAX_AGE_MS) return 0u; // 错误的未来时间也无法通过。
        if (age > oldest_age) oldest_age = age; // 选择剩余有效时间最短的样本。
    }
    velocity->source_time_ms = now - oldest_age; // 保留这个样本的原始时刻。
    return 1u;
}

#if !defined(MC02_CONFIG_GENERATED) || MC02_CHASSIS_IS_OMNI
// 在私有副本中尝试积分；计算期间不占用发布临界区。
static const ChassisOdometryFeedback_t *UpdateOdometry(ChassisOdometryState_t *state, const ChassisVelocityFeedback_t *velocity,
    const ChassisWheelObservation_t wheels[CHASSIS_WHEEL_COUNT])
{
    if (velocity == NULL || chassis_config->odometry_max_gap_ms == 0u)
    {
        state->integrating = 0u; // 丢失任一轮后不能用旧位姿续算。
        return NULL; // 关闭里程计也不能交付位姿。
    }
    const uint32_t now = PlatformTimeNowMs(); // 计算期间跨越期限时，以当前时间为准。
    if (now - velocity->source_time_ms > DJI_FEEDBACK_MAX_AGE_MS)
    {
        state->integrating = 0u; // 本轮速度在积分前已经到期。
        return NULL;
    }
    const uint8_t anchor_recent = state->anchor_known &&
        now - state->anchor.source_time_ms <= DJI_FEEDBACK_MAX_AGE_MS; // 来源失效后只允许重新起算。
    uint8_t all_new = 1u; // 只有四轮都离开上次积分使用的样本，才推进位姿。
    for (unsigned i = 0u; i < CHASSIS_WHEEL_COUNT; ++i)
    {
        ChassisWheelObservation_t *anchor_wheel = &state->anchor_wheels[i]; // 各轮独立比较，不能用其他轮的刷新抵消本轮断流。
        if (state->anchor_known && wheels[i].continuity_generation != anchor_wheel->continuity_generation)
        {
            anchor_wheel->continuity_generation = wheels[i].continuity_generation; // 同一断流只记录一次，先保留上次积分的时刻和序号。
            if (!state->restart_pending || wheels[i].time_ms - state->restart_ms <= INT32_MAX)
                state->restart_ms = wheels[i].time_ms; // 多轮断流时使用较晚的恢复样本时刻。
            state->restart_pending = 1u; // 先等四轮原始时刻都达到重建时刻。
            state->integrating = 0u; // 旧位姿立即失效，不能跨过断流继续积分。
        }
        const uint32_t sequence_step = wheels[i].sequence - anchor_wheel->sequence; // 允许非零序号跨回绕。
        const uint32_t time_step = wheels[i].time_ms - anchor_wheel->time_ms; // 同一毫秒可以收到多帧。
        if (wheels[i].sequence == 0u || (anchor_recent && (sequence_step > INT32_MAX || time_step > INT32_MAX)))
        {
            state->integrating = 0u; // 任一轮缺少身份或近期样本倒退时中断当前段。
            return NULL;
        }
        if (state->anchor_known && sequence_step == 0u)
            all_new = 0u; // 另外几轮更新也不能让该轮的旧反馈再次参与积分。
    }
    if (state->restart_pending && velocity->source_time_ms - state->restart_ms > INT32_MAX)
        return NULL; // 最早的轮速仍来自恢复前，先交付速度，继续等待新段。
    const uint32_t elapsed_ms = velocity->source_time_ms - state->anchor.source_time_ms; // 无符号差同时适用于时间回绕。
    if (!all_new || (anchor_recent && elapsed_ms == 0u))
    {
        if (!anchor_recent) state->integrating = 0u; // 未等齐新反馈前也不能延长旧位姿期限。
        return state->integrating ? &state->anchor : NULL; // 样本未齐或毫秒时间未前进，保留原积分基准。
    }

    if (!state->integrating || !anchor_recent || elapsed_ms > chassis_config->odometry_max_gap_ms)
    {
        state->anchor.pose = (ChassisLocalPose_t){0}; // 当前样本成为新的起点和初始朝向。
        ++state->anchor.segment; // 读者据此识别两份位姿是否共享原点。
    }
    else if (ChassisKinematicsIntegrate(&state->anchor.pose, &state->anchor_twist,
                                       &velocity->twist, (float)elapsed_ms * 0.001f) != CHASSIS_KINEMATICS_OK)
    {
        state->integrating = 0u; // 位姿计算失败，下一份新样本重新起算。
        return NULL;
    }

    state->anchor.source_time_ms = velocity->source_time_ms; // 不用任务执行时间延长有效期。
    state->anchor_twist = velocity->twist; // 作为下一段区间中较早一端的速度。
    memcpy(state->anchor_wheels, wheels, sizeof(state->anchor_wheels)); // 四轮身份与这次积分一起推进。
    state->restart_pending = 0u; // 四轮都通过时才能结束等待。
    state->anchor_known = 1u; // 只有可信的新样本可以更新比较基准。
    state->integrating = 1u; // 当前段已有可发布位姿。
    return &state->anchor;
}
#endif

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
// 轮速计算完成后再核对消息；若已有不同命令，下一轮才用它重新计算。
static uint8_t ChassisCommandIsSameAndFresh(const MessageFreshness_t *used, uint32_t now_ms)
{
    MessageFreshness_t latest = {0}; // 复制当前命令时一并取得序号和来源时间。
    return MessageReadSnapshot(chassis_sub, &chassis_cmd_recv, sizeof(chassis_cmd_recv),
                               now_ms, &latest) == MESSAGE_OK &&
        latest.sequence == used->sequence && latest.source_time_ms == used->source_time_ms;
}
#endif

#if defined(ONE_BOARD)
// 仅对刚复核过的本地消息取截止点，减法得出的剩余时间不会跨过半个计数范围。
static uint32_t ChassisCommandDeadline(const MessageFreshness_t *command, uint32_t now_ms)
{
    if (command->source_max_age_ms == 0u)
        return command->source_time_ms + chassis_command_max_age_ms; // 旧本地消息从原始来源时刻起算话题期限。
    const uint32_t source_remaining = command->source_max_age_ms - (now_ms - command->source_time_ms); // 来源允许的剩余时间。
    const uint32_t topic_remaining = chassis_command_max_age_ms - (now_ms - command->published_time_ms); // 本次写入话题的剩余时间。
    return now_ms + (source_remaining < topic_remaining ? source_remaining : topic_remaining); // 交付更早的截止点。
}
#endif

/* 机器人底盘控制核心任务 */
void ChassisTask()
{
    // 读取时一起检查话题和来源期限，失败后清零旧命令。
    uint8_t command_fresh = 0u;
    MessageFreshness_t command_freshness = {0};
#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
    command_fresh = (uint8_t)(MessageReadSnapshot(chassis_sub, &chassis_cmd_recv,
        sizeof(chassis_cmd_recv), PlatformTimeNowMs(), &command_freshness) == MESSAGE_OK);
#endif
    if (!command_fresh)
        memset(&chassis_cmd_recv, 0, sizeof(chassis_cmd_recv));

#ifdef CHASSIS_BOARD
    const uint8_t command_requests_motion = (uint8_t)(command_fresh != 0u &&
        chassis_cmd_recv.chassis_mode != CHASSIS_ZERO_FORCE);
    const uint8_t motor_feedback_healthy = ChassisMotorFeedbackIsHealthy();
    RobotSafetyUpdate();
    RobotSafetySnapshot_t safety_snapshot = {0};
    const uint8_t safety_snapshot_valid = RobotSafetyGetSnapshot(&safety_snapshot);
    if (safety_snapshot_valid == 0u)
    {
        chassis_command_rearm_required = 1u;
        chassis_rearm_tracking = 0u;
        chassis_rearm_sequence_valid = 0u;
    }
    else if (chassis_inhibit_generation_valid == 0u ||
             safety_snapshot.chassis_inhibit_generation != chassis_inhibit_generation)
    {
        chassis_inhibit_generation = safety_snapshot.chassis_inhibit_generation;
        chassis_inhibit_generation_valid = 1u;
        chassis_command_rearm_required = 1u;
        chassis_rearm_tracking = 0u;
        chassis_rearm_sequence_valid = 0u;
    }
    const uint8_t local_ready = (uint8_t)(safety_snapshot_valid != 0u &&
        RobotSafetyIsChassisLocalReady() != 0u && motor_feedback_healthy != 0u);
    if (local_ready == 0u || command_requests_motion == 0u)
    {
        chassis_command_rearm_required = 1u;
        chassis_rearm_tracking = 0u;
        chassis_rearm_sequence_valid = 0u;
    }
    else if (chassis_command_rearm_required != 0u)
    {
        if (chassis_rearm_tracking == 0u)
        {
            // 记录本地恢复时刻和当时已接收的序号，旧分片晚到也不能取得新许可。
            chassis_rearm_after_ms = PlatformTimeNowMs();
            chassis_rearm_sequence_valid = (uint8_t)(command_fresh != 0u &&
                                                       command_freshness.valid != 0u);
            if (chassis_rearm_sequence_valid != 0u)
                chassis_rearm_sequence = command_freshness.sequence;
            chassis_rearm_tracking = 1u;
        }
        else if (command_fresh != 0u && command_freshness.valid != 0u &&
                 (chassis_rearm_sequence_valid == 0u ||
                  command_freshness.sequence != chassis_rearm_sequence) &&
                 // 映射后的来源时刻晚于本地恢复点，拒绝恢复前发出、之后才拼完的命令。
                 (int32_t)(command_freshness.source_time_ms - chassis_rearm_after_ms) > 0)
        {
            chassis_command_rearm_required = 0u;
            chassis_rearm_tracking = 0u;
        }
    }
    const uint8_t remote_permit_requested = (uint8_t)(command_requests_motion != 0u &&
        local_ready != 0u && chassis_command_rearm_required == 0u &&
        command_freshness.valid != 0u);
    uint8_t remote_permit = 0u;
    if (remote_permit_requested != 0u)
    {
        remote_permit = RobotSafetyTryGrantRemoteChassisPermit(
            safety_snapshot.chassis_inhibit_generation,
            command_freshness.source_time_ms, chassis_command_max_age_ms, PlatformTimeNowMs());
        if (remote_permit == 0u)
        {
            chassis_command_rearm_required = 1u;
            chassis_rearm_tracking = 0u;
            chassis_rearm_sequence_valid = 0u;
        }
    }
    else
        RobotSafetyRevokeRemoteChassisPermit();
    RobotSafetyUpdate();
    uint8_t local_permit = (uint8_t)(RobotSafetyIsReadyAt(PlatformTimeNowMs()) != 0u &&
                                     local_ready != 0u);
#endif

    ChassisMotionMode_e motion_mode = CHASSIS_MOTION_MODE_INVALID;
    // 只将支持的模式交给运动计算；停机或未知模式都保持无效，随后停止四轮。
    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_NO_FOLLOW:
        motion_mode = CHASSIS_MOTION_MODE_NO_FOLLOW;
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW:
        motion_mode = CHASSIS_MOTION_MODE_FOLLOW;
        break;
    case CHASSIS_ROTATE:
        motion_mode = CHASSIS_MOTION_MODE_ROTATE;
        break;
    default:
        break;
    }

    const ChassisMotionInput_s motion_input = {
        .vx_mm_s = chassis_cmd_recv.vx,
        .vy_mm_s = chassis_cmd_recv.vy,
        .requested_wz_deg_s = chassis_cmd_recv.wz,
        .offset_angle_deg = chassis_cmd_recv.offset_angle,
        .mode = motion_mode,
    };
    ChassisMotionOutput_s motion_output;
    uint8_t command_allowed = command_fresh != 0u &&
#ifdef CHASSIS_BOARD
                                    local_permit != 0u &&
#endif
                                    chassis_cmd_recv.chassis_mode != CHASSIS_ZERO_FORCE &&
                                    ChassisMotionCalculatePrepared(&motion_input, &chassis_motion,
                                        &chassis_config->motion_limits, &motion_output);
#if defined(ONE_BOARD)
    uint32_t command_deadline_ms = 0u; // 只有复核通过才用于提交，截止点为零也合法。
    const uint32_t power_generation = chassis_cmd_recv.local_power_generation; // 本体导航使用的裁判供电区间。
    const uint32_t direction_sequence = chassis_cmd_recv.local_direction_sequence; // 人工相对方向使用的反馈序号。
    const uint32_t source_sequence = power_generation != 0u ? power_generation : direction_sequence; // 当前命令至多依赖一种外部来源。
    const DJIChassisReferenceKind_t source_kind = power_generation != 0u
        ? DJI_CHASSIS_SOURCE_REFEREE_POWER : DJI_CHASSIS_SOURCE_DIRECTION; // 相同数字也要按类型分别检查。
    if (power_generation != 0u && direction_sequence != 0u)
        command_allowed = 0u; // 当前协议没有同时携带两种来源的命令，不能遗漏其中一种检查。
    const uint8_t commit_locked = command_allowed; // 保留是否进入保护，后续检查失败也必须退出。
    if (commit_locked) PlatformTaskCriticalEnter(); // 复核命令并一次交付全部轮位，派发任务不能看到新旧混合的参考。
    if (command_allowed != 0u)
    {
        const uint32_t checked_at_ms = PlatformTimeNowMs(); // 到期检查和剩余时间使用同一时刻。
        command_allowed = ChassisCommandIsSameAndFresh(&command_freshness, checked_at_ms); // 拒绝计算期间失效或替换的旧命令。
        if (command_allowed && source_sequence != 0u && !ChassisReferenceIsCurrent(source_kind, source_sequence, checked_at_ms))
            command_allowed = 0u; // 新反馈若属于撤销后的区间，也不能恢复旧命令。
        if (command_allowed != 0u)
            command_deadline_ms = ChassisCommandDeadline(&command_freshness, checked_at_ms); // 保留已复核命令的原始截止点。
    }
#elif defined(CHASSIS_BOARD)
    if (command_allowed != 0u)
    {
        if (!ChassisCommandIsSameAndFresh(&command_freshness, PlatformTimeNowMs()) || RobotSafetyIsReadyAt(PlatformTimeNowMs()) == 0u ||
            ChassisMotorFeedbackIsHealthy() == 0u)
        {
            command_allowed = 0u;
            local_permit = 0u;
            RobotSafetyRevokeRemoteChassisPermit();
            RobotSafetyUpdate();
        }
    }
    if (command_allowed == 0u && local_permit != 0u)
    {
        chassis_command_rearm_required = 1u;
        chassis_rearm_tracking = 0u;
        chassis_rearm_sequence_valid = 0u;
        RobotSafetyRevokeRemoteChassisPermit();
        RobotSafetyUpdate();
    }
    if (command_allowed == 0u)
    {
        chassis_command_rearm_required = 1u;
    }
#endif
    if (!command_allowed)
    {
        // 配置、模式或数值不允许计算时，同时停机和清掉参考值，避免重新使能后使用旧速度。
        ChassisStopAndClear();
    }
    else
    {
        ChassisApplyPowerLimit(&chassis_config->motion_limits, &motion_output, PlatformTimeNowMs()); // 功率超限时同比缩小四轮目标。
        const float rotor_to_output = ChassisMotionRotorToOutputScale(&chassis_motion); // 用估速共用的方向约定将电机轴 deg/s 换成输出轴 rad/s。
#if defined(ONE_BOARD)
        // 每台轮电机都用命令原有的代际；任何一台未获许可时清除四轮目标。
        const uint32_t generation = chassis_cmd_recv.safety_generation;
        uint8_t (*const submit)(DJIMotorInstance *, float, uint32_t, uint32_t, uint32_t) = power_generation != 0u
            ? DJIMotorSetChassisRefUntilWithPower : DJIMotorSetChassisRefUntilWithSource; // 为整组目标保留统一的来源类型。
        const uint8_t lf_ok = submit(motor_lf, motion_output.motor_speed_deg_s[0] * rotor_to_output,
            generation, command_deadline_ms, source_sequence); // 左前保留命令原期限和来源。
        const uint8_t rf_ok = submit(motor_rf, motion_output.motor_speed_deg_s[1] * rotor_to_output,
            generation, command_deadline_ms, source_sequence); // 右前沿用同一截止点和来源。
        const uint8_t lb_ok = submit(motor_lb, motion_output.motor_speed_deg_s[2] * rotor_to_output,
            generation, command_deadline_ms, source_sequence); // 左后沿用同一截止点和来源。
        const uint8_t rb_ok = submit(motor_rb, motion_output.motor_speed_deg_s[3] * rotor_to_output,
            generation, command_deadline_ms, source_sequence); // 右后沿用同一截止点和来源。
        if (!(lf_ok && rf_ok && lb_ok && rb_ok))
        {
            ChassisStopAndClear(); // 任一参考被拒绝时撤销全部轮组参考。
            command_allowed = 0u; // 继续发布反馈，但不重新使能轮组。
        }
#else
        DJIMotorSetRef(motor_lf, motion_output.motor_speed_deg_s[0] * rotor_to_output);
        DJIMotorSetRef(motor_rf, motion_output.motor_speed_deg_s[1] * rotor_to_output);
        DJIMotorSetRef(motor_lb, motion_output.motor_speed_deg_s[2] * rotor_to_output);
        DJIMotorSetRef(motor_rb, motion_output.motor_speed_deg_s[3] * rotor_to_output);
#endif
        if (command_allowed)
        {
            DJIMotorEnable(motor_lf);
            DJIMotorEnable(motor_rf);
            DJIMotorEnable(motor_lb);
            DJIMotorEnable(motor_rb);
            chassis_cmd_recv.wz = motion_output.wz_deg_s;
        }
    }
#if defined(ONE_BOARD)
    if (commit_locked) PlatformTaskCriticalExit(); // 全部轮位已提交或撤销，派发现在可以读取完整状态。
#endif

    // 速度估计独立于命令许可，停机滑行期间也能读取有效轮速。
    ChassisVelocityFeedback_t velocity;
    ChassisWheelObservation_t wheels[CHASSIS_WHEEL_COUNT]; // 保留原始时刻，供速度期限和可选里程计使用。
    const ChassisVelocityFeedback_t *feedback = EstimateChassisVelocity(&velocity, wheels) ? &velocity : NULL; // 任一轮失效时撤销速度。
#if !defined(MC02_CONFIG_GENERATED) || MC02_CHASSIS_IS_OMNI
    ChassisOdometryState_t candidate = odometry_state; // 复制上次已采纳的积分基准。
    const ChassisOdometryFeedback_t *pose = UpdateOdometry(&candidate, feedback, wheels); // 在临界区外计算候选位姿。
    if (PublishMotionFeedback(feedback, pose, wheels))
        odometry_state = candidate; // 轮速仍可信，采纳候选状态，其他任务只读已发布的副本。
    else
        odometry_state.integrating = 0u; // 不消耗这批样本和段号，后续按已确认的轮速间断重建。
#else
    PublishMotionFeedback(feedback, NULL, wheels); // 当前麦轮车型只交付速度。
#endif

    // // 获取裁判系统数据   建议将裁判系统与底盘分离，所以此处数据应使用消息中心发送
    // // 我方颜色id小于7是红色,大于7是蓝色,注意这里发送的是对方的颜色, 0:blue , 1:red
    // // 当前只做了17mm热量的数据获取,后续根据robot_def中的宏切换双枪管和英雄42mm的情况

    // 推送反馈消息
#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
    (void)MessagePublishNow(chassis_pub, &chassis_feedback_data);
#endif
}

void Chassis_GetMotorSummary(Chassis_Motor_Summary_t *summary)
{
    if (summary == NULL)
        return;

    *summary = (Chassis_Motor_Summary_t){0};

    DJIMotorGetSummary(motor_lf, &summary->lf);
    DJIMotorGetSummary(motor_rf, &summary->rf);
    DJIMotorGetSummary(motor_lb, &summary->lb);
    DJIMotorGetSummary(motor_rb, &summary->rb);
}
