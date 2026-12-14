/** @file gimbal.c
* @brief 接收云台目标，设置 yaw、小 yaw、pitch 的电机参考和反馈来源，并回传姿态及 yaw 单圈角度。
* @note 三轴构型要求配置的 pitch 上下限可用；两轴构型的限位迁移留到后续切片。
*/
#include "gimbal.h"
#include "gimbal_smc.h"
#include "robot_def.h"
#include "config.h"
#include "dji_motor.h"
#include "dmmotor.h"
#include "gimbal_pitch.h"
#include "gimbal_follow.h"
#include "ins_task.h"
#include "message_center.h"
#include "platform_can.h"
#include "topics/robot_topics.h"
#include "general_def.h"
#include "platform_sync.h"
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
#include "chassis_feedback.h"
#include "../../modules/safety/robot_safety.h"
#endif
#include <math.h>
#include <string.h>

#define GIMBAL_INS_MAX_AGE_MS 5u // 云台外环和应用反馈共用现有 IMU 期限，单位 ms。
#define GIMBAL_PITCH_LIMIT_DEG 90.0f // pitch 限位只能落在该行程内，单位度。
#define GIMBAL_STARTUP_PITCH_SPEED_DPS 40.0f // 回中位目标的最高速度，单位度/秒。
#define GIMBAL_STARTUP_PITCH_ACCEL_DPS2 80.0f // 起步和接近中位时逐步改变目标速度，单位度/秒²。
#define GIMBAL_STARTUP_CENTER_TOLERANCE_DEG 1.0f // 实际角度进入此范围后才响应控制目标。
#define GIMBAL_STARTUP_PITCH_MEASURE_TOLERANCE_DEG 1.0f // 下止点读数略低于回中目标下限时，只允许向上恢复。
#define GIMBAL_VISION_BIG_START_DEG 8.0f // 非空视觉目标偏离大yaw超过8°即开始追中，降低小yaw独自承担的角差。
#define GIMBAL_VISION_BIG_STOP_DEG 4.0f // 比启动门限小4°，避免目标轻微跳动时大yaw频繁启停。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
#define GIMBAL_BIG_REBASE_STABLE_MS 100u // 停止后连续低速反馈保持此时长，才重建大 yaw 多圈零点。
#define GIMBAL_BIG_REBASE_MAX_SPEED_RAD_S 0.2f // 仍在转动的电机不能改变位置零点。
#endif
static DJIMotorInstance *yaw_motor, *mini_yaw_motor;
static DJIMotorInstance *pitch_motor; // 两轴构型沿用 DJI 角度环。
static DMMotorInstance *dm_pitch_motor; // 三轴构型的达妙 pitch 只接受力矩。
static const Gimbal_Config_s *gimbal_config;

typedef enum
{
    GIMBAL_SOURCE_YAW_POSITION = 0,
    GIMBAL_SOURCE_YAW_SPEED,
    GIMBAL_SOURCE_PITCH_POSITION,
    GIMBAL_SOURCE_PITCH_SPEED,
} GimbalSourceField_e;

typedef struct
{
    GimbalSourceField_e field;
} GimbalSourceContext_s;

static const GimbalSourceContext_s yaw_position_context = {GIMBAL_SOURCE_YAW_POSITION};
static const GimbalSourceContext_s yaw_speed_context = {GIMBAL_SOURCE_YAW_SPEED};
static const GimbalSourceContext_s pitch_position_context = {GIMBAL_SOURCE_PITCH_POSITION};
static const GimbalSourceContext_s pitch_speed_context = {GIMBAL_SOURCE_PITCH_SPEED};

#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
// 从四轮实测速度估计取得底盘转速；不能用期望的180度每秒代替实际速度。
static Motor_Feedback_Status_e ReadChassisYawCompensation(const void *context,Motor_Signal_Snapshot_s *out)
{
    const Gimbal_Config_s *g=(const Gimbal_Config_s*)context;
    ChassisVelocityFeedback_t chassis={0};
    if (!g || !out) return MOTOR_FEEDBACK_BAD_ARGUMENT;
    if (!Chassis_GetVelocityFeedback(&chassis) || !isfinite(chassis.twist.wz_rad_s)) return MOTOR_FEEDBACK_NOT_READY;
    const uint32_t sequence=chassis.source_time_ms+1u; // 信号接口保留0为没有样本，回绕时使用1。
    *out=(Motor_Signal_Snapshot_s){.value=-g->big_yaw_sign*chassis.twist.wz_rad_s,
        .unit=MOTOR_UNIT_RAD_S,.reference=MOTOR_REFERENCE_OUTPUT_AXIS,.source_time_ms=chassis.source_time_ms,
        .sequence=sequence ? sequence : 1u,.valid=1u}; // 保持原始轮速期限，IMU更新不为其续期。
    return MOTOR_FEEDBACK_OK;
}
#endif

static Motor_Feedback_Status_e ReadGimbalSignal(const void *context,
                                                Motor_Signal_Snapshot_s *snapshot)
{
    if (context == NULL || snapshot == NULL)
        return MOTOR_FEEDBACK_BAD_ARGUMENT;

    INS_Control_Snapshot_s ins;
    if (INSGetControlSnapshot(&ins) == 0u || ins.sequence == 0u)
        return MOTOR_FEEDBACK_NOT_READY;

    const GimbalSourceContext_s *source = (const GimbalSourceContext_s *)context;
    Motor_Signal_Snapshot_s candidate = {
        .reference = MOTOR_REFERENCE_EXTERNAL,
        .source_time_ms = ins.timestamp_ms,
        .sequence = ins.sequence,
        .valid = ins.valid,
    };
    switch (source->field)
    {
    case GIMBAL_SOURCE_YAW_POSITION:
        candidate.value = ins.yaw_total_rad;
        candidate.unit = MOTOR_UNIT_RAD;
        break;
    case GIMBAL_SOURCE_YAW_SPEED:
        candidate.value = ins.gyro_rad_s[Z];
        candidate.unit = MOTOR_UNIT_RAD_S;
        break;
    case GIMBAL_SOURCE_PITCH_POSITION:
        candidate.value = ins.pitch_rad;
        candidate.unit = MOTOR_UNIT_RAD;
        break;
    case GIMBAL_SOURCE_PITCH_SPEED:
        candidate.value = ins.gyro_rad_s[X];
        candidate.unit = MOTOR_UNIT_RAD_S;
        break;
    default:
        return MOTOR_FEEDBACK_BAD_CONFIG;
    }
    *snapshot = candidate;
    return MOTOR_FEEDBACK_OK;
}

static MessagePublisher_t *gimbal_pub;             // 云台应用消息发布者(云台反馈给cmd)
static MessageSubscriber_t *gimbal_sub;            // cmd控制消息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息
static uint8_t gimbal_rollback_failed; // 记录启动资源无法撤销的故障。
static uint8_t startup_started,startup_complete;
static float startup_pitch_deg;
static float startup_speed_dps;
static uint32_t startup_last_ms;
volatile float gimbal_startup_pitch_target_diag; // DAP 可只读核对斜坡目标，单位物理度。
volatile uint8_t gimbal_startup_complete_diag;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
// DAP 慢采样会漏掉几十毫秒的停机；这里仅在上一拍确实跟踪过时记一次原因。
volatile GimbalStopTrace_s gimbal_stop_trace[GIMBAL_STOP_TRACE_CAPACITY];
volatile uint32_t gimbal_stop_trace_head;
static uint8_t gimbal_tracking_active;
static Gimbal_Ctrl_Cmd_s gimbal_last_tracking_cmd;
static void TraceGimbalStop(uint32_t reason)
{
    if (!gimbal_tracking_active) return; // 连续失能期间只记第一次，不挤掉真正的切换。
    gimbal_tracking_active=0u;
    const uint32_t now_ms=PlatformTimeNowMs();
    INS_Control_Snapshot_s ins={0};
    const uint8_t have_ins=(uint8_t)(INSGetControlSnapshot(&ins) && ins.valid && ins.sequence!=0u);
    DMMotorMeasure_t dm={0};
    const uint8_t have_dm=(uint8_t)(dm_pitch_motor != NULL &&
        DMMotorGetMeasure(dm_pitch_motor,&dm)==DMMOTOR_STATUS_OK && dm.update_ms!=0u);
    RobotSafetySnapshot_t safety={0};
    const uint8_t have_safety=RobotSafetyGetSnapshot(&safety);
    const uint32_t slot=gimbal_stop_trace_head%GIMBAL_STOP_TRACE_CAPACITY;
    gimbal_stop_trace[slot].ms=now_ms;
    gimbal_stop_trace[slot].reason=reason;
    gimbal_stop_trace[slot].current_generation=gimbal_cmd_recv.safety_generation;
    gimbal_stop_trace[slot].last_generation=gimbal_last_tracking_cmd.safety_generation;
    gimbal_stop_trace[slot].safety_generation=have_safety ? safety.control_generation : 0u;
    gimbal_stop_trace[slot].flags=(uint32_t)gimbal_last_tracking_cmd.gimbal_mode |
        ((uint32_t)gimbal_last_tracking_cmd.vision_tracking<<8) |
        ((uint32_t)startup_complete<<16) | ((uint32_t)have_ins<<24) |
        ((uint32_t)have_safety<<25) | ((uint32_t)have_dm<<26);
    gimbal_stop_trace[slot].imu_age_ms=have_ins ? now_ms-ins.timestamp_ms : UINT32_MAX;
    gimbal_stop_trace[slot].dm_age_ms=have_dm ? now_ms-dm.update_ms : UINT32_MAX;
    gimbal_stop_trace[slot].last_pitch_deg=gimbal_last_tracking_cmd.pitch;
    gimbal_stop_trace[slot].measured_pitch_deg=have_ins ? ins.pitch_rad*RAD_2_DEGREE : NAN;
    ++gimbal_stop_trace_head; // 最后更新序号，DAP 只读取序号之前的完整槽位。
}
#define GIMBAL_TRACE_STOP(reason) TraceGimbalStop(reason)
#else
#define GIMBAL_TRACE_STOP(reason) ((void)0)
#endif

/* 判断当前配置是否为三轴构型：大 yaw、小 yaw、pitch。 */
static uint8_t GimbalHasThreeAxes(void)
{
    return (uint8_t)(gimbal_config != NULL && gimbal_config->gimbal_type == MINI_GIMBAL);
}

/* 检查 pitch 限位能否作为钳位边界；三轴构型还要确认小 yaw 偏置可换算。 */
static uint8_t GimbalLimitsUsable(const Gimbal_Measure_s *offset)
{
    if (offset == NULL)
        return 0u; // 没有偏置与限位组时无法钳位。
    const float min_deg = offset->pitch_min_angle; // 下限，单位度。
    const float max_deg = offset->pitch_max_angle; // 上限，单位度。
    if (!isfinite(min_deg) || !isfinite(max_deg) || !(min_deg < max_deg) ||
        min_deg < -GIMBAL_PITCH_LIMIT_DEG || max_deg > GIMBAL_PITCH_LIMIT_DEG)
        return 0u; // 倒置、超出行程或非有限值都不能当边界。
    // 小yaw软件范围必须位于可表达的相对转角内。
    return (uint8_t)(isfinite(offset->mini_yaw_offset) &&
        isfinite(gimbal_config->mini_yaw_min_deg) && isfinite(gimbal_config->mini_yaw_max_deg) &&
        gimbal_config->mini_yaw_min_deg < gimbal_config->mini_yaw_max_deg &&
        gimbal_config->mini_yaw_min_deg >= -90.0f && gimbal_config->mini_yaw_max_deg <= 90.0f);
}

/* 停止一台已登记的电机并清零参考；未登记时什么也不做。 */
static void StopAxis(DJIMotorInstance *motor)
{
    if (motor == NULL)
        return; // 两轴构型没有小 yaw 实例。
    DJIMotorStop(motor); // 停止标记让对应发送槽位清零。
    DJIMotorSetRef(motor, 0.0f); // 普通参考也清零，重新使能时不会沿用旧目标。
}

/* 停止 pitch：先清应用层闭环，再让 DM 停止采用旧力矩。 */
static void StopPitch(void)
{
    GimbalPitchStop();
    if (dm_pitch_motor != NULL)
        (void)DMMotorDisable(dm_pitch_motor); // 人工失能及启动停止明确请求电调退出使能。
}

/* 双 yaw 追中状态；停止时一并复位。 */
static GimbalFollowState_t gimbal_follow_state;
static float big_yaw_target_deg;
static uint8_t big_yaw_target_valid;
static uint32_t big_yaw_last_ms;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
static uint8_t big_yaw_rebase_waiting;
static uint32_t big_yaw_rebase_since_ms;
#endif
static GimbalSmcState_t mini_smc_state;
static GimbalSmcState_t big_smc_state;
static uint32_t big_smc_feedback_generation;
static uint8_t big_smc_feedback_known;
static uint32_t mini_smc_feedback_generation; // 反馈间断后不沿用旧目标导数。
static uint8_t mini_smc_feedback_known;
// 只用于已选择滑模的小yaw；输出为GM6020原始驱动值，drive_gain不是实测惯量。
static const GimbalSmcConfig_t mini_smc_config = {
    .lambda=10.0f, .reach_gain=10.0f, .switch_accel=4.0f, .boundary_rate=0.25f,
    .drive_gain=100.0f, .angle_deadband_rad=0.25f*DEGREE_2_RAD,
    .target_rate_max=3.0f, .target_accel_max=30.0f, .rate_filter_s=0.008f,
    .output_slew_raw_s=100000.0f, .output_max=6000.0f, .max_dt_ms=20u};


/* 停止并清零当前构型的全部电机。 */
static void StopAllAxes(void)
{
    StopAxis(yaw_motor);
    StopAxis(mini_yaw_motor);
    GimbalSmcReset(&mini_smc_state);
    GimbalSmcReset(&big_smc_state);
    big_smc_feedback_known = 0u;
    mini_smc_feedback_known = 0u; // 停止后从下一份新反馈建立滑模历史。
    StopAxis(pitch_motor);
    StopPitch();
    gimbal_follow_state.active = 0u;
    big_yaw_target_valid = 0u;
    big_yaw_last_ms = 0u;
    startup_started=startup_complete=0u; // 任一失能边沿后，下一次必须重新抬升。
    startup_speed_dps=0.0f;
    startup_last_ms=0u;
    gimbal_startup_complete_diag=0u;
}

#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
/* 大 yaw 失去多圈位置后，只在整组轴已停止且新反馈持续低速时重建局部零点。 */
static void RebaseStoppedBigYaw(uint32_t now_ms)
{
    if (!GimbalHasThreeAxes() || yaw_motor == NULL) return;
    Motor_Feedback_Snapshot_s feedback={0};
    if (DJIMotorGetFeedbackSnapshot(yaw_motor,now_ms,&feedback)!=MOTOR_FEEDBACK_OK ||
        feedback.position.valid || !feedback.speed.valid || !feedback.current.valid ||
        !isfinite(feedback.speed.value) ||
        fabsf(feedback.speed.value)>GIMBAL_BIG_REBASE_MAX_SPEED_RAD_S)
    {
        big_yaw_rebase_waiting=0u; // 位置已恢复、反馈断流或仍在转动时重新计时。
        return;
    }
    if (!big_yaw_rebase_waiting)
    {
        big_yaw_rebase_waiting=1u;
        big_yaw_rebase_since_ms=now_ms; // 第一份有效低速样本只开始计时。
        return;
    }
    if ((uint32_t)(now_ms-big_yaw_rebase_since_ms)<GIMBAL_BIG_REBASE_STABLE_MS) return;
    big_yaw_rebase_waiting=0u; // 重建失败也要重新累计稳定时间，不能逐拍反复置零。
    (void)DJIMotorRebaseReference(yaw_motor,now_ms); // 驱动内再次核对编码器新鲜度，并撤销旧反馈代次。
}
#endif

/* 把编码器原始角换到以中心为 0 的相对角，范围 [-180, 180]。 */
static float WrapRelativeDeg(float angle_deg, float center_deg)
{
    float relative = angle_deg - center_deg;
    while (relative > 180.0f) relative -= 360.0f;
    while (relative < -180.0f) relative += 360.0f;
    return relative;
}

/* 计算三轴构型的大 yaw、小 yaw 参考；反馈不可用时返回 0。 */
static uint8_t ComputeThreeAxisYawRefs(float *big_ref_rad, float *mini_ref_rad, uint32_t now_ms)
{
    INS_Control_Snapshot_s ins;
    float mini_deg = 0.0f;
    uint32_t mini_ms = 0u;
    Motor_Feedback_Snapshot_s big_feedback;
    Motor_Feedback_Snapshot_s mini_feedback;
    if (DJIMotorGetFeedbackSnapshot(yaw_motor, now_ms, &big_feedback) != MOTOR_FEEDBACK_OK ||
        !big_feedback.position.valid || big_feedback.position.unit != MOTOR_UNIT_RAD ||
        big_feedback.position.reference != MOTOR_REFERENCE_OUTPUT_AXIS ||
        !isfinite(big_feedback.position.value) ||
        (uint32_t)(now_ms - big_feedback.position.source_time_ms) > DJI_FEEDBACK_MAX_AGE_MS ||
        (gimbal_config->big_yaw_sign != 1 && gimbal_config->big_yaw_sign != -1) ||
        !INSGetControlSnapshot(&ins) || ins.sequence == 0u || !ins.valid ||
        DJIMotorGetFeedbackSnapshot(mini_yaw_motor, now_ms, &mini_feedback) != MOTOR_FEEDBACK_OK ||
        !DJIMotorGetSingleTurnAngle(mini_yaw_motor, &mini_deg, &mini_ms) ||
        (uint32_t)(now_ms - ins.timestamp_ms) > GIMBAL_INS_MAX_AGE_MS ||
        (uint32_t)(now_ms - mini_ms) > DJI_FEEDBACK_MAX_AGE_MS ||
        (gimbal_config->mini_yaw_sign != 1 && gimbal_config->mini_yaw_sign != -1))
        return 0u;

    float mini_position_rad = mini_feedback.position.value; // 位置PID仍使用原连续编码器位置。
    if (gimbal_config->mini_yaw_smc_enabled)
    {
        const Motor_Output_Axis_Config_s *axis = &gimbal_config->mini_yaw_motor_config.output_axis;
        mini_position_rad = (float)axis->direction * WrapRelativeDeg(mini_deg, gimbal_config->mini_yaw_center_deg) *
            DEGREE_2_RAD / axis->gear_ratio; // 小yaw有±90度机械边界；相对中心的单圈角在行程内连续，不依赖补圈历史。
    }
    else if (!mini_feedback.position.valid || mini_feedback.position.unit != MOTOR_UNIT_RAD ||
             mini_feedback.position.reference != MOTOR_REFERENCE_OUTPUT_AXIS ||
             (uint32_t)(now_ms-mini_feedback.position.source_time_ms)>DJI_FEEDBACK_MAX_AGE_MS)
        return 0u; // 内部位置PID不能用失去圈数的位置。
    if (!isfinite(mini_position_rad)) return 0u; // 非有限角度或非法轴换算仍立即停止。

    const float small_rel = gimbal_config->mini_yaw_sign *
        WrapRelativeDeg(mini_deg, gimbal_config->mini_yaw_center_deg);
    const float total_deg = ins.yaw_total_rad * RAD_2_DEGREE * gimbal_config->yaw_sign;
    if (!isfinite(total_deg)) return 0u; // IMU 连续角无效时不计算两只 yaw 的电机参考。
    const float big_meas = total_deg - small_rel;
    // ROI 把视觉 yaw 限在 ±180°，而 IMU 连续角可以超过一圈；视觉目标取离当前角最近的等价圈。
    const float command_deg = gimbal_cmd_recv.vision_tracking ?
        total_deg + remainderf(gimbal_cmd_recv.yaw - total_deg, 360.0f) : gimbal_cmd_recv.yaw;
    if (!isfinite(command_deg)) return 0u; // 换算后仍须是有限角度，不能把异常值交给大、小 yaw。
    if (!big_yaw_target_valid)
    {
        big_yaw_target_deg = big_meas; // 使能时从当前大 yaw 起算，避免跳变。
        big_yaw_target_valid = 1u;
        big_yaw_last_ms = now_ms;
    }
    const float dt_s = (float)(uint32_t)(now_ms - big_yaw_last_ms) * 0.001f;
    big_yaw_last_ms = now_ms;
    const float start_deg=gimbal_cmd_recv.vision_tracking ? GIMBAL_VISION_BIG_START_DEG :
        gimbal_config->big_follow_start_deg;
    const float stop_deg=gimbal_cmd_recv.vision_tracking ? GIMBAL_VISION_BIG_STOP_DEG :
        gimbal_config->big_follow_stop_deg;
    big_yaw_target_deg = GimbalFollowBigStep(&gimbal_follow_state, big_yaw_target_deg, command_deg,
        dt_s, gimbal_config->big_follow_max_dps, start_deg, stop_deg); // 只提前让大yaw分担，不提高转速或电机增益。
    const float small_cmd = GimbalFollowSmallTarget(command_deg, big_meas,
        gimbal_config->mini_yaw_min_deg, gimbal_config->mini_yaw_max_deg);
    // 世界系跟随误差换到编码器坐标，参考与MOTOR_FEED使用同一机械零点。
    *big_ref_rad = big_feedback.position.value + gimbal_config->big_yaw_sign *
        (big_yaw_target_deg - big_meas) * DEGREE_2_RAD;
    // 目标和测量使用同一编码器坐标；有界滑模坐标跨原始360度仍连续。
    *mini_ref_rad = mini_position_rad + gimbal_config->mini_yaw_sign *
        (small_cmd - small_rel) * DEGREE_2_RAD;
    if (gimbal_config->big_yaw_smc_enabled)
    {
        if (!big_feedback.current.valid || !big_feedback.speed.valid ||
            big_feedback.speed.unit != MOTOR_UNIT_RAD_S ||
            big_feedback.speed.reference != MOTOR_REFERENCE_OUTPUT_AXIS ||
            (uint32_t)(now_ms-big_feedback.speed.source_time_ms)>DJI_FEEDBACK_MAX_AGE_MS)
            return 0u; // 大 yaw 滑模只用同轴且新鲜的编码器角速度与电流反馈。
        if (!big_smc_feedback_known || big_smc_feedback_generation!=big_feedback.continuity_generation)
            GimbalSmcReset(&big_smc_state); // CAN 间断后先重新计时，旧速度与目标导数不再沿用。
        big_smc_feedback_generation=big_feedback.continuity_generation;
        big_smc_feedback_known=1u;
        if (!GimbalSmcUpdate(&big_smc_state,&gimbal_config->big_yaw_smc,*big_ref_rad,
                big_feedback.position.value,big_feedback.speed.value,now_ms,big_ref_rad))
            return 0u; // 原始驱动值仅在反馈与数值都有效时下发。
    }
    if (gimbal_config->mini_yaw_smc_enabled)
    {
        if (!mini_feedback.current.valid || !mini_feedback.speed.valid || mini_feedback.speed.unit != MOTOR_UNIT_RAD_S ||
            mini_feedback.speed.reference != MOTOR_REFERENCE_OUTPUT_AXIS ||
            (uint32_t)(now_ms-mini_feedback.speed.source_time_ms) > DJI_FEEDBACK_MAX_AGE_MS)
            return 0u; // 滑模的角度和速度必须同一输出轴且均新鲜。
        if (!mini_smc_feedback_known || mini_smc_feedback_generation != mini_feedback.continuity_generation)
            GimbalSmcReset(&mini_smc_state); // 新反馈区间先重新计时，不把缺样前后的目标差当作速度。
        mini_smc_feedback_generation = mini_feedback.continuity_generation;
        mini_smc_feedback_known = 1u;
        if (!GimbalSmcUpdate(&mini_smc_state,&mini_smc_config,*mini_ref_rad,
                mini_position_rad,mini_feedback.speed.value,now_ms,mini_ref_rad))
            return 0u; // 非法反馈或间隔会使上层立即停止整组轴。
    }
    return 1u;
}

/* 三轴构型按配置的 pitch 上下限钳位；两轴构型保持原样。 */
static float ClampPitchDeg(float pitch_deg)
{
    if (!GimbalHasThreeAxes())
        return pitch_deg; // 两轴构型的限位迁移不在本切片范围。
    const float min_deg = gimbal_config->gimbal_offset.pitch_min_angle; // 下限，单位度。
    const float max_deg = gimbal_config->gimbal_offset.pitch_max_angle; // 上限，单位度。
    if (pitch_deg < min_deg)
        return min_deg; // 低于下限时只送到下限。
    if (pitch_deg > max_deg)
        return max_deg; // 高于上限时只送到上限。
    return pitch_deg;
}

/* 用同一帧 IMU 姿态驱动 pitch；姿态过期、未使能或目标非法时停止。 */
static uint8_t DrivePitch(uint32_t now_ms)
{
    INS_Control_Snapshot_s ins;
    if (dm_pitch_motor == NULL || !gimbal_config->pitch_control.torque_limit ||
        !gimbal_config->directions_confirmed ||
        (gimbal_config->pitch_sign != 1 && gimbal_config->pitch_sign != -1) ||
        !INSGetControlSnapshot(&ins) || ins.sequence == 0u || !ins.valid ||
        (uint32_t)(now_ms - ins.timestamp_ms) > GIMBAL_INS_MAX_AGE_MS)
    {
        GIMBAL_TRACE_STOP(7u); // IMU 姿态或配置失效，记录这次 pitch 停机。
        StopPitch();
        return 0u;
    }
    const float pitch_meas = gimbal_config->pitch_sign * ins.pitch_rad; // 换算成物理抬头为正。
    const float rate_meas = gimbal_config->pitch_sign * ins.gyro_rad_s[X];
    (void)DMMotorEnable(dm_pitch_motor); // 首次使能用于取得反馈；反馈未到时只发送零力矩。
    DMMotorMeasure_t dm_measure;
    if (DMMotorGetMeasure(dm_pitch_motor, &dm_measure) != DMMOTOR_STATUS_OK ||
        dm_measure.update_ms == 0u ||
        (uint32_t)(now_ms - dm_measure.update_ms) > gimbal_config->pitch_control.feedback_max_age_ms)
    {
        GIMBAL_TRACE_STOP(8u); // DM 反馈暂时过期；本分支只清力矩，不请求电调失能。
        GimbalPitchStop(); // DM 反馈断流时清除闭环状态，IMU 有效也不能继续出力。
        (void)DMMotorSetRef(dm_pitch_motor, 0.0f); // 保留协议轮询，等待新的电调反馈。
        return 0u;
    }
    if (startup_started && !startup_complete)
    {
        if (!GimbalPitchSetRecoveryTargetDeg(startup_pitch_deg))
        {GIMBAL_TRACE_STOP(7u);StopPitch();return 0u;} // 限位外不送力矩。
    }
    else GimbalPitchSetTargetDeg(ClampPitchDeg(gimbal_config->pitch_sign * gimbal_cmd_recv.pitch)); // 普通目标仍守软件限位。
    GimbalPitchSetEnabled(1u);
    const float torque = GimbalPitchUpdate(pitch_meas, rate_meas, ins.timestamp_ms, now_ms);
    (void)DMMotorSetRef(dm_pitch_motor, torque); // 手推实测 DM 正位置对应抬头；物理力矩同向，不再随 IMU 反转。
    return 1u;
}

/* 首次使能从当前物理角起步，按加减速目标回中位；实际到中位前锁住 yaw 和外部目标。 */
static uint8_t PrepareStartupAim(uint32_t now_ms)
{
    if (!GimbalHasThreeAxes() || startup_complete) return 1u;
    INS_Control_Snapshot_s ins={0};
    if (!INSGetControlSnapshot(&ins) || !ins.valid || ins.sequence==0u ||
        now_ms-ins.timestamp_ms>GIMBAL_INS_MAX_AGE_MS ||
        (gimbal_config->pitch_sign!=1 && gimbal_config->pitch_sign!=-1)) return 0u;
    const float measured=gimbal_config->pitch_sign*ins.pitch_rad*RAD_2_DEGREE;
    const float lower=gimbal_config->gimbal_offset.pitch_min_angle-GIMBAL_PITCH_RECOVERY_MARGIN_DEG;
    const float upper=gimbal_config->gimbal_offset.pitch_max_angle;
    if (!isfinite(measured) || measured<lower-GIMBAL_STARTUP_PITCH_MEASURE_TOLERANCE_DEG ||
        measured>upper) return 0u; // 读数再低 1° 才拒绝，仍不从明显越界处盲抬。
    if (!startup_started)
    {
        startup_pitch_deg=fmaxf(measured,lower); // 读数略低于 -40° 时目标从 -40° 起步，不再向下要力。
        startup_speed_dps=0.0f; // 每次使能都从零目标速度起步，不沿用上一次的运动速度。
        startup_last_ms=now_ms;
        startup_started=1u;
    }
    const uint32_t elapsed=now_ms-startup_last_ms;
    if (elapsed>20u) return 0u; // 调度中断过久时重新等待使能，不能补走大步。
    startup_last_ms=now_ms;
    const float dt_s=(float)elapsed*0.001f; // MCU 毫秒间隔换成秒，供速度和距离计算。
    const float remaining=fabsf(startup_pitch_deg); // 距离中位还有多少物理角度。
    const float brake_speed=fminf(GIMBAL_STARTUP_PITCH_SPEED_DPS,
        sqrtf(2.0f*GIMBAL_STARTUP_PITCH_ACCEL_DPS2*remaining)); // 剩余角度决定从现在开始制动的目标速度。
    const float speed_change=GIMBAL_STARTUP_PITCH_ACCEL_DPS2*dt_s; // 本拍目标速度最多改变多少。
    const float next_speed=startup_speed_dps<brake_speed ?
        fminf(brake_speed,startup_speed_dps+speed_change) :
        fmaxf(brake_speed,startup_speed_dps-speed_change); // 加速与减速都逐拍进行，不瞬间跳到制动速度。
    const float step=fminf(remaining,0.5f*(startup_speed_dps+next_speed)*dt_s); // 用前后速度的均值减少单拍跳变。
    startup_pitch_deg+=copysignf(step,-startup_pitch_deg); // 朝 0° 走，最后一拍不越过中位。
    startup_speed_dps=remaining<=step ? 0.0f : next_speed; // 到达 0° 后清掉速度，供下次使能重新起步。
    gimbal_startup_pitch_target_diag=startup_pitch_deg;
    if (fabsf(startup_pitch_deg)<=0.001f && fabsf(measured)<=GIMBAL_STARTUP_CENTER_TOLERANCE_DEG)
    {
        startup_complete=1u;
        gimbal_startup_complete_diag=1u;
        return 1u; // 从下一行起，本次已可响应最新遥控或视觉目标。
    }
    gimbal_cmd_recv.yaw=gimbal_config->yaw_sign*ins.yaw_total_rad*RAD_2_DEGREE;
    gimbal_cmd_recv.pitch=gimbal_config->pitch_sign*startup_pitch_deg;
    return 1u;
}

/* GYRO 与 FREE 目前都按外部姿态跟踪：使能 yaw 并下发本次目标，pitch 走 DM 闭环。 */
static void DriveTrackingAxes(void)
{
    if (!isfinite(gimbal_cmd_recv.yaw) || !isfinite(gimbal_cmd_recv.pitch))
    {
        GIMBAL_TRACE_STOP(3u); // 非有限目标来自命令话题。
        StopAllAxes(); // 非有限目标不能进入控制环，直接停止。
        return;
    }
    DJIMotorEnable(yaw_motor); // 使能之后才接受参考。
    if (mini_yaw_motor != NULL)
        DJIMotorEnable(mini_yaw_motor); // 小 yaw 与另外两轴一起使能。
    const uint32_t now_ms = PlatformTimeNowMs();
    if (!PrepareStartupAim(now_ms))
    {GIMBAL_TRACE_STOP(4u);StopAllAxes();return;} // IMU 或起始角不可用时保持失能。
    float yaw_ref = 0.0f;
    float mini_ref = 0.0f;
    float pitch_ref = 0.0f;
    if (GimbalHasThreeAxes())
    {
        if (!ComputeThreeAxisYawRefs(&yaw_ref, &mini_ref, now_ms))
        {
            GIMBAL_TRACE_STOP(5u); // 三轴姿态或小 yaw 反馈未通过。
            StopAllAxes(); // IMU 或小 yaw 反馈不可用时整组停止。
            return;
        }
        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, MOTOR_FEED); // 大 yaw 用自身编码器。
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, MOTOR_FEED);
        DJIMotorChangeFeed(mini_yaw_motor, ANGLE_LOOP, MOTOR_FEED); // 小 yaw 用自己的编码器。
        DJIMotorChangeFeed(mini_yaw_motor, SPEED_LOOP, MOTOR_FEED);
    }
    else
    {
        DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED); // 两轴构型沿用外部 IMU。
        DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        if (pitch_motor != NULL)
        {
            DJIMotorEnable(pitch_motor);
            DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
            DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
        }
        yaw_ref = gimbal_cmd_recv.yaw * DEGREE_2_RAD;
        pitch_ref = ClampPitchDeg(gimbal_cmd_recv.pitch) * DEGREE_2_RAD;
    }
#if defined(ONE_BOARD)
    const uint8_t yaw_ok = DJIMotorSetRefForGeneration(yaw_motor, yaw_ref, gimbal_cmd_recv.safety_generation);
    const uint8_t pitch_ok = pitch_motor == NULL ? 1u
        : DJIMotorSetRefForGeneration(pitch_motor, pitch_ref, gimbal_cmd_recv.safety_generation);
    const uint8_t mini_ok = mini_yaw_motor == NULL ? 1u
        : DJIMotorSetRefForGeneration(mini_yaw_motor, mini_ref, gimbal_cmd_recv.safety_generation);
    if (!yaw_ok || !pitch_ok || !mini_ok)
    {
        GIMBAL_TRACE_STOP(6u); // 电机参考因许可、代际或反馈被拒绝。
        StopAllAxes(); // 任一轴未获许可时整组停止，避免只执行部分目标。
        return;
    }
#else
    DJIMotorSetRef(yaw_motor, yaw_ref);
    if (pitch_motor != NULL)
        DJIMotorSetRef(pitch_motor, pitch_ref);
    if (mini_yaw_motor != NULL)
        DJIMotorSetRef(mini_yaw_motor, mini_ref);
#endif
    if (GimbalHasThreeAxes() && !DrivePitch(now_ms)) return; // pitch 反馈未准备好时不标成正常跟踪。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
    gimbal_last_tracking_cmd=gimbal_cmd_recv;
    gimbal_tracking_active=1u; // 下一次停机才有可以对照的上一拍目标。
#endif
}

uint8_t GimbalInitRollbackFailed(void)
{
    return gimbal_rollback_failed; // 启动协调任务读取最近一次回退结果。
}

uint8_t GimbalInit(void)
{
    gimbal_rollback_failed = 0u; // 每次初始化从无回退故障开始。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
    big_yaw_rebase_waiting=0u;
    big_yaw_rebase_since_ms=0u;
#endif
    if (!RobotTopicsInit())
        return 0u;
    gimbal_config = GimbalConfigFeed();
    if (gimbal_config == NULL || gimbal_config->mini_yaw_smc_enabled > 1u ||
        gimbal_config->big_yaw_smc_enabled > 1u ||
        (gimbal_config->big_yaw_smc_enabled && !GimbalSmcConfigValid(&gimbal_config->big_yaw_smc)))
        return 0u;
    const uint8_t three_axes = (uint8_t)(gimbal_config->gimbal_type == MINI_GIMBAL); // 大 yaw、小 yaw、pitch。
    if (gimbal_config->gimbal_type != SINGLE_GIMBAL && !three_axes)
        return 0u; // 双云台等其他构型尚未接入。
    if (!three_axes && gimbal_config->big_yaw_smc_enabled)
        return 0u; // 两轴构型仍使用原外部 IMU 角度环。
    if (three_axes && !GimbalLimitsUsable(&gimbal_config->gimbal_offset))
        return 0u; // 限位或偏置不能用于换算时不登记电机。
    if (INS_GetStorage() == NULL) return 0u; // 先确认 INS 提供姿态存储，实际读数等采样完成。
    Motor_Init_Config_s yaw_config = gimbal_config->yaw_motor_config;
    Motor_Init_Config_s mini_config = gimbal_config->mini_yaw_motor_config;
    Motor_Init_Config_s pitch_config = gimbal_config->pitch_motor_config;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
    if (three_axes && !gimbal_config->big_yaw_smc_enabled)
    {
        yaw_config.controller_param_init_config.speed_feedforward=(Motor_Signal_Source_s){ReadChassisYawCompensation,gimbal_config,
            DJI_FEEDBACK_MAX_AGE_MS,MOTOR_UNIT_RAD_S,MOTOR_REFERENCE_OUTPUT_AXIS}; // 与编码器速度环使用同一输出轴单位。
        yaw_config.controller_setting_init_config.feedforward_flag|=SPEED_FEEDFORWARD;
    }
#endif
    yaw_config.output_role = MOTOR_OUTPUT_GIMBAL; // 大 yaw 使用云台功能许可。
    mini_config.output_role = MOTOR_OUTPUT_GIMBAL; // 小 yaw 同样使用云台许可。
    if (gimbal_config->big_yaw_smc_enabled)
    {
        yaw_config.controller_setting_init_config.outer_loop_type=OPEN_LOOP;
        yaw_config.controller_setting_init_config.close_loop_type=OPEN_LOOP;
        yaw_config.controller_setting_init_config.feedforward_flag=FEEDFORWARD_NONE;
        yaw_config.controller_param_init_config.speed_feedforward=(Motor_Signal_Source_s){0};
        // 应用层已给原始驱动值，驱动不能再按弧度运行 PID 或叠加底盘速度。
    }
    if (gimbal_config->mini_yaw_smc_enabled)
    {
        mini_config.controller_setting_init_config.outer_loop_type = OPEN_LOOP;
        mini_config.controller_setting_init_config.close_loop_type = OPEN_LOOP;
        // 应用层已按角度／速度计算滑模输出，驱动不得再套一遍PID。
    }
    pitch_config.output_role = MOTOR_OUTPUT_GIMBAL; // pitch 同样使用云台许可。
    yaw_config.controller_param_init_config.other_angle_feedback =
        (Motor_Signal_Source_s){ReadGimbalSignal, &yaw_position_context,
                                GIMBAL_INS_MAX_AGE_MS, MOTOR_UNIT_RAD, MOTOR_REFERENCE_EXTERNAL};
    yaw_config.controller_param_init_config.other_speed_feedback =
        (Motor_Signal_Source_s){ReadGimbalSignal, &yaw_speed_context,
                                GIMBAL_INS_MAX_AGE_MS, MOTOR_UNIT_RAD_S, MOTOR_REFERENCE_EXTERNAL};
    yaw_config.controller_setting_init_config.angle_feedback_source = OTHER_FEED;
    yaw_config.controller_setting_init_config.speed_feedback_source = OTHER_FEED;
    if (!three_axes) // 两轴构型仍用 DJI 角度环。
    {
        pitch_config.controller_param_init_config.other_angle_feedback =
            (Motor_Signal_Source_s){ReadGimbalSignal, &pitch_position_context,
                                    GIMBAL_INS_MAX_AGE_MS, MOTOR_UNIT_RAD, MOTOR_REFERENCE_EXTERNAL};
        pitch_config.controller_param_init_config.other_speed_feedback =
            (Motor_Signal_Source_s){ReadGimbalSignal, &pitch_speed_context,
                                    GIMBAL_INS_MAX_AGE_MS, MOTOR_UNIT_RAD_S, MOTOR_REFERENCE_EXTERNAL};
        pitch_config.controller_setting_init_config.angle_feedback_source = OTHER_FEED;
        pitch_config.controller_setting_init_config.speed_feedback_source = OTHER_FEED;
    }
    // 小 yaw 沿用配置里的电机编码器反馈，不改成外部姿态；这里只登记电机，是否运行由周期命令决定。
    DJIMotorInstance *pending_yaw = NULL; // 逐台登记，失败时按相反顺序撤销。
    DJIMotorInstance *pending_mini = NULL;
    DJIMotorInstance *pending_pitch = NULL;
    DMMotorInstance *pending_dm_pitch = NULL; // DM 只能停止，不能注销，失败时停用后上报。
    MessagePublisher_t *pending_pub = NULL; // 准备一次提交的发布句柄。
    MessageSubscriber_t *pending_sub = NULL; // 准备一次提交的订阅句柄。
    // 先启动总线再登记电机；否则没有发送帧时接收也不会启动，反馈许可永远等不到。
#ifndef MC02_HOST_TEST
    if (!PlatformCanStartBus(yaw_config.can_init_config.can_bus) ||
        (three_axes && !PlatformCanStartBus(mini_config.can_init_config.can_bus)))
        return 0u;
#endif
    pending_yaw = DJIMotorInit(&yaw_config); // 先登记大 yaw。
    if (pending_yaw == NULL) return 0u; // 第一台失败时没有已取得的电机。
    if (three_axes)
    {
        pending_mini = DJIMotorInit(&mini_config); // 三轴构型再登记小 yaw。
        if (pending_mini == NULL) goto rollback; // 失败时撤销已登记的大 yaw。
        pending_dm_pitch = DMMotorInit(&pitch_config); // pitch 走 DM 直接力矩接口。
        if (pending_dm_pitch == NULL) goto rollback; // 失败时撤销此前登记的电机。
        if (!GimbalPitchInit(&(GimbalPitchConfig_s){
                .min_deg = gimbal_config->gimbal_offset.pitch_min_angle,
                .max_deg = gimbal_config->gimbal_offset.pitch_max_angle,
                .torque_limit = gimbal_config->pitch_control.torque_limit,
                .gravity_gain = gimbal_config->pitch_control.gravity_gain,
                .gravity_offset = gimbal_config->pitch_control.gravity_offset,
                .angle_pid = gimbal_config->pitch_control.angle_pid,
                .speed_pid = gimbal_config->pitch_control.speed_pid,
                .feedback_max_age_ms = gimbal_config->pitch_control.feedback_max_age_ms,
                .smc_enabled = gimbal_config->pitch_control.smc_enabled,
                .smc = gimbal_config->pitch_control.smc,
            }))
            goto rollback; // 闭环参数非法时不登记后续资源。
        if (DMMotorControlInit() != DMMOTOR_STATUS_OK)
            goto rollback; // DM 任务无法创建时不能保证停止行为。
    }
    else
    {
        pending_pitch = DJIMotorInit(&pitch_config); // 两轴 pitch 仍登记为 DJI 电机。
        if (pending_pitch == NULL) goto rollback;
    }
    if (MessageEndpointPairRegister(ROBOT_TOPIC_GIMBAL_FEEDBACK, ROBOT_TOPIC_GIMBAL_COMMAND,
                                    ROBOT_TOPIC_ENDPOINT_GIMBAL, &pending_pub, &pending_sub) != MESSAGE_OK)
        goto rollback; // 任一话题不足时两个端点均未新增。
    yaw_motor = pending_yaw; // 发布大 yaw 电机。
    mini_yaw_motor = pending_mini; // 发布小 yaw 电机；两轴构型保持为空。
    pitch_motor = pending_pitch; // 两轴构型的 DJI pitch。
    dm_pitch_motor = pending_dm_pitch; // 三轴构型的达妙 pitch。
    gimbal_pub = pending_pub; // 发布反馈话题句柄。
    gimbal_sub = pending_sub; // 发布控制话题句柄。
    return 1u; // 启动计划可接受云台模块。

rollback:
    if (pending_dm_pitch != NULL && DMMotorStop(pending_dm_pitch) != DMMOTOR_STATUS_OK)
        gimbal_rollback_failed = 1u; // DM 无法注销，至少要求停止成功。
    if (pending_pitch != NULL && !DJIMotorRollbackStartup(pending_pitch))
        gimbal_rollback_failed = 1u; // 两轴 pitch 无法撤销时同样上报。
    if (pending_mini != NULL && !DJIMotorRollbackStartup(pending_mini))
        gimbal_rollback_failed = 1u; // 小 yaw 无法撤销时同样上报。
    if (!DJIMotorRollbackStartup(pending_yaw))
        gimbal_rollback_failed = 1u; // 即使前面失败也尽力撤销大 yaw。
    return 0u; // 不交付未完成的云台模块。
}

uint8_t GimbalReleaseStartupDevices(void)
{
    uint8_t released = 1u; // 即使一个撤销失败，也继续处理其他实例。
    if (dm_pitch_motor != NULL && DMMotorStop(dm_pitch_motor) != DMMOTOR_STATUS_OK) released = 0u; // DM 无注销接口，先停止。
    dm_pitch_motor = NULL; // 底层失败时也可能已停止，不保留旧指针。
    if (pitch_motor != NULL && !DJIMotorRollbackStartup(pitch_motor)) released = 0u; // 再撤销两轴 DJI pitch。
    pitch_motor = NULL;
    if (mini_yaw_motor != NULL && !DJIMotorRollbackStartup(mini_yaw_motor)) released = 0u; // 再撤销小 yaw。
    mini_yaw_motor = NULL;
    if (yaw_motor != NULL && !DJIMotorRollbackStartup(yaw_motor)) released = 0u; // 最后撤销大 yaw。
    yaw_motor = NULL; // 后续诊断不能再解引用原实例。
    return released; // 无法撤销时由协调者禁止任务放行。
}

void GimbalUpdateFeedback(void)
{
    INS_Control_Snapshot_s ins; // 一次读取同一份姿态和采样时间。
    float yaw_deg; // yaw 单圈角度维持消息规定的度制。
    uint32_t yaw_ms; // 同一帧 CAN 编码器反馈的接收时刻。
    if (!INSGetControlSnapshot(&ins) || ins.sequence == 0u ||
        !DJIMotorGetSingleTurnAngle(yaw_motor, &yaw_deg, &yaw_ms))
    {
        (void)MessagePublisherInvalidate(gimbal_pub); // 任一路明确失效时立即撤销已经发布的数据。
        return;
    }
    const uint32_t now_ms = PlatformTimeNowMs(); // 所有采样读取完成后，再检查发送时的实际年龄。
    const uint32_t ins_age = now_ms - ins.timestamp_ms; // 无符号差值覆盖计时回绕。
    const uint32_t yaw_age = now_ms - yaw_ms; // 两个来源的期限分别判断。
    if (ins_age > GIMBAL_INS_MAX_AGE_MS || yaw_age > DJI_FEEDBACK_MAX_AGE_MS)
    {
        (void)MessagePublisherInvalidate(gimbal_pub); // 读取过程中已过期时不保留上次结果。
        return;
    }
    uint32_t source_ms = ins_age >= yaw_age ? ins.timestamp_ms : yaw_ms; // 消息保留两者中较早的来源时间。
    uint32_t oldest_age = now_ms - source_ms; // 把剩余时长换算为从该来源起算的期限。
    const uint32_t ins_remaining = GIMBAL_INS_MAX_AGE_MS - ins_age; // 姿态离过期尚余多少 ms。
    const uint32_t yaw_remaining = DJI_FEEDBACK_MAX_AGE_MS - yaw_age; // 编码器离过期尚余多少 ms。
    uint32_t remaining = ins_remaining < yaw_remaining ? ins_remaining : yaw_remaining; // 采用最先到期的时刻。
    float relative=gimbal_config->big_yaw_sign*WrapRelativeDeg(yaw_deg,gimbal_config->gimbal_offset.yaw_offset);
    uint8_t relative_valid=1u; // 单yaw构型只使用大yaw角。
    if (mini_yaw_motor!=NULL)
    {
        float mini_deg=0.0f;uint32_t mini_ms=0u;
        if (!DJIMotorGetSingleTurnAngle(mini_yaw_motor,&mini_deg,&mini_ms) || now_ms-mini_ms>DJI_FEEDBACK_MAX_AGE_MS)
            relative_valid=0u; // 小yaw过期时不能用大yaw代替枪口方向。
        else
        {
            relative+=gimbal_config->mini_yaw_sign*WrapRelativeDeg(mini_deg,gimbal_config->mini_yaw_center_deg);
            const uint32_t mini_age=now_ms-mini_ms; // 编码器的原始接收时间参与同一个最早期限。
            if (mini_age>oldest_age) {oldest_age=mini_age;source_ms=mini_ms;}
            if (DJI_FEEDBACK_MAX_AGE_MS-mini_age<remaining) remaining=DJI_FEEDBACK_MAX_AGE_MS-mini_age;
        }
    }
    if (gimbal_config->mini_yaw_smc_enabled && !relative_valid)
    {
        (void)MessagePublisherInvalidate(gimbal_pub); // 真实单圈缺样仍撤销许可，新的IMU不能替它续期。
        return;
    }
    const Gimbal_Upload_Data_s feedback = {
        .gimbal_imu_data = ins.attitude, // 保留应用消息中的度制姿态及三轴传感器量。
        .heading_relative_deg = relative,
        .heading_relative_valid = relative_valid,
        .startup_complete = (uint8_t)(!GimbalHasThreeAxes() || startup_complete), // 实际回中完成后再放开人工pitch目标。
        .yaw_motor_single_round_angle = (uint16_t)yaw_deg, // 维持原单圈角度的整数表示。
    };
    if (MessagePublishAtBounded(gimbal_pub, &feedback, source_ms, source_ms, now_ms,
                                MESSAGE_CLOCK_LOCAL, oldest_age + remaining) != MESSAGE_OK)
        (void)MessagePublisherInvalidate(gimbal_pub); // 发布失败时撤销此前的反馈，避免继续使用旧参考。
}

void GimbalStopAndClear(void)
{
    (void)MessagePublisherInvalidate(gimbal_pub); // 底盘等其他任务不能继续使用停更的方向。
    GIMBAL_TRACE_STOP(9u); // 外部紧急停机直接撤销整组轴。
    StopAllAxes(); // 当前构型的每台电机都停止并清零参考。
}

/* 机器人云台控制核心任务 */
void GimbalTask()
{
    // 只采用不超过 50 ms 的控制消息；失败清零后进入停机分支。
    const MessageStatus_t command_status=MessageReadSnapshot(gimbal_sub, &gimbal_cmd_recv,
        sizeof(gimbal_cmd_recv),PlatformTimeNowMs(), NULL);
    if (command_status != MESSAGE_OK)
    {
        GIMBAL_TRACE_STOP(1u); // 命令话题缺失或过期；与主动下发失能分开记录。
        memset(&gimbal_cmd_recv, 0, sizeof(gimbal_cmd_recv));
    }

    // 闭环反馈使用外部 IMU；上传给上层的状态仍包含 yaw 电机单圈角度。
    // GYRO 与 FREE 当前使用同一套外部 IMU 反馈；ZERO_FORCE 和未知模式停止输出。
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止：当前构型的每台电机都停止并清零参考。
    case GIMBAL_ZERO_FORCE:
        if (command_status == MESSAGE_OK) GIMBAL_TRACE_STOP(2u); // 明确的零力矩命令。
        StopAllAxes();
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
        RebaseStoppedBigYaw(PlatformTimeNowMs()); // 已清零参考后，才允许失去多圈位置的大 yaw 从静止点重新起算。
#endif
        break;
    // yaw、pitch 命令以度接收，按电机配置的弧度参考转换后送入闭环。
    case GIMBAL_GYRO_MODE:
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
        big_yaw_rebase_waiting=0u;
#endif
        DriveTrackingAxes();
        break;
    // FREE 目前与 GYRO 行为相同，尚未实现独立的底盘跟随控制。
    case GIMBAL_FREE_MODE:
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
        big_yaw_rebase_waiting=0u;
#endif
        DriveTrackingAxes();
        break;
    default:
        GIMBAL_TRACE_STOP(2u); // 未知模式也按失能处理。
        StopAllAxes();
        break;
    }

    // pitch 的重力前馈在 GimbalPitchUpdate 内按配置增益计算，不在这里补。

}

void Gimbal_GetMotorSummary(Gimbal_Motor_Summary_t *summary)
{
    if (summary == NULL)
        return;

    *summary = (Gimbal_Motor_Summary_t){0};

    DJIMotorGetSummary(yaw_motor, &summary->yaw);
    // pitch 是 DM 力矩轴，协议测量值不能直接填进 DJI 摘要；板载显示暂停，先保持为零。
}
