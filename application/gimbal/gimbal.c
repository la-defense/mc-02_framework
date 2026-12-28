/** @file gimbal.c
* @brief 接收云台目标，设置 yaw、小 yaw、pitch 的电机参考和反馈来源，并回传姿态及 yaw 单圈角度。
* @note 三轴构型要求配置的 pitch 上下限可用；两轴构型的限位迁移留到后续切片。
*/
#include "gimbal.h"
#include "gimbal_smc.h"
#include "robot_messages.h"
#include "config.h"
#include "dji_motor.h"
#include "dmmotor.h"
#include "gimbal_pitch.h"
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
#include "sentry_pitch_record.h"
#include "vision/sentry_attitude_rates.h"
#endif
#include "gimbal_follow.h"
#include "ins_task.h"
#include "message_center.h"
#include "platform_can.h"
#include "topics/robot_topics.h"
#include "general_def.h"
#include "platform_sync.h"
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
#include "chassis_feedback.h"
#endif
#include <math.h>
#include <string.h>

#define GIMBAL_PITCH_LIMIT_DEG 90.0f // pitch 限位只能落在该行程内，单位度。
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
static GimbalSmcState_t mini_smc_state;
static GimbalSmcState_t big_smc_state;
static uint32_t big_smc_feedback_generation; // 编码器反馈间断后重建目标导数。
static uint8_t big_smc_feedback_known;
static uint32_t mini_smc_feedback_generation; // 反馈间断后不沿用旧目标导数。
static uint8_t mini_smc_feedback_known;
// 只用于已选择滑模的小yaw；输出为GM6020原始驱动值，drive_gain不是实测惯量。
static const GimbalSmcConfig_t mini_smc_config = {
    .lambda=10.0f, .reach_gain=10.0f, .switch_accel=4.0f, .boundary_rate=0.25f,
    .drive_gain=100.0f, .angle_deadband_rad=0.25f*DEGREE_2_RAD,
    .target_rate_max=3.0f, .target_accel_max=30.0f, .rate_filter_s=0.008f,
    .output_slew_raw_s=100000.0f, .output_max=6000.0f, .max_dt_ms=20u};
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
// 每根轴单独调整。速度取代角度差分，加速度只取限幅后的一成，尚未按实测惯量标定。
static const GimbalSmcTrajectory_t mini_tracking = {.rate_gain=1.0f, .accel_gain=0.10f};
static const GimbalSmcTrajectory_t pitch_tracking = {.rate_gain=1.0f, .accel_gain=0.10f};
// 这是小轴开始给制动让位的余量，不是机械止挡。来自 40 ms 来帧的模型压力试验。
static const float mini_reserve_deg = 12.0f;
static float mini_boost; // 视觉小轴增益的混合比例，0 沿用手动系数，1 提高到 15。

// 上拍小轴参考不超过 1000 时允许全部增量，达到 3600 后不再加码。
// 不能直接把上一拍输出映射成下一拍增益：固定角差下也会在两档驱动值之间跳动。
static float UpdateMiniBoost(uint32_t now_ms)
{
    if (!gimbal_cmd_recv.pitch_sampled || !mini_smc_state.ready)
    {
        mini_boost = 0.0f;
        return 0.0f;
    }
    const uint32_t elapsed = now_ms - mini_smc_state.timestamp_ms;
    if (elapsed && elapsed <= mini_smc_config.max_dt_ms)
    {
        const float goal = fminf(1.0f, fmaxf(0.0f, (3600.0f - fabsf(mini_smc_state.output)) / 2600.0f));
        const float tau_ms = goal > mini_boost ? 12.0f : 8.0f; // 提高得慢一点，接近大输出时更快退回。
        const float dt_ms = (float)elapsed;
        mini_boost += dt_ms / (tau_ms + dt_ms) * (goal - mini_boost);
    }
    return 5.0f * mini_boost; // 加给两个系数，不直接叠加电机参考。
}
#endif
// 大yaw同样输出GM6020原始驱动值；保守限幅用于首次低幅方向检查，增益待实车整定。
static const GimbalSmcConfig_t big_smc_config = {
    .lambda=6.0f, .reach_gain=8.0f, .switch_accel=2.0f, .boundary_rate=0.25f,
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
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    mini_boost = 0.0f;
#endif
    big_smc_feedback_known = 0u;
    mini_smc_feedback_known = 0u; // 停止后从下一份新反馈建立滑模历史。
    StopAxis(pitch_motor);
    StopPitch();
    gimbal_follow_state.active = 0u;
    big_yaw_target_valid = 0u;
    big_yaw_last_ms = 0u;
}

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
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
        !isfinite(mini_deg) || mini_deg < 0.0f || mini_deg >= 360.0f ||
#endif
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
    const float big_meas = total_deg - small_rel;
    const float command_deg = gimbal_cmd_recv.yaw;
    if (!big_yaw_target_valid)
    {
        big_yaw_target_deg = big_meas; // 使能时从当前大 yaw 起算，避免跳变。
        big_yaw_target_valid = 1u;
        big_yaw_last_ms = now_ms;
    }
    const float dt_s = (float)(uint32_t)(now_ms - big_yaw_last_ms) * 0.001f;
    big_yaw_last_ms = now_ms;
    big_yaw_target_deg = GimbalFollowBigStep(&gimbal_follow_state, big_yaw_target_deg, command_deg,
        dt_s, gimbal_config->big_follow_max_dps, gimbal_config->big_follow_start_deg,
        gimbal_config->big_follow_stop_deg);
    float low = gimbal_config->mini_yaw_min_deg, high = gimbal_config->mini_yaw_max_deg;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    if (gimbal_config->big_yaw_smc_enabled)
    {
        // 正常从 ±68° 开始留余量。已经进入这段范围时，不再向外追，也不把当前位置突然拉回 68°。
        low = fmaxf(low, fminf(low + mini_reserve_deg, small_rel));
        high = fminf(high, fmaxf(high - mini_reserve_deg, small_rel));
    }
#endif
    const float small_cmd = GimbalFollowSmallTarget(command_deg, big_meas, low, high);
    // 世界系跟随误差换到编码器坐标，参考与MOTOR_FEED使用同一机械零点。
    *big_ref_rad = big_feedback.position.value + gimbal_config->big_yaw_sign *
        (big_yaw_target_deg - big_meas) * DEGREE_2_RAD;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    float big_world_rate = 0.0f; // 大、小轴共用同一拍的大轴世界角速度。
    ChassisVelocityFeedback_t wheels = {0}; // 用原时间戳检查四轮反馈，同时留给本拍记录。
#endif
    if (gimbal_config->big_yaw_smc_enabled)
    {
        if (!big_feedback.current.valid || !big_feedback.speed.valid ||
            big_feedback.speed.unit != MOTOR_UNIT_RAD_S ||
            big_feedback.speed.reference != MOTOR_REFERENCE_OUTPUT_AXIS ||
            (uint32_t)(now_ms-big_feedback.speed.source_time_ms)>DJI_FEEDBACK_MAX_AGE_MS)
            return 0u; // 速度和位置必须取自同一输出轴的新鲜编码器反馈。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
        if (!Chassis_GetVelocityFeedback(&wheels) || !isfinite(wheels.twist.wz_rad_s) ||
            (uint32_t)(now_ms - wheels.source_time_ms) > DJI_FEEDBACK_MAX_AGE_MS)
            return 0u; // 打滑不能用于补偿，丢失轮速时仍按原期限停止。
        // 轮速新鲜不等于底盘真的在转。MC-02 随大小轴一起转，先求末端世界角速度。
        float total_rate, pitch_rate;
        if (!isfinite(big_feedback.speed.value) ||
            !mini_feedback.speed.valid || mini_feedback.speed.unit != MOTOR_UNIT_RAD_S ||
            mini_feedback.speed.reference != MOTOR_REFERENCE_OUTPUT_AXIS ||
            (uint32_t)(now_ms - mini_feedback.speed.source_time_ms) > DJI_FEEDBACK_MAX_AGE_MS ||
            !SentryAttitudeRates(&ins, &total_rate, &pitch_rate))
            return 0u; // 不能用轮速代替无效的姿态或小轴转速。
        // 初始化时已核对正向直驱。角度和速度都只乘一次实际装配的方向。
        const float small_rate = gimbal_config->mini_yaw_sign * mini_feedback.speed.value;
        big_world_rate = gimbal_config->yaw_sign * total_rate - small_rate;
        if (!isfinite(big_world_rate)) return 0u;
        // 大轴速度也使用了小轴反馈。小轴换段时，两边都从零开始建立时基。
        if (!mini_smc_feedback_known || mini_smc_feedback_generation != mini_feedback.continuity_generation)
            big_smc_feedback_known = 0u;
#elif defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
        Motor_Signal_Snapshot_s compensation;
        if (ReadChassisYawCompensation(gimbal_config,&compensation)!=MOTOR_FEEDBACK_OK ||
            !compensation.valid || compensation.unit!=MOTOR_UNIT_RAD_S ||
            compensation.reference!=MOTOR_REFERENCE_OUTPUT_AXIS ||
            (uint32_t)(now_ms-compensation.source_time_ms)>DJI_FEEDBACK_MAX_AGE_MS)
            return 0u; // 整车旋转时沿用原始轮速期限，过期不能继续补偿。
#endif
        if (!big_smc_feedback_known || big_smc_feedback_generation!=big_feedback.continuity_generation)
            GimbalSmcReset(&big_smc_state); // 反馈换段后首帧只建时间基准。
        big_smc_feedback_generation=big_feedback.continuity_generation;
        big_smc_feedback_known=1u;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
        // 视觉联动时加大边界层内的纠偏，稍降大角差下的位置斜率。手动沿用对照系数。
        GimbalSmcConfig_t big = big_smc_config;
        if (gimbal_cmd_recv.pitch_sampled) // 两轴共用的视觉来源位；某一根轴没有可用导数也仍是视觉目标。
        {
            big.lambda = 5.5f;
            big.switch_accel = 3.0f;
        }
        // 大轴只跟随限速后的世界目标，不对随底盘转动的编码器目标二次差分。
        if (!GimbalSmcUpdate(&big_smc_state, &big, big_yaw_target_deg * DEGREE_2_RAD,
                             big_meas * DEGREE_2_RAD, big_world_rate, now_ms, big_ref_rad))
            return 0u;
        *big_ref_rad *= gimbal_config->big_yaw_sign; // 算完世界方向的驱动量，再换回电机正方向。
#else
        // 其余预设继续在编码器坐标下计算，目标差分已含底盘旋转。
        if (!GimbalSmcUpdate(&big_smc_state,&big_smc_config,*big_ref_rad,
                big_feedback.position.value,big_feedback.speed.value,now_ms,big_ref_rad))
            return 0u;
#endif
    }
    // 目标和测量使用同一编码器坐标；有界滑模坐标跨原始360度仍连续。
    *mini_ref_rad = mini_position_rad + gimbal_config->mini_yaw_sign *
        (small_cmd - small_rel) * DEGREE_2_RAD;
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
        const GimbalSmcTrajectory_t *reference = NULL;
        const GimbalSmcConfig_t *controller = &mini_smc_config;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
        GimbalSmcTrajectory_t motion = mini_tracking;
        GimbalSmcConfig_t sampled = mini_smc_config;
        const float extra = UpdateMiniBoost(now_ms);
        sampled.lambda += extra;
        sampled.reach_gain += extra;
        controller = &sampled;
        uint8_t yaw_motion = 0u;
        if (small_cmd <= low || small_cmd >= high || small_rel <= low || small_rel >= high)
        {
            sampled.sampled_target = 1u; // 靠边时不再对钳位后的角速度求导。
            if (small_cmd <= low || small_cmd >= high)
                reference = &motion; // 目标速度和加速度均为零，仍按实测速度制动；向内退出时恢复角度跟随。
        }
        else if ((gimbal_cmd_recv.trajectory_axes & GIMBAL_TRAJECTORY_YAW) && gimbal_config->big_yaw_smc_enabled)
        {
            // 总偏航目标与实测大轴之差才是小轴目标。两根轴不能各加一遍总角速度。
            const float desired = gimbal_config->yaw_sign * gimbal_cmd_recv.yaw_vel * DEGREE_2_RAD;
            motion.rate_rad_s = gimbal_config->mini_yaw_sign * (desired - big_world_rate);
            // 没有可靠的大轴角加速度，不对轮速或电机速度再求差分。只补已知的目标加速度分量。
            motion.accel_rad_s2 = gimbal_config->mini_yaw_sign * gimbal_config->yaw_sign *
                                  gimbal_cmd_recv.yaw_acc * DEGREE_2_RAD;
            sampled.sampled_target = 1u; // 不再用同一帧的位置跳变量估算加速度。
            reference = &motion;
            yaw_motion = 1u;
        }
#endif
        if (!GimbalSmcUpdateTrajectory(&mini_smc_state,controller,*mini_ref_rad,
                mini_position_rad,mini_feedback.speed.value,now_ms,reference,mini_ref_rad))
            return 0u; // 非法反馈或间隔会使上层立即停止整组轴。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
        if (gimbal_cmd_recv.pitch_sampled && gimbal_config->big_yaw_smc_enabled)
        {
            // 只暂存控制拍使用的量。任一轴提交失败时，整车记录器会丢弃这拍。
            const float vx = wheels.twist.vx_m_s, vy = wheels.twist.vy_m_s;
            sentry_motion_stage = (SentryMotionSample_s){
                .imu_sequence = ins.sequence, .yaw_goal_deg = command_deg, .yaw_deg = total_deg,
                .mini_deg = small_rel, .big_raw = *big_ref_rad, .mini_raw = *mini_ref_rad,
                .wheel_v2 = vx * vx + vy * vy, .wheel_wz = wheels.twist.wz_rad_s,
                .yaw_motion = yaw_motion,
            };
        }
#endif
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
static void DrivePitch(uint32_t now_ms)
{
    INS_Control_Snapshot_s ins;
    if (dm_pitch_motor == NULL || !gimbal_config->pitch_control.torque_limit ||
        !gimbal_config->directions_confirmed ||
        (gimbal_config->pitch_sign != 1 && gimbal_config->pitch_sign != -1) ||
        !INSGetControlSnapshot(&ins) || ins.sequence == 0u || !ins.valid ||
        (uint32_t)(now_ms - ins.timestamp_ms) > GIMBAL_INS_MAX_AGE_MS)
    {
        StopPitch();
        return;
    }
    const float pitch_meas = gimbal_config->pitch_sign * ins.pitch_rad; // 换算成物理抬头为正。
    const float rate_meas = gimbal_config->pitch_sign * ins.gyro_rad_s[X];
    (void)DMMotorEnable(dm_pitch_motor); // 首次使能用于取得反馈；反馈未到时只发送零力矩。
    DMMotorMeasure_t dm_measure;
    if (DMMotorGetMeasure(dm_pitch_motor, &dm_measure) != DMMOTOR_STATUS_OK ||
        dm_measure.update_ms == 0u ||
        (uint32_t)(now_ms - dm_measure.update_ms) > gimbal_config->pitch_control.feedback_max_age_ms)
    {
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
        sentry_pitch_stage.flags |= SP_WAIT_DM;
#endif
        GimbalPitchStop(); // DM 反馈断流时清除闭环状态，IMU 有效也不能继续出力。
        (void)DMMotorSetRef(dm_pitch_motor, 0.0f); // 保留协议轮询，等待新的电调反馈。
        return;
    }
    const float goal_deg = ClampPitchDeg(gimbal_config->pitch_sign * gimbal_cmd_recv.pitch);
    const GimbalSmcTrajectory_t *reference = NULL; // 未通过同帧检查的轴只使用角度。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    // 只信本拍读到的命令。诊断记录和上位机接收缓存都不能替代实际发布的来源。
    if (!GimbalPitchSetReferenceDeg(goal_deg, gimbal_cmd_recv.pitch_sampled))
    {
        StopPitch(); // 来源非法时不能带着旧目标继续出力。
        return;
    }
    GimbalSmcTrajectory_t motion = pitch_tracking;
    const float low = gimbal_config->gimbal_offset.pitch_min_angle;
    const float high = gimbal_config->gimbal_offset.pitch_max_angle;
    if ((gimbal_cmd_recv.trajectory_axes & GIMBAL_TRAJECTORY_PITCH) && goal_deg > low && goal_deg < high &&
        pitch_meas > low * DEGREE_2_RAD && pitch_meas < high * DEGREE_2_RAD)
    {
        // 和角度同样只换一次方向。正的 IMU pitch 速度在哨兵上表示低头。
        motion.rate_rad_s = gimbal_config->pitch_sign * gimbal_cmd_recv.pitch_vel * DEGREE_2_RAD;
        motion.accel_rad_s2 = gimbal_config->pitch_sign * gimbal_cmd_recv.pitch_acc * DEGREE_2_RAD;
        reference = &motion; // 不存到下一拍，释放或过期后无需另外清除。
    }
#else
    GimbalPitchSetTargetDeg(goal_deg);
#endif
    GimbalPitchSetEnabled(1u);
    const float torque = GimbalPitchUpdateTrajectory(pitch_meas, rate_meas, ins.timestamp_ms, now_ms, reference);
    const DMMotorStatus_t result = DMMotorSetRef(dm_pitch_motor, torque);
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    // 就地记录调用参数。没有经过这里的行不能把零力矩解释成一次成功计算。
    SentryPitchBody_s *record = &sentry_pitch_stage;
    sentry_motion_stage.pitch_motion = reference != NULL;
    if (!(record->flags & SP_PUBLISHED) || record->generation != gimbal_cmd_recv.safety_generation)
        record->flags |= SP_REVOKED; // 旧消息即使角度相同，也不能归到这次发布。
    record->calc_ms = now_ms;
    record->angle_deg = pitch_meas * RAD_2_DEGREE;
    record->rate_dps = rate_meas * RAD_2_DEGREE;
    record->imu_sequence = ins.sequence;
    record->imu_ms = ins.timestamp_ms;
    record->torque_ref = torque;
    record->dm_ms = dm_measure.update_ms;
    record->dm_pos = dm_measure.position;
    record->dm_vel = dm_measure.velocity;
    record->dm_torque = dm_measure.torque;
    record->flags |= SP_IMU | SP_CALCULATED;
    if (result == DMMOTOR_STATUS_OK) record->flags |= SP_ACCEPTED;
#else
    (void)result;
#endif
}

/* GYRO 与 FREE 目前都按外部姿态跟踪：使能 yaw 并下发本次目标，pitch 走 DM 闭环。 */
static void DriveTrackingAxes(void)
{
    if (!isfinite(gimbal_cmd_recv.yaw) || !isfinite(gimbal_cmd_recv.pitch))
    {
        StopAllAxes(); // 非有限目标不能进入控制环，直接停止。
        return;
    }
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    const uint8_t axes = gimbal_cmd_recv.trajectory_axes;
    if (gimbal_cmd_recv.pitch_sampled > 1u || (axes && !gimbal_cmd_recv.pitch_sampled) ||
        (axes & ~(GIMBAL_TRAJECTORY_YAW | GIMBAL_TRAJECTORY_PITCH)) ||
        ((axes & GIMBAL_TRAJECTORY_YAW) && (!isfinite(gimbal_cmd_recv.yaw_vel) || !isfinite(gimbal_cmd_recv.yaw_acc))) ||
        ((axes & GIMBAL_TRAJECTORY_PITCH) && (!isfinite(gimbal_cmd_recv.pitch_vel) || !isfinite(gimbal_cmd_recv.pitch_acc))))
    {
        StopAllAxes(); // 本拍命令的来源字段无效，任何轴都不能先使能再检查。
        return;
    }
#endif
    DJIMotorEnable(yaw_motor); // 使能之后才接受参考。
    if (mini_yaw_motor != NULL)
        DJIMotorEnable(mini_yaw_motor); // 小 yaw 与另外两轴一起使能。
    const uint32_t now_ms = PlatformTimeNowMs();
    float yaw_ref = 0.0f;
    float mini_ref = 0.0f;
    float pitch_ref = 0.0f;
    if (GimbalHasThreeAxes())
    {
        if (!ComputeThreeAxisYawRefs(&yaw_ref, &mini_ref, now_ms))
        {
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
    if (GimbalHasThreeAxes())
        DrivePitch(now_ms); // 三轴构型的 pitch 由 DM 闭环出力。
}

uint8_t GimbalInitRollbackFailed(void)
{
    return gimbal_rollback_failed; // 启动协调任务读取最近一次回退结果。
}

uint8_t GimbalInit(void)
{
    gimbal_rollback_failed = 0u; // 每次初始化从无回退故障开始。
    if (!RobotTopicsInit())
        return 0u;
    gimbal_config = GimbalConfigFeed();
    if (gimbal_config == NULL || gimbal_config->mini_yaw_smc_enabled > 1u ||
        gimbal_config->big_yaw_smc_enabled > 1u || gimbal_config->pitch_control.smc_enabled > 1u ||
        (gimbal_config->big_yaw_smc_enabled && !GimbalSmcConfigValid(&big_smc_config)))
        return 0u;
    const uint8_t three_axes = (uint8_t)(gimbal_config->gimbal_type == MINI_GIMBAL); // 大 yaw、小 yaw、pitch。
    if (gimbal_config->gimbal_type != SINGLE_GIMBAL && !three_axes)
        return 0u; // 双云台等其他构型尚未接入。
    if (three_axes && !GimbalLimitsUsable(&gimbal_config->gimbal_offset))
        return 0u; // 限位或偏置不能用于换算时不登记电机。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    if (three_axes && gimbal_config->big_yaw_smc_enabled)
    {
        // 小轴单圈角直接参与世界角分解，仅支持本车已确认的正向直驱，不猜测其他装配。
        const Motor_Output_Axis_Config_s *axis = &gimbal_config->mini_yaw_motor_config.output_axis;
        const float center = gimbal_config->mini_yaw_center_deg;
        if (!gimbal_config->mini_yaw_smc_enabled || !isfinite(center) || center < 0.0f || center >= 360.0f ||
            gimbal_config->mini_yaw_min_deg >= -mini_reserve_deg || gimbal_config->mini_yaw_max_deg <= mini_reserve_deg ||
            (gimbal_config->yaw_sign != 1 && gimbal_config->yaw_sign != -1) ||
            axis->direction != MOTOR_AXIS_DIRECTION_NORMAL || axis->gear_ratio != 1.0f)
            return 0u;
    }
#endif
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
    if (three_axes && gimbal_config->big_yaw_smc_enabled)
    {
        yaw_config.controller_setting_init_config.outer_loop_type=OPEN_LOOP;
        yaw_config.controller_setting_init_config.close_loop_type=OPEN_LOOP;
        yaw_config.controller_setting_init_config.feedforward_flag=FEEDFORWARD_NONE;
        // 应用层已经算出原始驱动值，驱动层不能再叠加PID或底盘速度前馈。
    }
    mini_config.output_role = MOTOR_OUTPUT_GIMBAL; // 小 yaw 同样使用云台许可。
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
        .yaw_motor_single_round_angle = (uint16_t)yaw_deg, // 维持原单圈角度的整数表示。
    };
    if (MessagePublishAtBounded(gimbal_pub, &feedback, source_ms, source_ms, now_ms,
                                MESSAGE_CLOCK_LOCAL, oldest_age + remaining) != MESSAGE_OK)
        (void)MessagePublisherInvalidate(gimbal_pub); // 发布失败时撤销此前的反馈，避免继续使用旧参考。
}

void GimbalStopAndClear(void)
{
    (void)MessagePublisherInvalidate(gimbal_pub); // 底盘等其他任务不能继续使用停更的方向。
    StopAllAxes(); // 当前构型的每台电机都停止并清零参考。
}

/* 机器人云台控制核心任务 */
void GimbalTask()
{
    // 只采用不超过 50 ms 的控制消息；失败清零后进入停机分支。
    MessageFreshness_t *source = NULL;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    MessageFreshness_t age = {0};
    source = &age; // 需要 USB 原始收帧时刻，不能只看本次话题的发布时间。
#endif
    if (MessageReadSnapshot(gimbal_sub, &gimbal_cmd_recv, sizeof(gimbal_cmd_recv),
                            PlatformTimeNowMs(), source) != MESSAGE_OK)
        memset(&gimbal_cmd_recv, 0, sizeof(gimbal_cmd_recv));
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    else if (!age.valid || !age.sequence || age.source_clock != MESSAGE_CLOCK_LOCAL ||
             PlatformTimeNowMs() - age.source_time_ms > GIMBAL_TRAJECTORY_MAX_AGE_MS)
        gimbal_cmd_recv.trajectory_axes = 0u; // 排队后再查一次，角度仍按原来的话题期限处理。
#endif

    // 闭环反馈使用外部 IMU；上传给上层的状态仍包含 yaw 电机单圈角度。
    // GYRO 与 FREE 当前使用同一套外部 IMU 反馈；ZERO_FORCE 和未知模式停止输出。
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止：当前构型的每台电机都停止并清零参考。
    case GIMBAL_ZERO_FORCE:
        StopAllAxes();
        break;
    // yaw、pitch 命令以度接收，按电机配置的弧度参考转换后送入闭环。
    case GIMBAL_GYRO_MODE:
        DriveTrackingAxes();
        break;
    // FREE 目前与 GYRO 行为相同，尚未实现独立的底盘跟随控制。
    case GIMBAL_FREE_MODE:
        DriveTrackingAxes();
        break;
    default:
        StopAllAxes();
        break;
    }

#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    // 失能或 DM 尚未就绪时只记录实际姿态，不把上一拍的目标、力矩或 DM 数据带过来。
    if (!(sentry_pitch_stage.flags & SP_IMU) && gimbal_config != NULL)
    {
        INS_Control_Snapshot_s pose;
        if (INSGetControlSnapshot(&pose) && pose.valid && pose.sequence != 0u &&
            PlatformTimeNowMs() - pose.timestamp_ms <= GIMBAL_INS_MAX_AGE_MS)
        {
            sentry_pitch_stage.imu_sequence = pose.sequence;
            sentry_pitch_stage.imu_ms = pose.timestamp_ms;
            sentry_pitch_stage.angle_deg = gimbal_config->pitch_sign * pose.pitch_rad * RAD_2_DEGREE;
            sentry_pitch_stage.rate_dps = gimbal_config->pitch_sign * pose.gyro_rad_s[X] * RAD_2_DEGREE;
            sentry_pitch_stage.flags |= SP_IMU;
        }
    }
#endif

}

void Gimbal_GetMotorSummary(Gimbal_Motor_Summary_t *summary)
{
    if (summary == NULL)
        return;

    *summary = (Gimbal_Motor_Summary_t){0};

    DJIMotorGetSummary(yaw_motor, &summary->yaw);
    // pitch 是 DM 力矩轴，协议测量值不能直接填进 DJI 摘要；板载显示暂停，先保持为零。
}
