/** @file commissioning_integrated_cmd.c
 * @brief 整车唯一命令入口；双下准备后按九档选机构，综合版可用USB/SP接管云台与空仓发射。
 */
#include "commissioning_integrated_cmd.h"
#include "commissioning_friction.h"
#include "commissioning_vehicle_plan.h"
#include "integrated_rc_mode.h"
#include "daemon.h"
#include "ins_task.h"
#include "message_center.h"
#include "platform_irq.h"
#include "platform_sync.h"
#include "remote_control.h"
#include "robot_control_feedback_runtime.h"
#include "robot_safety.h"
#include "std_cmd_remote.h"
#include "topics/robot_topics.h"
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
#include "master_process.h"
#include "vision_control.h"
#include "sentry_pitch_record.h"
#endif
#include <math.h>
#include <string.h>
#define RAD_TO_DEG 57.29577951308232f
static MessagePublisher_t *chassis_pub,*gimbal_pub;
static MessageSubscriber_t *pose_sub;
static const RobotManualInputConfig_s *manual;
static const Gimbal_Config_s *gimbal;
static VehicleManualConfig_s config;
static VehicleManualState_s planner;
static IntegratedRcState_s radio_state;
static IntegratedMotion_e last_motion;
static uint32_t pose_max_age;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
#define INTEGRATED_VISION_MAX_STEP_MS 20u
#define INTEGRATED_VISION_YAW_RATE_DPS 120.0f
#define INTEGRATED_VISION_PITCH_RATE_DPS 75.0f
static VisionControlLimits_s vision_limits;
static uint32_t vision_resume_after_rx_count,vision_target_generation,vision_target_time_ms;
static float vision_yaw_target_deg,vision_pitch_target_deg;
static uint8_t vision_target_valid,vision_was_selected;
static uint8_t tracking_last_step; // 前一拍也是只跟踪时，才允许把速度交给控制器。
static uint8_t pitch_return_inhibit; // 上端回程只接管角度；回到行程内也不能靠同一帧恢复发射。
// 无线序号 0 不会通过 fresh 检查，用它表示不再等待右开关离开上档。
static uint32_t manual_release_after_sequence;
volatile uint8_t integrated_vision_mode_diag,integrated_vision_selected_diag;

// 命令任务在整组发布成功后更新。发送任务在同一中断保护下取值，不读可能来自不同拍的诊断变量。
static struct {
    uint32_t generation; // 只认可当时的安全代际，停机后重新获准也不能借用旧状态。
    uint32_t source_ms, max_age_ms; // 遥控和云台反馈共同允许的使用期限。
    uint32_t published_ms; // 2 ms 命令任务停止更新时不再宣布可接管。
    uint8_t eligible; // 本拍是联动档，姿态有效且运动话题已发布。
} vision_offer;

// 欧拉顺序为 Z-Y-X。取单位旋转矩阵第三行，按当前姿态将机体角速度投影到欧拉角变化率。
static uint8_t StatusRates(const INS_Control_Snapshot_s *ins, float *yaw_rate, float *pitch_rate)
{
    const float w = ins->q[0], x = ins->q[1], y = ins->q[2], z = ins->q[3];
    const float n = w*w + x*x + y*y + z*z;
    if (!isfinite(n) || fabsf(n - 1.0f) > 0.02f) return 0u; // 四元数长度偏差约 1% 以上时跳过。
    const float r32 = 2.0f * (y*z + w*x) / n; // cos(中间角) × sin(X 角)。
    const float r33 = (w*w - x*x - y*y + z*z) / n; // cos(中间角) × cos(X 角)。
    const float horizontal = r32*r32 + r33*r33; // 中间角的余弦平方。
    if (horizontal < 0.01f) return 0u; // 靠近 ±90° 时无法可靠地区分 X 和 Z 角的变化。
    const float *gyro = ins->gyro_rad_s;
    const float yaw_dot = (r32 * gyro[Y] + r33 * gyro[Z]) / horizontal; // rad/s，不对跨圈的 yaw 角直接差分。
    *yaw_rate = yaw_dot;
#if MC02_IMU_BACKEND_FUSION
    // Fusion 按标准名称把中间 Y 角称为 pitch。
    *pitch_rate = (r33 * gyro[Y] - r32 * gyro[Z]) / sqrtf(horizontal);
#else
    const float r31 = 2.0f * (x*z - w*y) / n; // 负的中间角正弦。
    *pitch_rate = gyro[X] - r31 * yaw_dot; // 当前 QuaternionEKF 的 Pitch 是 X 角。
#endif
    return isfinite(*yaw_rate) && isfinite(*pitch_rate);
}

// 这是能否接收新视觉请求的状态，不要求已经收到第一帧，也不授予任何输出许可。
static uint8_t CanTakeVision(uint32_t now, float pitch_rad)
{
    RobotControlPermits_t permits = {0};
    uint8_t active = 0u;
    const uint32_t both = ROBOT_CONTROL_CHASSIS | ROBOT_CONTROL_GIMBAL;
    const PlatformIrqState_t saved = PlatformIrqSaveAndDisable(); // 避免中途切档或撤销许可。
    const uint8_t ready = vision_offer.eligible &&
        now - vision_offer.published_ms <= GIMBAL_INS_MAX_AGE_MS &&
        now - vision_offer.source_ms <= vision_offer.max_age_ms &&
        gimbal->pitch_sign * pitch_rad * RAD_TO_DEG >= config.pitch_min_deg && // 上端之外仍可接受向内回程。
        RobotSafetyGetOutputPermitsForGeneration(now, vision_offer.generation, &permits, &active) &&
        active && !permits.fire_allowed && (permits.functions & both) == both &&
        (permits.gimbal_source == ROBOT_CONTROL_SOURCE_MANUAL || permits.gimbal_source == ROBOT_CONTROL_SOURCE_VISION);
    PlatformIrqRestore(saved); // 组帧、CRC 和 USB 提交都留在临界区之外。
    return ready;
}

void CommissioningIntegratedVisionSend(void)
{
    INS_Control_Snapshot_s sample;
    float yaw_rate, pitch_rate;
    if (!INSGetControlSnapshot(&sample) || !sample.valid || !sample.sequence ||
        !isfinite(sample.yaw_rad) || !isfinite(sample.pitch_rad) || !isfinite(sample.yaw_total_rad) ||
        !StatusRates(&sample, &yaw_rate, &pitch_rate))
        return; // SP 没有单独的姿态有效位，不能用零四元数或旧数据冒充新姿态。
    const uint32_t now = PlatformTimeNowMs();
    if (now - sample.timestamp_ms > GIMBAL_INS_MAX_AGE_MS) return; // 取样时刻不能换成组帧时刻。
    const uint8_t mode = CanTakeVision(now, sample.pitch_rad);
    // 原始四元数只交给上位机做安装变换，标量沿用 IMU 正向。弹速和发数仍为约定默认值。
    VisionUpdateTx(mode, sample.q[0], sample.q[1], sample.q[2], sample.q[3],
                   sample.yaw_rad, yaw_rate, sample.pitch_rad, pitch_rate, VISION_BULLET_SPEED_DEFAULT, 0u);
    VisionSend();
}


// 跟踪和释放都要停发射。USB 一批可能含多帧，不能只检查最后留下的模式。
static uint8_t BlockShooter(const Vision_Status_t *vision, const VisionControlInput_s *input,
                            uint8_t selected, uint32_t radio_sequence, uint8_t manual_shooter)
{
    static uint32_t seen_requests, seen_stops;
    static uint8_t mixed_request;
    const uint8_t received = vision->request_count != seen_requests; // 先跟踪后释放时，缓存里只剩 0。
    const uint32_t stops = vision->rx_count - vision->mode2_count; // 模式 0、1 的合计，两个计数均按无符号数回绕。
    if (received)
        mixed_request = input->mode == 2u && stops != seen_stops; // 同批有停止要求，重复读最后一帧也不能恢复。
    seen_requests = vision->request_count; // 下次只判断这次之后的变化。
    seen_stops = stops;

    // 切档首帧或超界目标可能未接管云台，但不能因此让右上档接手发射。
    if (received || (input->online && input->mode != 0u && input->now_ms - input->last_rx_ms <= input->max_age_ms))
        manual_release_after_sequence = radio_sequence; // 记住视觉请求期间最后一份真实遥控数据。
    else if (!manual_shooter && radio_sequence != manual_release_after_sequence)
        manual_release_after_sequence = 0u; // 退出视觉后，只有新的非发射档输入才能解除等待。

    if (pitch_return_inhibit) return 1u; // 原有回程保护优先，切源不能解除。
    if (!selected) return manual_release_after_sequence != 0u; // 人工不继承视觉期间的右上档。
    return input->mode != 2u || mixed_request; // 模式 1 只跟踪，也不延续旧制动。
}

// 一帧目标只允许推进当前拍的最大角度，防止首帧大偏差直接跳变。
static float StepToward(float current,float target,float max_step)
{
    const float error=target-current;
    if (error>max_step) return current+max_step;
    if (error< -max_step) return current-max_step;
    return target;
}
#endif
volatile uint8_t integrated_motion_diag,integrated_ready_diag,integrated_shooter_diag;
volatile uint32_t integrated_functions_diag;
// 失去来源或发布失败时不能把部分目标留给另一个机构。
static void ClearMotion(void)
{
    if (chassis_pub) (void)MessagePublisherInvalidate(chassis_pub);
    if (gimbal_pub) (void)MessagePublisherInvalidate(gimbal_pub);
    memset(&planner,0,sizeof(planner)); // 下一次获准时从实际姿态和零底盘速度开始。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    tracking_last_step = 0u; // 临时撤销发布后，下一拍也不沿用旧速度。
    vision_offer.eligible = 0u; // 发送任务不能沿用上一档的接管状态。
#endif
}
static void DisableAll(uint8_t forget_ready)
{
    RobotSafetyRequestDisable(); // 先使所有排队电机参考的旧代际失效。
    (void)RobotSafetyPublishControlInputs(NULL);
    ClearMotion();RobotStopCommissioningFriction(); // 整车构建中此函数只停止发射本身，不覆盖全局来源。
    if (forget_ready) memset(&radio_state,0,sizeof(radio_state)); // 失联和故障后必须重新双下。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    vision_target_valid=vision_was_selected=integrated_vision_mode_diag=integrated_vision_selected_diag=0u;
    pitch_return_inhibit=0u; // 失能已撤销整车许可，重新准备还要等切档后的新帧。
    Vision_Status_t vision={0};VisionGetStatus(&vision);
    vision_resume_after_rx_count=vision.rx_count; // 再次准备后不复用停止前的最后一帧。
#endif
    integrated_ready_diag=integrated_motion_diag=integrated_shooter_diag=0u;integrated_functions_diag=0u;
}
void RobotStopCommissioningIntegratedCommand(void)
{
    const PlatformIrqState_t saved=PlatformIrqSaveAndDisable(); // 故障和来源撤销之间不接受新输入。
    DisableAll(1u);
    PlatformIrqRestore(saved);
}
uint8_t CommissioningIntegratedCmdInit(const RobotManualInputConfig_s *input)
{
    if (manual || !RobotCommissioningChassisInputIsValid(input) || !RobotCommissioningGimbalConfigValid()) return 0u;
    const Gimbal_Config_s *g=GimbalConfigFeed();
    if (!g || !g->directions_confirmed || (g->pitch_sign!=1 && g->pitch_sign!=-1) ||
        (g->yaw_sign!=1 && g->yaw_sign!=-1)) return 0u; // 方向未确认不能制作有动作的入口。
    VehicleManualConfig_s c={
        .gimbal=*RobotCommissioningGimbalConfig(), // 沿用已验收的yaw／pitch速度和死区。
        .pitch_min_deg=g->gimbal_offset.pitch_min_angle, // 使用当前构建配置的物理下限。
        .pitch_max_deg=g->gimbal_offset.pitch_max_angle, // 使用当前构建配置的物理上限。
        .big_center_deg=g->gimbal_offset.yaw_offset, // 已实测的大yaw车头零位。
        .big_sign=g->big_yaw_sign, // 左转与编码器增大的对应关系。
        .linear_accel_m_s2=input->commissioning_linear_accel_m_s2, // 本体平移向量变化上限。
        .angular_accel_rad_s2=input->commissioning_angular_accel_rad_s2, // 自转、跟随及小陀螺共用车型角加速度。
        .follow_kp=5.0f, // 沿用上一版跟随比例。
        .follow_max_dps=90.0f, // 跟随上限；小陀螺目标单独指定为180度每秒。
        .follow_deadband_deg=3.0f, // 车头附近不追逐整数角反馈的跳动。
        .yaw_slow_deg=40.0f, // 仅跟随模式在大偏角时逐渐降低向外瞄准速率。
        .yaw_stop_deg=70.0f}; // 小陀螺模式跳过这项朝车头的限制。
    if (input->max_dt_ms<c.gimbal.max_dt_ms) c.gimbal.max_dt_ms=input->max_dt_ms;
    if (!VehicleManualConfigValid(&c)) return 0u;
    MessageTopicDescriptor_t descriptor;
    if (MessageTopicGetDescriptor(ROBOT_TOPIC_GIMBAL_FEEDBACK,&descriptor)!=MESSAGE_OK ||
        descriptor.source_clock!=MESSAGE_CLOCK_LOCAL || descriptor.max_age_ms==0u) return 0u;
    chassis_pub=MessagePublisherRegister(ROBOT_TOPIC_CHASSIS_COMMAND,ROBOT_TOPIC_ENDPOINT_COMMAND);
    gimbal_pub=MessagePublisherRegister(ROBOT_TOPIC_GIMBAL_COMMAND,ROBOT_TOPIC_ENDPOINT_COMMAND);
    pose_sub=MessageSubscriberRegister(ROBOT_TOPIC_GIMBAL_FEEDBACK,ROBOT_TOPIC_ENDPOINT_COMMAND);
    if (!chassis_pub || !gimbal_pub || !pose_sub) return 0u;
    manual=input;gimbal=g;config=c;pose_max_age=descriptor.max_age_ms; // 全部准备好才放行周期入口。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    SentryPitchReset(); // 在任务启动前清除上一次上电留下的可读序号。
    // 视觉和手动共用车型配置的 pitch 软件限位；视觉帧使用 IMU 方向，换号后要重新排序。
    const float pitch_low = g->pitch_sign * c.pitch_min_deg;
    const float pitch_high = g->pitch_sign * c.pitch_max_deg;
    vision_limits=(VisionControlLimits_s){.configured=1u,.yaw_constraint=VISION_YAW_BOUNDED,
        .yaw_min_deg=-180.0f,.yaw_max_deg=180.0f,
        .pitch_min_deg=fminf(pitch_low,pitch_high),.pitch_max_deg=fmaxf(pitch_low,pitch_high)};
#endif
    return 1u;
}
// 运动命令同时受无线、姿态来源与话题发布时间限制，重复发布不能续期。
static uint8_t MotionLease(const StdCmdManualIntent_t *intent,const MessageFreshness_t *pose,
    uint8_t needs_pose,uint32_t now,uint32_t *source,uint32_t *age)
{
    const uint32_t radio_age=now-intent->source_time_ms;
    if (radio_age>intent->max_age_ms) return 0u;
    *source=intent->source_time_ms;*age=intent->max_age_ms;
    if (!needs_pose) return 1u; // 手动底盘不借用未使能的云台方向。
    const uint32_t pose_age=now-pose->source_time_ms;
    const uint32_t limit=pose->source_max_age_ms ? pose->source_max_age_ms : pose_max_age;
    const uint32_t pub_age=now-pose->published_time_ms;
    if (pose_age>limit || pub_age>pose_max_age) return 0u;
    uint32_t remaining=intent->max_age_ms-radio_age;
    if (limit-pose_age<remaining) remaining=limit-pose_age;
    if (pose_max_age-pub_age<remaining) remaining=pose_max_age-pub_age;
    *source=radio_age>=pose_age ? intent->source_time_ms : pose->source_time_ms;
    *age=(radio_age>=pose_age ? radio_age : pose_age)+remaining;
    return *age!=0u;
}
void CommissioningIntegratedCmdTask(void)
{
    if (!manual) return;
    (void)DaemonProcessTaskEvents(DAEMON_CONSUMER_ROBOT_TASK,DAEMON_EVENT_MAX_DEPTH,NULL);
    RemoteControlSnapshot_s remote={0};RemoteControlGetSnapshot(&remote);
    const uint32_t now=PlatformTimeNowMs();
    const uint8_t fresh=remote.remote_online && remote.radio_sequence!=0u && now-remote.radio_source_time_ms<=REMOTE_RADIO_LEASE_MS;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    SentryPitchBegin(now);
    SentryPitchBody_s *record = &sentry_pitch_stage;
    record->radio_sequence = remote.radio_sequence;
    record->stick = remote.input.rc.rocker_l1;
    record->wire = ((uint32_t)remote.input.rc.switch_left & 3u) << 18 |
                   ((uint32_t)remote.input.rc.switch_right & 3u) << 20;
    if (fresh) record->flags |= SP_RC;
#endif
    RobotSafetySetRcOnline(fresh);
    Gimbal_Upload_Data_s feedback={0};MessageFreshness_t pose={0};
    const uint8_t pose_ok=MessageReadSnapshot(pose_sub,&feedback,sizeof(feedback),now,&pose)==MESSAGE_OK;
    (void)RobotControlFeedbackPoll(pose_ok ? &pose : NULL); // 一次汇总全部三类机构的真实反馈。
    if (!fresh)
    {
        DisableAll(1u);EstopRequest(ESTOP_REASON_RC_OFFLINE);RobotSafetyUpdate();return; // 丢无线立即全失能。
    }
    if (EstopIsLatched())
    {
        DisableAll(1u); // 重连只能解除到SAFE，不沿用断线前READY资格。
        (void)EstopClearAfterDialRelease(0u);RobotSafetyUpdate();return; // 核心故障仍由安全管理拒绝解除。
    }
    RobotSafetySnapshot_t before={0};
    if (!RobotSafetyGetSnapshot(&before) || before.fault_flags!=0u)
    {DisableAll(1u);RobotSafetyUpdate();return;} // 真实故障不能靠保持工作档自动恢复。
    const uint8_t was_ready=radio_state.armed;
    const IntegratedRcMode_s mode=IntegratedRcModeStep(&radio_state,fresh,remote.input.rc.switch_left,
        remote.input.rc.switch_right,remote.radio_sequence,remote.radio_source_time_ms,remote.gesture_switch_generation);
    const uint8_t gimbal_only = mode.motion == INTEGRATED_GIMBAL_ONLY;
    const uint8_t coupled = mode.motion == INTEGRATED_FOLLOW || mode.motion == INTEGRATED_SPIN;
    const uint8_t needs_chassis = coupled || mode.motion == INTEGRATED_CHASSIS;
    const uint8_t needs_gimbal = coupled || gimbal_only;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    // 失能也要看见收帧。记录与仲裁共用这一份数据，绝不在发布后用另一帧替换请求。
    Vision_Recv_s vision_frame = {0};
    Vision_Status_t vision = {0};
    VisionGetSnapshot(&vision_frame, &vision);
    record->rx_count = vision.rx_count;
    record->last_rx_ms = vision.last_rx_ms;
    record->crc_errors = vision.crc_error_count;
    record->tx_drops = vision.tx_drop_count;
    record->mode2_count = vision.mode2_count;
    record->wire |= vision_frame.crc16 | ((uint32_t)vision_frame.mode & 3u) << 16 |
                    ((uint32_t)mode.motion & 3u) << 22;
    if (pose_ok) record->flags |= SP_TOPIC;
    if (vision.has_valid_frame) record->flags |= SP_HAS_FRAME;
    if (vision.online) record->flags |= SP_ONLINE;
    if (mode.ready) record->flags |= SP_READY;
    if (mode.shooter) record->flags |= SP_RC_SHOOT;
    if (gimbal_only) record->flags |= SP_GIMBAL_ONLY; // 第五种运动档另记，不能占用后面的底盘许可位。
    record->request_deg = gimbal->pitch_sign * vision_frame.pitch * RAD_TO_DEG;
#endif
    if (!mode.ready) {DisableAll(0u);RobotSafetyUpdate();return;} // 保留双下计时，但不授予任何电机许可。
    if (!was_ready) RobotSafetyRequestEnable(); // 双下仅建立READY，分功能禁止仍为全禁止。
    integrated_ready_diag=1u;integrated_motion_diag=(uint8_t)mode.motion;integrated_shooter_diag=mode.shooter;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    INS_Control_Snapshot_s vision_ins={0};
    const uint8_t vision_pose_ok=INSGetControlSnapshot(&vision_ins) && vision_ins.valid &&
        vision_ins.sequence!=0u && now-vision_ins.timestamp_ms<=pose_max_age &&
        isfinite(vision_ins.yaw_total_rad) && isfinite(vision_ins.pitch_rad);
    // SP 指令沿 IMU 方向，而软件上限沿物理抬头方向，不能直接比较两者。
    const float seed_pitch_deg = vision_ins.pitch_rad * RAD_TO_DEG;
    const float actual_deg = gimbal->pitch_sign * seed_pitch_deg;
    const uint8_t valid_pose = vision_pose_ok && isfinite(actual_deg) && actual_deg >= config.pitch_min_deg;
    const uint8_t above = valid_pose && actual_deg > config.pitch_max_deg;
    if (!was_ready || mode.motion != last_motion || !valid_pose || !pose_ok)
        vision_resume_after_rx_count = vision.rx_count; // 不复用失能、切档或没有姿态时收到的旧帧。
    const VisionControlInput_s visual_input={.online=(uint8_t)(vision.online && vision.has_valid_frame),
        .mode=vision_frame.mode,.last_rx_ms=vision.last_rx_ms,.now_ms=now,
        .max_age_ms=VISION_CONTROL_MAX_AGE_MS,.yaw=vision_frame.yaw,.yaw_vel=vision_frame.yaw_vel,
        .yaw_acc=vision_frame.yaw_acc,.pitch=vision_frame.pitch,.pitch_vel=vision_frame.pitch_vel,
        .pitch_acc=vision_frame.pitch_acc,.limits=&vision_limits};
    VisionControlGimbalCommand_s vision_command={0};
    uint8_t trajectory_axes = 0u; // 手动、刚接管、超时和越界回程都默认只发角度。
    // 先按原范围校验完整指令。只有实测越过上端、目标严格在上端以内时才允许回程。
    const uint8_t legal_frame = VisionControlBuildGimbalCommand(&visual_input, &vision_command);
    const uint8_t inward = legal_frame && gimbal->pitch_sign * vision_command.pitch < config.pitch_max_deg;
    // 只有联动档允许视觉接管。仅云台档即使收到新帧也只采用遥控输入。
    const uint8_t after_gate = vision.rx_count != vision_resume_after_rx_count;
    const uint8_t vision_selected = coupled && pose_ok && valid_pose && legal_frame &&
        after_gate && (!above || inward);
    if (after_gate) record->flags |= SP_AFTER_GATE;
    if (above && !vision_selected)
        vision_resume_after_rx_count = vision.rx_count; // 拒绝的端点帧不能在回到范围后突然接管。
    // 越界请求虽不能接管，也不能因此落回右上手动发射。
    if (above && coupled && (vision_was_selected || (vision.has_valid_frame && vision_frame.mode != 0u)))
        pitch_return_inhibit = 1u;
    else if (valid_pose && !above && pose_ok && !mode.shooter && visual_input.online &&
             vision_frame.mode == 0u && now - vision.last_rx_ms <= VISION_CONTROL_MAX_AGE_MS)
        pitch_return_inhibit = 0u; // 只有回到范围且显式释放后，后来的新请求才能重新走原来的许可链。
    const uint8_t block_shooter = BlockShooter(&vision, &visual_input, vision_selected,
                                              remote.radio_sequence, mode.shooter);
    if (vision_pose_ok && isfinite(actual_deg))
    {
        record->decision_deg = actual_deg;
        record->flags |= SP_DECISION;
    }
    if (legal_frame) record->flags |= SP_LEGAL;
    if (vision_selected) record->flags |= SP_SELECTED;
    if (above) record->flags |= SP_ABOVE;
    if (pitch_return_inhibit) record->flags |= SP_INHIBIT; // 这个记录位只表示越过上限后的回程保护。
    if (vision_selected!=vision_was_selected)
    {
        ClearMotion();RobotStopCommissioningFriction(); // 切源时撤销旧云台积分目标和旧发射参考。
        vision_target_valid=0u;
    }
    vision_was_selected=vision_selected;
    integrated_vision_selected_diag=vision_selected;
    integrated_vision_mode_diag=vision_selected ? vision_frame.mode : 0u;
#else
    const uint8_t vision_selected=0u;
    const uint8_t block_shooter=0u;
#endif
    if (mode.motion!=last_motion) ClearMotion(); // 模式切换先撤销旧参考系和积分目标。
    last_motion=mode.motion;
    uint32_t wanted=0u;
    if (needs_chassis) wanted|=ROBOT_CONTROL_CHASSIS;
    if (needs_gimbal) wanted|=ROBOT_CONTROL_GIMBAL;
    const uint8_t shooter_on = !block_shooter && (vision_selected || mode.shooter);
    const uint8_t idle=!wanted && !shooter_on;
    // 切入调试档立即撤销发射驱动，不能为了延续上一档的主动制动而申请发射许可。
    if (idle || gimbal_only || block_shooter) RobotStopCommissioningFriction();
    else if (CommissioningFrictionExternalNeedsPermit(shooter_on)) wanted|=ROBOT_CONTROL_SHOOTER;
    const RobotSafetyControlInputs_t inputs={.mode=vision_selected ? ROBOT_CONTROL_ASSIST : ROBOT_CONTROL_MANUAL,
        .manual={remote.radio_source_time_ms,REMOTE_RADIO_LEASE_MS,1u},
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
        .aim={vision.last_rx_ms,VISION_CONTROL_MAX_AGE_MS,vision_selected},
        .vision_fire_requested=(uint8_t)(vision_selected && !block_shooter && vision_frame.mode==2u),
#endif
        .blocked_functions=ROBOT_CONTROL_ALL&~wanted};
    if (!RobotSafetyPublishControlInputs(&inputs)) {RobotStopCommissioningIntegratedCommand();return;}
    RobotSafetyUpdate();
    RobotSafetySnapshot_t safety={0};RobotControlPermits_t permits={0};uint8_t active=0u;
    if (!RobotSafetyGetSnapshot(&safety) || !RobotSafetyGetOutputPermitsForGeneration(now,safety.control_generation,&permits,&active) ||
        !active || permits.fire_allowed ||
        (vision_selected && permits.gimbal_source!=ROBOT_CONTROL_SOURCE_VISION))
    {RobotStopCommissioningIntegratedCommand();return;}
    integrated_functions_diag=permits.functions; // READY且此值为0表示整车准备但全部失能。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    record->wire |= (permits.functions & 7u) << 24; // 底盘、云台、发射分别占一位。
#endif
    StdCmdManualIntent_t intent={0};INS_Control_Snapshot_s ins={0};
    // 每档只检查本档所需的运动许可。仅云台不能依赖底盘已经获准。
    uint8_t motion_valid=(needs_chassis || needs_gimbal) &&
        (permits.functions&(wanted&~ROBOT_CONTROL_SHOOTER))==(wanted&~ROBOT_CONTROL_SHOOTER) &&
        StdCmdAdaptRemote(manual->map,&remote,now,&intent)==STD_CMD_OK;
    if (needs_gimbal && (!pose_ok || !INSGetControlSnapshot(&ins) || !ins.valid || ins.sequence==0u ||
        now-ins.timestamp_ms>pose_max_age || (mode.motion==INTEGRATED_SPIN && !feedback.heading_relative_valid))) motion_valid=0u;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    if (vision_selected && (!isfinite(ins.yaw_total_rad) || !isfinite(ins.pitch_rad))) motion_valid=0u;
#endif
    VehicleManualState_s pending=planner;VehicleManualOutput_s target={0};
    if (motion_valid)
    {
        const VehicleManualInput_s input={.vx_m_s=intent.axis[STD_CMD_VX],.vy_m_s=intent.axis[STD_CMD_VY],
            .yaw_stick=needs_gimbal && !vision_selected ? -remote.input.rc.rocker_l_ : 0,
            .pitch_stick=needs_gimbal && !vision_selected ? remote.input.rc.rocker_l1 : 0,
            .yaw_deg=gimbal->yaw_sign*ins.yaw_total_rad*RAD_TO_DEG,.pitch_deg=gimbal->pitch_sign*ins.pitch_rad*RAD_TO_DEG,
            .big_raw_deg=pose_ok ? (float)feedback.yaw_motor_single_round_angle : 0.0f,.now_ms=now,.generation=safety.control_generation,
            .mode=gimbal_only ? VEHICLE_PLAN_GIMBAL_ONLY :
                  mode.motion==INTEGRATED_CHASSIS ? VEHICLE_PLAN_CHASSIS :
                  mode.motion==INTEGRATED_SPIN ? VEHICLE_PLAN_SPIN : VEHICLE_PLAN_FOLLOW,
            .requested_wz_rad_s=mode.motion==INTEGRATED_SPIN ? 3.14159265f : intent.axis[STD_CMD_WZ],
            .heading_relative_deg=feedback.heading_relative_deg};
        if (!VehicleManualPlanStep(&pending,&config,&input,&target)) {RobotStopCommissioningIntegratedCommand();return;}
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
        if (vision_selected)
        {
            if (!vision_target_valid || vision_target_generation!=safety.control_generation)
            {
                // 使用刚才检查范围的同一帧姿态，避免两次读取之间越过边界。
                vision_yaw_target_deg=vision_ins.yaw_total_rad*RAD_TO_DEG;
                // 只夹住实测起点，不截断非法请求，也不在每次收帧时把目标推回上限。
                vision_pitch_target_deg = above ? gimbal->pitch_sign * config.pitch_max_deg : seed_pitch_deg;
                vision_target_time_ms=now;vision_target_generation=safety.control_generation;vision_target_valid=1u;
            }
            const uint32_t dt_ms=now-vision_target_time_ms;
            vision_target_time_ms=now;
            if (dt_ms>INTEGRATED_VISION_MAX_STEP_MS || dt_ms>manual->max_dt_ms)
            {RobotStopCommissioningIntegratedCommand();return;}
            // SP yaw为单圈角，选择离当前枪口最近的等价圈；pitch先保持IMU单位再换为物理方向。
            const float goal_yaw=vision_yaw_target_deg+remainderf(vision_command.yaw-vision_yaw_target_deg,360.0f);
            const float dt_s=(float)dt_ms*0.001f;
            if (!above) // 上端回程不跟随新的视觉偏航，也不允许较浅的回程请求把目标反推向上。
                vision_yaw_target_deg=StepToward(vision_yaw_target_deg,goal_yaw,INTEGRATED_VISION_YAW_RATE_DPS*dt_s);
            if (!above || gimbal->pitch_sign * (vision_command.pitch - vision_pitch_target_deg) < 0.0f)
                vision_pitch_target_deg=StepToward(vision_pitch_target_deg,vision_command.pitch,INTEGRATED_VISION_PITCH_RATE_DPS*dt_s);
            // 限速时板内目标还没到达视觉给的位置。该轴只用实际规划角，不能提前用终点处的导数。
            if (tracking_last_step && vision_frame.mode == 1u && dt_ms != 0u && !above &&
                now - vision.last_rx_ms <= GIMBAL_TRAJECTORY_MAX_AGE_MS)
            {
                if (vision_yaw_target_deg == goal_yaw) // StepToward 到达时原样返回目标。
                    trajectory_axes |= GIMBAL_TRAJECTORY_YAW;
                if (vision_pitch_target_deg == vision_command.pitch &&
                    vision_command.pitch > vision_limits.pitch_min_deg && vision_command.pitch < vision_limits.pitch_max_deg &&
                    actual_deg > config.pitch_min_deg && actual_deg < config.pitch_max_deg)
                    trajectory_axes |= GIMBAL_TRAJECTORY_PITCH; // 目标和实测都须在行程内部。
            }
            tracking_last_step = vision_frame.mode == 1u && !above;
            target.yaw_deg=gimbal->yaw_sign*vision_yaw_target_deg; // 与目标速度一样换到物理左转为正。
            target.pitch_deg=gimbal->pitch_sign*vision_pitch_target_deg;
            pending.output.yaw_deg=target.yaw_deg;pending.output.pitch_deg=target.pitch_deg;
        }
#endif
    }
    else ClearMotion(); // 姿态暂不可用时不给半套运动目标，发射仍独立检查自身许可。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    if (vision_selected && !motion_valid) {RobotStopCommissioningIntegratedCommand();return;}
#endif
    const PlatformIrqState_t saved=PlatformIrqSaveAndDisable(); // 最终复核与整车提交共用同一个中断屏蔽窗口。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    Vision_Recv_s latest_frame={0};Vision_Status_t latest_vision={0};
    // 人工发射和制动也要复读，防止刚收到跟踪帧却仍提交本拍算好的旧驱动。
    uint8_t vision_latest_ok = 1u;
    if (vision_selected || (wanted & ROBOT_CONTROL_SHOOTER))
    {
        VisionGetSnapshot(&latest_frame, &latest_vision);
        if (vision_selected)
            vision_latest_ok = latest_vision.online && latest_vision.has_valid_frame &&
                latest_vision.rx_count == vision.rx_count && latest_vision.last_rx_ms == vision.last_rx_ms &&
                latest_frame.mode == vision_frame.mode; // 必须仍是最初通过选源的同一帧。
        else
            vision_latest_ok = latest_vision.request_count == vision.request_count; // 人工提交前不能插入跟踪请求。
    }
    if (!vision_latest_ok)
    {
        manual_release_after_sequence = remote.radio_sequence; // 即使下拍就是释放帧，也不能恢复旧右上请求。
        record->flags |= SP_REVOKED; // 收帧在两次检查之间变化，不能把本拍选择当作实际接管。
        ClearMotion();RobotStopCommissioningFriction();
        (void)RobotSafetyPublishControlInputs(NULL);
        PlatformIrqRestore(saved);RobotSafetyUpdate();
        return; // 采样与提交之间收到mode 0或断线，只跳过本拍；下拍仍可回遥控。
    }
#endif
    const uint32_t publish=PlatformTimeNowMs();
    uint8_t ok=RemoteControlRecoveryStillValid(&remote,publish);
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    ok=(uint8_t)(ok && vision_latest_ok && (!vision_selected || publish-vision.last_rx_ms<=VISION_CONTROL_MAX_AGE_MS));
#endif
    uint32_t source=0u,max_age=0u;
    if (ok && motion_valid)
    {
        ok=MotionLease(&intent,&pose,needs_gimbal,publish,&source,&max_age) &&
            (!needs_gimbal || MessageSnapshotSourceIsCurrent(ROBOT_TOPIC_GIMBAL_FEEDBACK,pose.sequence,publish)) &&
            RobotSafetyGetOutputPermitsForGeneration(publish,safety.control_generation,&permits,&active) && active &&
            (permits.functions&(wanted&~ROBOT_CONTROL_SHOOTER))==(wanted&~ROBOT_CONTROL_SHOOTER) &&
            (!vision_selected || permits.gimbal_source==ROBOT_CONTROL_SOURCE_VISION);
        const Chassis_Ctrl_Cmd_s chassis={.vx=target.vx_m_s*1000.0f,.vy=-target.vy_m_s*1000.0f,
            .wz=target.wz_rad_s*RAD_TO_DEG,.chassis_mode=CHASSIS_NO_FOLLOW,.safety_generation=safety.control_generation};
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
        if (publish - vision.last_rx_ms > GIMBAL_TRAJECTORY_MAX_AGE_MS)
            trajectory_axes = 0u; // 计算跨过了导数期限，未过期的角度仍可使用。
#endif
        const Gimbal_Ctrl_Cmd_s aim = {
            .yaw = target.yaw_deg,
            .pitch = gimbal->pitch_sign * target.pitch_deg,
            .gimbal_mode = GIMBAL_GYRO_MODE,
            .safety_generation = safety.control_generation,
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
            // 和角度一起发布，按本拍实际采用的来源区分。仅有缓存或处在联动档都不代表已接管。
            .pitch_sampled = vision_selected,
            .trajectory_axes = trajectory_axes,
            .yaw_vel = (trajectory_axes & GIMBAL_TRAJECTORY_YAW) ? vision_command.yaw_vel : 0.0f,
            .yaw_acc = (trajectory_axes & GIMBAL_TRAJECTORY_YAW) ? vision_command.yaw_acc : 0.0f,
            .pitch_vel = (trajectory_axes & GIMBAL_TRAJECTORY_PITCH) ? vision_command.pitch_vel : 0.0f,
            .pitch_acc = (trajectory_axes & GIMBAL_TRAJECTORY_PITCH) ? vision_command.pitch_acc : 0.0f,
#endif
        };
        if (ok && needs_chassis)
            ok=MessagePublishAtBounded(chassis_pub,&chassis,source,source,publish,MESSAGE_CLOCK_LOCAL,max_age)==MESSAGE_OK;
        else if (!needs_chassis)
            (void)MessagePublisherInvalidate(chassis_pub); // 撤销上一档的话题，不发仍可能让底盘带力的零速命令。
        if (ok && needs_gimbal)
        {
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
            const uint32_t aim_source=vision_selected ? vision.last_rx_ms : source;
            const uint32_t aim_age=vision_selected ? VISION_CONTROL_MAX_AGE_MS : max_age;
#else
            const uint32_t aim_source=source,aim_age=max_age;
#endif
            ok=MessagePublishAtBounded(gimbal_pub,&aim,aim_source,aim_source,publish,MESSAGE_CLOCK_LOCAL,aim_age)==MESSAGE_OK;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
            if (ok)
            {
                record->generation = aim.safety_generation;
                record->published_deg = target.pitch_deg;
                record->flags |= SP_PUBLISHED;
            }
#endif
        }
        else if (!needs_gimbal) (void)MessagePublisherInvalidate(gimbal_pub); // 仅底盘模式不发布保持云台的命令。
        if (ok) planner=pending; // 本档需要的命令都发布成功后才保留积分状态。
    }
    if (ok && (wanted&ROBOT_CONTROL_SHOOTER) && (permits.functions&ROBOT_CONTROL_SHOOTER))
    {
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
        if (vision_selected) ok=CommissioningFrictionExternalVisionStep(&remote,vision_frame.mode,safety.control_generation);
        else
#endif
            ok=CommissioningFrictionExternalStep(&remote,mode.shooter,safety.control_generation);
    }
    else if (ok && (wanted&ROBOT_CONTROL_SHOOTER)) CommissioningFrictionExternalSuspend(); // 切档接管等待不误报长调用间隔。
    else if (!(wanted&ROBOT_CONTROL_SHOOTER)) RobotStopCommissioningFriction(); // 不给任何未选中的发射驱动。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    vision_offer.generation = safety.control_generation;
    vision_offer.source_ms = source; // 使用原始遥控、反馈的剩余时间，不用视觉收帧时间延长。
    vision_offer.max_age_ms = max_age;
    vision_offer.published_ms = publish;
    vision_offer.eligible = ok && coupled && valid_pose && motion_valid; // 含合法的手动联动，允许上位机发来第一帧。
    if (!ok) record->flags |= SP_REVOKED;
#endif
    if (!ok) DisableAll(1u); // 来源或任一提交失败同时撤销整车旧目标。
    PlatformIrqRestore(saved);
    if (!ok) RobotSafetyUpdate();
}
