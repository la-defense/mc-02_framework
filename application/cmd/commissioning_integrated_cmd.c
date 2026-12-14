/** @file commissioning_integrated_cmd.c
 * @brief 整车唯一人工仲裁入口，双下准备后按开关矩阵选择运动和发射。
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
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
#include "master_process.h"
#include "vision_control.h"
#define VISION_GIMBAL_GAP_HOLD_MS 300u // 120 ms后目标不再跟踪，最多到300 ms只保持云台姿态。
#define VISION_SHOOTER_MAX_AGE_MS 300u // 发射沿用最近的 mode 1/2 到链路断线；新 mode 0 仍立即停止。
#define VISION_PITCH_TRACK_SPEED_DPS 120.0f // 跟踪目标每秒最多改变 120°，比回中位的 40°/s 更快。
#define VISION_PITCH_TRACK_ACCEL_DPS2 600.0f // 突变目标先增减速，不把单帧跳角直接交给 pitch 电机。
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
volatile uint8_t integrated_motion_diag,integrated_ready_diag,integrated_shooter_diag;
volatile uint32_t integrated_functions_diag;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
static VisionControlLimits_s vision_limits;
static uint32_t vision_last_tx_ms;
static uint8_t last_vision_selected;
static uint8_t vision_hold_started;
static uint8_t vision_hold_blocked; // 间隙保持提交失败后，必须等新合法帧才可再接管。
static uint32_t vision_last_accepted_ms,vision_last_accepted_rx_count; // 非有限数值等无效帧不能延长保持和发射期限。
static float vision_hold_yaw_deg,vision_hold_pitch_deg; // 第一拍的真实姿态，后续不随重力下落改写目标。
static uint8_t vision_idle_yaw_started; // 上位机无目标的全零 mode0，yaw 与 pitch 只在首次接管时取一次。
static float vision_idle_yaw_deg,vision_idle_pitch_deg;
static VisionPitchSlew_s vision_pitch_slew; // 仅视觉非空目标使用；空目标或断流后重新从实测角度起步。
volatile uint8_t integrated_vision_mode_diag;
volatile uint8_t integrated_vision_gap_hold_diag; // 1 表示目标已过期或数值无效，云台只保持当前姿态。
volatile uint32_t integrated_commit_park_count_diag; // DAP 只读累计本拍撤销目标、等待新输入的次数。
volatile uint32_t integrated_precommit_functions_diag; // 最终复核前取得的功能许可位。
volatile uint8_t integrated_commit_last_failure_diag; // 最后一次失败发生在本拍的哪一步。
// 上位机先等第一份姿态才发命令；首次回包不能依赖已收到视觉帧。
static void SendVisionStatus(uint32_t now)
{
    if (!vision_last_tx_ms || (uint32_t)(now-vision_last_tx_ms)>=5u)
    {
        vision_last_tx_ms=now;
        VisionSend();
    }
}
// 原版 standard_mpc 没有目标时发送全零 mode0；与非零 mode0 目标分开处理。
static uint8_t VisionFrameIsEmptyTarget(const Vision_Recv_s *frame)
{
    return (uint8_t)(frame->mode==0u && frame->yaw==0.0f && frame->yaw_vel==0.0f &&
        frame->yaw_acc==0.0f && frame->pitch==0.0f && frame->pitch_vel==0.0f &&
        frame->pitch_acc==0.0f);
}
// 三种 mode 都允许云台；全零 mode0 仍检查帧与机械范围，随后固定当前 yaw。
static uint8_t ReadVision(uint32_t now,Vision_Status_t *status,VisionControlGimbalCommand_s *aim,
    uint8_t *empty_target)
{
    Vision_Recv_s frame={0};
    *empty_target=0u;
    VisionGetSnapshot(&frame,status);
    if (!status->online || !status->has_valid_frame || now-status->last_rx_ms>VISION_CONTROL_AIM_MAX_AGE_MS)
        return 0u;
    const float requested_pitch_deg=frame.pitch*RAD_TO_DEG+vision_limits.pitch_zero_offset_deg;
    if (!isfinite(requested_pitch_deg)) return 0u; // NaN 或换算溢出的角度不能交给电机。
    const float limited_pitch_deg=fminf(vision_limits.pitch_max_deg,
        fmaxf(vision_limits.pitch_min_deg,requested_pitch_deg)); // pitch 到机械边界后，yaw 仍跟随本帧目标。
    // 通用视觉换算器的 mode 1/2 表示可跟踪；这里把 mode 0 的云台部分按 mode 1 检查。
    const VisionControlInput_s input={.online=1u,.mode=frame.mode==0u ? 1u : frame.mode,.last_rx_ms=status->last_rx_ms,
        .now_ms=now,.max_age_ms=VISION_CONTROL_AIM_MAX_AGE_MS,.limits=&vision_limits,
        .yaw=frame.yaw,.yaw_vel=frame.yaw_vel,.yaw_acc=frame.yaw_acc,
        .pitch=(limited_pitch_deg-vision_limits.pitch_zero_offset_deg)/RAD_TO_DEG,
        .pitch_vel=frame.pitch_vel,.pitch_acc=frame.pitch_acc};
    if (!VisionControlBuildGimbalCommand(&input,aim)) return 0u;
    *empty_target=VisionFrameIsEmptyTarget(&frame);
    return 1u;
}
// 三项来源都有效才给视觉目标；发布时保留最早到期点。
static uint8_t VisionAimLease(const RemoteControlSnapshot_s *remote,const Vision_Status_t *vision,
    const MessageFreshness_t *pose,uint32_t now,uint32_t *source,uint32_t *max_age)
{
    const uint32_t ages[3]={now-remote->radio_source_time_ms,now-vision->last_rx_ms,now-pose->source_time_ms};
    const uint32_t limits[3]={REMOTE_RADIO_LEASE_MS,VISION_CONTROL_AIM_MAX_AGE_MS,
        pose->source_max_age_ms ? pose->source_max_age_ms : pose_max_age};
    if (ages[0]>limits[0] || ages[1]>limits[1] || ages[2]>limits[2] ||
        now-pose->published_time_ms>pose_max_age) return 0u;
    uint32_t oldest=0u,remaining=UINT32_MAX;
    for (unsigned i=0u;i<3u;++i)
    {
        if (ages[i]>ages[oldest]) oldest=i;
        if (limits[i]-ages[i]<remaining) remaining=limits[i]-ages[i];
    }
    const uint32_t published_remaining=pose_max_age-(now-pose->published_time_ms);
    if (published_remaining<remaining) remaining=published_remaining;
    *source=oldest==0u ? remote->radio_source_time_ms : oldest==1u ? vision->last_rx_ms : pose->source_time_ms;
    *max_age=ages[oldest]+remaining;
    return *max_age!=0u;
}
#endif
// 失去来源或发布失败时不能把部分目标留给另一个机构。
static void ClearMotion(void)
{
    if (chassis_pub) (void)MessagePublisherInvalidate(chassis_pub);
    if (gimbal_pub) (void)MessagePublisherInvalidate(gimbal_pub);
    memset(&planner,0,sizeof(planner)); // 下一次获准时从实际姿态和零底盘速度开始。
}
static void DisableAll(uint8_t forget_ready)
{
    RobotSafetyRequestDisable(); // 先使所有排队电机参考的旧代际失效。
    (void)RobotSafetyPublishControlInputs(NULL);
    ClearMotion();RobotStopCommissioningFriction(); // 整车构建中此函数只停止发射本身，不覆盖全局来源。
    if (forget_ready) memset(&radio_state,0,sizeof(radio_state)); // 失联和故障后必须重新双下。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
    vision_hold_started=0u; // 再次接管要从新姿态建立短间隙保持目标。
    vision_last_accepted_ms=vision_last_accepted_rx_count=0u; // 失能后不能用旧视觉帧重新取得保持资格。
    vision_idle_yaw_started=0u; // 失能后不能沿用旧的空目标 yaw。
    VisionPitchSlewReset(&vision_pitch_slew); // 失能后也不能沿用上次跟踪速度。
#endif
    integrated_ready_diag=integrated_motion_diag=integrated_shooter_diag=0u;integrated_functions_diag=0u;
}
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
/* 最终复核或提交失败时先撤销全部目标，下轮重新取样；不把单次失败当作人工失能。 */
static void ParkAfterFailedCommit(const RemoteControlSnapshot_s *remote)
{
    ClearMotion(); // 已发布的底盘、云台参考都不能借旧帧继续执行。
    RobotStopCommissioningFriction(); // 本轮发射来源也随之停止。
    const RobotSafetyControlInputs_t idle={.mode=ROBOT_CONTROL_MANUAL,
        .manual={remote->radio_source_time_ms,REMOTE_RADIO_LEASE_MS,1u},
        .blocked_functions=ROBOT_CONTROL_ALL}; // 保留本轮无线期限，但不允许任何执行器。
    if (!RobotSafetyPublishControlInputs(&idle))
    {
        DisableAll(1u); // 连全禁止来源都不能提交时，仍走原有失能路径。
        return;
    }
    integrated_functions_diag=0u;
    integrated_shooter_diag=0u;
    ++integrated_commit_park_count_diag; // 现场可核对是否因短暂重采样而停过一次。
}
#endif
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
        .pitch_min_deg=g->gimbal_offset.pitch_min_angle, // 物理下限−35度。
        .pitch_max_deg=g->gimbal_offset.pitch_max_angle, // 物理上限+25度。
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
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
    VisionPitchSlewReset(&vision_pitch_slew); // 再初始化时也从下一份实测姿态开始。
    vision_limits=(VisionControlLimits_s){.configured=1u,.yaw_constraint=VISION_YAW_CONTINUOUS,
        .yaw_min_deg=0.0f,.yaw_max_deg=0.0f,.pitch_zero_offset_deg=0.0f,
        .pitch_min_deg=g->pitch_sign>0 ? c.pitch_min_deg : -c.pitch_max_deg,
        .pitch_max_deg=g->pitch_sign>0 ? c.pitch_max_deg : -c.pitch_min_deg}; // 上位机沿用MCU原始pitch符号。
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
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
    SendVisionStatus(now); // 即使还没有下行帧，也让原样standard_mpc取得第一份姿态。
    Vision_Status_t vision_status={0};
    VisionControlGimbalCommand_s vision_aim={0};
    uint8_t vision_idle=0u;
    const uint8_t vision_selected=ReadVision(now,&vision_status,&vision_aim,&vision_idle);
    if (!vision_selected || vision_idle) VisionPitchSlewReset(&vision_pitch_slew);
    const uint8_t vision_mode=vision_selected ? vision_status.mode : 0u;
    if (vision_selected)
    {
        vision_hold_blocked=0u; // 新鲜且字段有限的目标才清除上次保持失败的禁止。
        vision_last_accepted_ms=vision_status.last_rx_ms; // 保持时限从这份可用目标算起。
        vision_last_accepted_rx_count=vision_status.rx_count; // 比对帧序号，防止同一毫秒内的新无效帧续发射。
    }
    const uint32_t vision_age_ms=now-vision_status.last_rx_ms;
    const uint8_t vision_gap_hold=(uint8_t)(!vision_selected &&
        !vision_hold_blocked && vision_last_accepted_rx_count!=0u &&
        now-vision_last_accepted_ms<=VISION_GIMBAL_GAP_HOLD_MS);
    // 没有新帧或新帧数值无效时，都从上一份可用目标开始计时，最多保持 300 ms。
    // 遥控在线时所有档位都保留这段云台保持，底盘仍按遥控运行；超过300 ms再回人工云台。
    const uint8_t vision_context=(uint8_t)(vision_selected || vision_gap_hold); // 间隙里不反复切换来源和回中起点。
    const uint8_t vision_shooter_hold=(uint8_t)(vision_selected ? vision_mode>=1u :
        vision_gap_hold && vision_status.online && vision_status.has_valid_frame &&
        vision_status.rx_count==vision_last_accepted_rx_count &&
        (vision_status.mode==1u || vision_status.mode==2u) &&
        vision_age_ms<=VISION_SHOOTER_MAX_AGE_MS); // 只保留最近有效的 mode 1/2；断线或新 mode 0 不送料。
    if (!vision_gap_hold) vision_hold_started=0u; // 新帧或人工档位结束上一段保持。
    if (!vision_context || (vision_selected && !vision_idle))
        vision_idle_yaw_started=0u; // 新目标或人工接管后，下次空目标要从新位置锁 yaw。
    integrated_vision_gap_hold_diag=vision_gap_hold;
    integrated_vision_mode_diag=vision_selected ? (uint8_t)(vision_mode+1u) : 0u; // 1表示mode0，2/3表示跟踪/供弹。
#endif
    const uint8_t fresh=remote.remote_online && remote.radio_sequence!=0u && now-remote.radio_source_time_ms<=REMOTE_RADIO_LEASE_MS;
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
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
    if (vision_selected) radio_state.armed=1u; // 新鲜合法帧可直接取得READY资格；无线失联仍清零。
#endif
    IntegratedRcMode_s mode=IntegratedRcModeStep(&radio_state,fresh,remote.input.rc.switch_left,
        remote.input.rc.switch_right,remote.radio_sequence,remote.radio_source_time_ms,remote.gesture_switch_generation);
    if (!mode.ready) {DisableAll(0u);RobotSafetyUpdate();return;} // 保留双下计时，但不授予任何电机许可。
    if (!was_ready) RobotSafetyRequestEnable(); // 双下仅建立READY，分功能禁止仍为全禁止。
    integrated_ready_diag=1u;integrated_motion_diag=(uint8_t)mode.motion;integrated_shooter_diag=mode.shooter;
    if (mode.motion!=last_motion
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
        || vision_context!=last_vision_selected
#endif
        ) ClearMotion(); // 人工／视觉切换先撤销旧参考系和积分目标。
    last_motion=mode.motion;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
    last_vision_selected=vision_context;
#endif
    uint32_t wanted=0u;
    if (mode.motion!=INTEGRATED_IDLE && mode.motion!=INTEGRATED_GIMBAL_ONLY)
        wanted|=ROBOT_CONTROL_CHASSIS;
    if (mode.motion==INTEGRATED_FOLLOW || mode.motion==INTEGRATED_SPIN ||
        mode.motion==INTEGRATED_GIMBAL_ONLY) wanted|=ROBOT_CONTROL_GIMBAL;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
    if (vision_selected)
    {
        wanted&=~(uint32_t)ROBOT_CONTROL_GIMBAL; // mode0/1/2都先覆盖人工云台来源。
        mode.shooter=0u; // 自动模式不沿用右上档位与拨轮的发射请求。
        wanted|=ROBOT_CONTROL_GIMBAL; // mode 0 收到合法帧就请求云台许可，并先执行抬升。
        if (vision_shooter_hold) mode.shooter=1u; // mode 1/2 才允许摩擦轮。
    }
    else if (vision_gap_hold)
    {
        wanted|=ROBOT_CONTROL_GIMBAL; // 只保留云台保持许可，不执行已过期的视觉目标。
        mode.shooter=vision_shooter_hold; // 120～300 ms内维持 mode 1/2 的发射，断线或 mode 0 立即停止。
    }
#endif
    const uint8_t idle=!wanted && !mode.shooter;
    if (idle
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
        || (vision_context && !vision_shooter_hold)
#endif
        ) RobotStopCommissioningFriction(); // mode 0 或视觉断线立即撤销自动发射，不借旧许可继续转。
    else if (CommissioningFrictionExternalNeedsPermit(mode.shooter)) wanted|=ROBOT_CONTROL_SHOOTER;
    const RobotSafetyControlInputs_t inputs={.mode=ROBOT_CONTROL_MANUAL,
        .manual={remote.radio_source_time_ms,REMOTE_RADIO_LEASE_MS,1u},.blocked_functions=ROBOT_CONTROL_ALL&~wanted};
    if (!RobotSafetyPublishControlInputs(&inputs)) {RobotStopCommissioningIntegratedCommand();return;}
    RobotSafetyUpdate();
    RobotSafetySnapshot_t safety={0};RobotControlPermits_t permits={0};uint8_t active=0u;
    if (!RobotSafetyGetSnapshot(&safety) || !RobotSafetyGetOutputPermitsForGeneration(now,safety.control_generation,&permits,&active) ||
        !active || permits.fire_allowed)
    {RobotStopCommissioningIntegratedCommand();return;}
    integrated_functions_diag=permits.functions; // READY且此值为0表示整车准备但全部失能。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
    integrated_precommit_functions_diag=permits.functions; // 即使随后退让，也保留本拍原本得到的许可。
#endif
    StdCmdManualIntent_t intent={0};INS_Control_Snapshot_s ins={0};
    const uint8_t needs_gimbal=(wanted&ROBOT_CONTROL_GIMBAL)!=0u;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
    const uint8_t manual_gimbal=(uint8_t)(needs_gimbal && !vision_context);
#else
    const uint8_t manual_gimbal=needs_gimbal;
#endif
    uint8_t motion_valid=((wanted&ROBOT_CONTROL_CHASSIS) || manual_gimbal) &&
        (permits.functions&(wanted&~ROBOT_CONTROL_SHOOTER))==(wanted&~ROBOT_CONTROL_SHOOTER) &&
        StdCmdAdaptRemote(manual->map,&remote,now,&intent)==STD_CMD_OK;
    if ((manual_gimbal || ((wanted&ROBOT_CONTROL_CHASSIS) && mode.motion!=INTEGRATED_CHASSIS)) &&
        (!pose_ok || !INSGetControlSnapshot(&ins) || !ins.valid || ins.sequence==0u ||
        now-ins.timestamp_ms>pose_max_age || (mode.motion==INTEGRATED_SPIN && !feedback.heading_relative_valid))) motion_valid=0u;
    VehicleManualState_s pending=planner;VehicleManualOutput_s target={0};
    if (motion_valid)
    {
        const VehicleManualInput_s input={.vx_m_s=intent.axis[STD_CMD_VX],.vy_m_s=intent.axis[STD_CMD_VY],
            .yaw_stick=manual_gimbal ? -remote.input.rc.rocker_l_ : 0,.pitch_stick=manual_gimbal ? remote.input.rc.rocker_l1 : 0,
            .yaw_deg=gimbal->yaw_sign*ins.yaw_total_rad*RAD_TO_DEG,.pitch_deg=gimbal->pitch_sign*ins.pitch_rad*RAD_TO_DEG,
            .big_raw_deg=pose_ok ? (float)feedback.yaw_motor_single_round_angle : 0.0f,.now_ms=now,.generation=safety.control_generation,
            .mode=mode.motion==INTEGRATED_CHASSIS ? VEHICLE_PLAN_CHASSIS :
                mode.motion==INTEGRATED_SPIN ? VEHICLE_PLAN_SPIN :
                mode.motion==INTEGRATED_GIMBAL_ONLY ? VEHICLE_PLAN_GIMBAL_ONLY : VEHICLE_PLAN_FOLLOW,
            .requested_wz_rad_s=mode.motion==INTEGRATED_SPIN ? 3.14159265f : intent.axis[STD_CMD_WZ],
            .heading_relative_deg=feedback.heading_relative_deg,
            .hold_pitch_at_center=(uint8_t)(manual_gimbal && !feedback.startup_complete)};
        if (!VehicleManualPlanStep(&pending,&config,&input,&target)) {RobotStopCommissioningIntegratedCommand();return;}
    }
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
    else if (vision_context && !(wanted&ROBOT_CONTROL_CHASSIS))
        (void)MessagePublisherInvalidate(chassis_pub); // 只等视觉云台时，不在两次发布之间短暂撤销云台话题。
#endif
    else ClearMotion(); // 人工运动需要的姿态失效时，不保留半套目标。
    const PlatformIrqState_t saved=PlatformIrqSaveAndDisable(); // 发布运动和提交发射之间不处理新的模式切换。
    const uint32_t publish=PlatformTimeNowMs();
    uint8_t ok=RemoteControlRecoveryStillValid(&remote,publish);
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
    uint8_t failure_stage=ok ? 0u : 1u; // 1：本拍无线快照在最终提交前已变。
#endif
    uint32_t source=0u,max_age=0u;
    if (ok && motion_valid)
    {
        ok=MotionLease(&intent,&pose,mode.motion!=INTEGRATED_CHASSIS,publish,&source,&max_age) &&
            (mode.motion==INTEGRATED_CHASSIS || MessageSnapshotSourceIsCurrent(ROBOT_TOPIC_GIMBAL_FEEDBACK,pose.sequence,publish)) &&
            RobotSafetyGetOutputPermitsForGeneration(publish,safety.control_generation,&permits,&active) && active &&
            (permits.functions&(wanted&~ROBOT_CONTROL_SHOOTER))==(wanted&~ROBOT_CONTROL_SHOOTER);
        const Chassis_Ctrl_Cmd_s chassis={.vx=target.vx_m_s*1000.0f,.vy=-target.vy_m_s*1000.0f,
            .wz=target.wz_rad_s*RAD_TO_DEG,.chassis_mode=CHASSIS_NO_FOLLOW,.safety_generation=safety.control_generation};
        const Gimbal_Ctrl_Cmd_s aim={.yaw=target.yaw_deg,.pitch=gimbal->pitch_sign*target.pitch_deg,
            .gimbal_mode=GIMBAL_GYRO_MODE,.safety_generation=safety.control_generation};
        if (ok && (wanted&ROBOT_CONTROL_CHASSIS))
            ok=MessagePublishAtBounded(chassis_pub,&chassis,source,source,publish,MESSAGE_CLOCK_LOCAL,max_age)==MESSAGE_OK;
        else if (!(wanted&ROBOT_CONTROL_CHASSIS)) (void)MessagePublisherInvalidate(chassis_pub); // 仅云台档不保留旧底盘目标。
        if (ok && manual_gimbal) ok=MessagePublishAtBounded(gimbal_pub,&aim,source,source,publish,MESSAGE_CLOCK_LOCAL,max_age)==MESSAGE_OK;
        // 视觉已接管时，下面会发布本拍云台目标；不能在底盘发布后先撤云台话题。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
        else if (!manual_gimbal && !vision_context) (void)MessagePublisherInvalidate(gimbal_pub);
#else
        else if (!manual_gimbal) (void)MessagePublisherInvalidate(gimbal_pub);
#endif
        if (ok) planner=pending; // 成对成功后才保留积分状态。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
        else if (!failure_stage) failure_stage=2u; // 2：手动运动期限、姿态或发布复核未过。
#endif
    }
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
    if (ok && vision_selected)
    {
        Vision_Status_t current={0};VisionControlGimbalCommand_s current_aim={0};
        uint8_t current_idle=0u;
        uint32_t aim_source=0u,aim_age=0u;
        if (!ReadVision(publish,&current,&current_aim,&current_idle)) {ok=0u;failure_stage=3u;} // 3：视觉帧刚过期或目标非法。
        if (ok && (current.mode!=vision_mode || current.rx_count!=vision_status.rx_count ||
            current_idle!=vision_idle))
            {ok=0u;failure_stage=4u;} // 4：任务执行期间收到另一份视觉帧或 mode 改变。
        if (ok && !pose_ok) {ok=0u;failure_stage=5u;} // 5：本拍未读到姿态话题。
        if (ok && !MessageSnapshotSourceIsCurrent(ROBOT_TOPIC_GIMBAL_FEEDBACK,pose.sequence,publish))
            {ok=0u;failure_stage=6u;} // 6：姿态话题在提交前更新。
        if (ok && !VisionAimLease(&remote,&current,&pose,publish,&aim_source,&aim_age))
            {ok=0u;failure_stage=7u;} // 7：无线、视觉或姿态的使用期限已尽。
        if (ok && !RobotSafetyGetOutputPermitsForGeneration(publish,safety.control_generation,&permits,&active))
            {ok=0u;failure_stage=8u;} // 8：安全许可代次未通过。
        if (ok && (!active || !(permits.functions&ROBOT_CONTROL_GIMBAL)))
            {ok=0u;failure_stage=9u;} // 9：本拍云台功能未获许可。
        if (ok && vision_idle && !vision_idle_yaw_started)
        {
            INS_Control_Snapshot_s idle_ins={0};
            if (!INSGetControlSnapshot(&idle_ins) || !idle_ins.valid || idle_ins.sequence==0u ||
                publish-idle_ins.timestamp_ms>pose_max_age || !isfinite(idle_ins.yaw_total_rad) ||
                !isfinite(idle_ins.pitch_rad))
                {ok=0u;failure_stage=5u;} // 不能取得新鲜姿态时，不把全零帧送成回绝对零位。
            else
            {
                vision_idle_yaw_deg=gimbal->yaw_sign*idle_ins.yaw_total_rad*RAD_TO_DEG;
                // 首次使能仍须从下止点抬到 0°；回中完成后，目标消失就锁住当前 pitch。
                vision_idle_pitch_deg=feedback.startup_complete ? idle_ins.pitch_rad*RAD_TO_DEG : 0.0f;
                vision_idle_yaw_started=1u; // 后续全零帧及短间隙都保持同一组姿态目标。
            }
        }
        Gimbal_Ctrl_Cmd_s aim={.yaw=vision_idle ? vision_idle_yaw_deg : current_aim.yaw,
            .yaw_vel=current_aim.yaw_vel,
            .yaw_acc=current_aim.yaw_acc,.pitch=vision_idle ? vision_idle_pitch_deg : current_aim.pitch,
            .pitch_vel=current_aim.pitch_vel,
            .pitch_acc=current_aim.pitch_acc,.gimbal_mode=GIMBAL_GYRO_MODE,
            .vision_tracking=(uint8_t)!vision_idle,
            .safety_generation=safety.control_generation}; // 协议角度和前馈在此统一从rad换为deg。
        VisionPitchSlew_s pending_pitch=vision_pitch_slew;
        if (ok && !vision_idle)
        {
            INS_Control_Snapshot_s pitch_ins={0};
            if (!INSGetControlSnapshot(&pitch_ins) || !pitch_ins.valid || pitch_ins.sequence==0u ||
                publish-pitch_ins.timestamp_ms>pose_max_age || !isfinite(pitch_ins.pitch_rad) ||
                !VisionPitchSlewStep(&pending_pitch,aim.pitch,pitch_ins.pitch_rad*RAD_TO_DEG,
                    publish,VISION_PITCH_TRACK_SPEED_DPS,VISION_PITCH_TRACK_ACCEL_DPS2,&aim.pitch))
                {ok=0u;failure_stage=5u;} // 无新鲜实测角时不从猜测位置开始跟踪。
            aim.pitch_vel=0.0f;aim.pitch_acc=0.0f; // 当前 pitch 闭环只用位置目标，避免原始尖峰绕过滤波。
        }
        if (ok)
        {
            ok=MessagePublishAtBounded(gimbal_pub,&aim,aim_source,aim_source,publish,
                MESSAGE_CLOCK_LOCAL,aim_age)==MESSAGE_OK;
            if (!ok) failure_stage=10u; // 10：云台话题发布失败。
            else if (!vision_idle) vision_pitch_slew=pending_pitch; // 发布失败不消耗速度和时间步。
        }
    }
    else if (ok && vision_gap_hold)
    {
        Vision_Status_t current={0};
        VisionGetSnapshot(NULL,&current); // 提交前再看断链或长时间无帧是否已结束保持窗口。
        INS_Control_Snapshot_s hold_ins={0};
        const uint8_t pose_current=(uint8_t)(pose_ok &&
            MessageSnapshotSourceIsCurrent(ROBOT_TOPIC_GIMBAL_FEEDBACK,pose.sequence,publish) &&
            INSGetControlSnapshot(&hold_ins) && hold_ins.valid && hold_ins.sequence!=0u &&
            publish-hold_ins.timestamp_ms<=pose_max_age &&
            isfinite(hold_ins.yaw_total_rad) && isfinite(hold_ins.pitch_rad));
        if (!pose_current || current.rx_count==0u ||
            publish-vision_last_accepted_ms>VISION_GIMBAL_GAP_HOLD_MS)
            {ok=0u;failure_stage=5u;} // 姿态或接收时刻不可用时不能靠旧目标保持。
        const StdCmdManualIntent_t radio_intent={.source_time_ms=remote.radio_source_time_ms,
            .max_age_ms=REMOTE_RADIO_LEASE_MS};
        if (ok && !MotionLease(&radio_intent,&pose,1u,publish,&source,&max_age))
            {ok=0u;failure_stage=7u;} // 保持命令只继承新鲜无线和姿态的期限。
        if (ok && (!RobotSafetyGetOutputPermitsForGeneration(publish,safety.control_generation,
                &permits,&active) || !active || !(permits.functions&ROBOT_CONTROL_GIMBAL)))
            {ok=0u;failure_stage=9u;} // 云台功能被撤销就不再给保持参考。
        if (ok && !vision_hold_started)
        {
            vision_hold_yaw_deg=vision_idle_yaw_started ? vision_idle_yaw_deg :
                gimbal->yaw_sign*hold_ins.yaw_total_rad*RAD_TO_DEG;
            vision_hold_pitch_deg=vision_idle_yaw_started ? vision_idle_pitch_deg : hold_ins.pitch_rad*RAD_TO_DEG;
            vision_hold_started=1u; // 只在进入间隙时取一次，阻止目标跟着掉落的轴移动。
        }
        const Gimbal_Ctrl_Cmd_s hold={.yaw=vision_hold_yaw_deg,
            .pitch=vision_hold_pitch_deg,.gimbal_mode=GIMBAL_GYRO_MODE,
            .safety_generation=safety.control_generation}; // 保持这一刻的实际姿态，过期视觉目标不继续移动。
        if (ok)
        {
            ok=MessagePublishAtBounded(gimbal_pub,&hold,source,source,publish,
                MESSAGE_CLOCK_LOCAL,max_age)==MESSAGE_OK;
            if (!ok) failure_stage=10u;
        }
    }
    else if (vision_context || !manual_gimbal) (void)MessagePublisherInvalidate(gimbal_pub); // 没有可用目标时卸力。
#endif
    if (ok && (wanted&ROBOT_CONTROL_SHOOTER) && (permits.functions&ROBOT_CONTROL_SHOOTER))
    {
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
        ok=vision_context ? CommissioningFrictionExternalAimStep(&remote,vision_shooter_hold,
            (uint8_t)(vision_selected && vision_mode==2u),safety.control_generation) :
            CommissioningFrictionExternalStep(&remote,mode.shooter,safety.control_generation);
#else
        ok=CommissioningFrictionExternalStep(&remote,mode.shooter,safety.control_generation);
#endif
    }
    else if (ok && (wanted&ROBOT_CONTROL_SHOOTER)) CommissioningFrictionExternalSuspend(); // 切档接管等待不误报长调用间隔。
    else if (!(wanted&ROBOT_CONTROL_SHOOTER)) RobotStopCommissioningFriction(); // 不给任何未选中的发射驱动。
    if (!ok)
    {
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
        if (vision_gap_hold)
        {
            vision_hold_blocked=1u; // 姿态或许可复核失败后，旧视觉时刻不能再次启动保持。
            vision_hold_started=0u;
        }
        integrated_commit_last_failure_diag=failure_stage ? failure_stage : 11u; // 11：发射提交等其他末段失败。
        if (failure_stage==9u && !(integrated_precommit_functions_diag&ROBOT_CONTROL_GIMBAL))
        {
            ClearMotion(); // 云台本已无许可，清掉全部运动目标，不再刷新局部禁止的恢复起点。
            RobotStopCommissioningFriction(); // 发射目标同样不能留在软件队列。
            integrated_functions_diag=integrated_shooter_diag=0u;
        }
        else ParkAfterFailedCommit(&remote); // 其他失败全功能禁止，等待下一份新的有效来源。
#else
        DisableAll(1u); // 原人工整车继续要求重新取得 READY。
#endif
    }
    PlatformIrqRestore(saved);
    if (!ok) RobotSafetyUpdate();
}
