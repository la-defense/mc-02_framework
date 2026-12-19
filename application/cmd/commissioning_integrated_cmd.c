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
volatile uint8_t integrated_vision_mode_diag,integrated_vision_selected_diag;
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
}
static void DisableAll(uint8_t forget_ready)
{
    RobotSafetyRequestDisable(); // 先使所有排队电机参考的旧代际失效。
    (void)RobotSafetyPublishControlInputs(NULL);
    ClearMotion();RobotStopCommissioningFriction(); // 整车构建中此函数只停止发射本身，不覆盖全局来源。
    if (forget_ready) memset(&radio_state,0,sizeof(radio_state)); // 失联和故障后必须重新双下。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    vision_target_valid=vision_was_selected=integrated_vision_mode_diag=integrated_vision_selected_diag=0u;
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
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    // 视觉范围不能随遥控行程扩大，也不能超出车型实际行程。
    const float lower = fmaxf(c.pitch_min_deg, COMMISSIONING_VISION_PITCH_MIN_DEG);
    const float upper = fminf(c.pitch_max_deg, COMMISSIONING_VISION_PITCH_MAX_DEG);
    if (lower >= upper) return 0u; // 两段没有可用交集时，在登记话题前拒绝启动。
#endif
    MessageTopicDescriptor_t descriptor;
    if (MessageTopicGetDescriptor(ROBOT_TOPIC_GIMBAL_FEEDBACK,&descriptor)!=MESSAGE_OK ||
        descriptor.source_clock!=MESSAGE_CLOCK_LOCAL || descriptor.max_age_ms==0u) return 0u;
    chassis_pub=MessagePublisherRegister(ROBOT_TOPIC_CHASSIS_COMMAND,ROBOT_TOPIC_ENDPOINT_COMMAND);
    gimbal_pub=MessagePublisherRegister(ROBOT_TOPIC_GIMBAL_COMMAND,ROBOT_TOPIC_ENDPOINT_COMMAND);
    pose_sub=MessageSubscriberRegister(ROBOT_TOPIC_GIMBAL_FEEDBACK,ROBOT_TOPIC_ENDPOINT_COMMAND);
    if (!chassis_pub || !gimbal_pub || !pose_sub) return 0u;
    manual=input;gimbal=g;config=c;pose_max_age=descriptor.max_age_ms; // 全部准备好才放行周期入口。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    // 视觉帧使用 IMU 方向；哨兵抬头为负，换算两个端点后要重新排序。
    const float pitch_low = g->pitch_sign * lower;
    const float pitch_high = g->pitch_sign * upper;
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
    if (!mode.ready) {DisableAll(0u);RobotSafetyUpdate();return;} // 保留双下计时，但不授予任何电机许可。
    if (!was_ready) RobotSafetyRequestEnable(); // 双下仅建立READY，分功能禁止仍为全禁止。
    integrated_ready_diag=1u;integrated_motion_diag=(uint8_t)mode.motion;integrated_shooter_diag=mode.shooter;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    Vision_Recv_s vision_frame={0};Vision_Status_t vision={0};
    VisionGetSnapshot(&vision_frame,&vision); // 帧、代次和期限来自同一次读取。
    INS_Control_Snapshot_s vision_ins={0};
    const uint8_t vision_pose_ok=INSGetControlSnapshot(&vision_ins) && vision_ins.valid &&
        vision_ins.sequence!=0u && now-vision_ins.timestamp_ms<=pose_max_age &&
        isfinite(vision_ins.yaw_total_rad) && isfinite(vision_ins.pitch_rad);
    // 手动可抬到 +25°。实际姿态仍在视觉范围外时，不跳到边界，也不缓存接管请求。
    const float seed_pitch_deg = vision_ins.pitch_rad * RAD_TO_DEG;
    if (!was_ready || mode.motion != last_motion || !vision_pose_ok ||
        seed_pitch_deg < vision_limits.pitch_min_deg || seed_pitch_deg > vision_limits.pitch_max_deg)
        vision_resume_after_rx_count = vision.rx_count; // 回到范围后只接受新帧。
    const VisionControlInput_s visual_input={.online=(uint8_t)(vision.online && vision.has_valid_frame),
        .mode=vision_frame.mode,.last_rx_ms=vision.last_rx_ms,.now_ms=now,
        .max_age_ms=VISION_CONTROL_MAX_AGE_MS,.yaw=vision_frame.yaw,.yaw_vel=vision_frame.yaw_vel,
        .yaw_acc=vision_frame.yaw_acc,.pitch=vision_frame.pitch,.pitch_vel=vision_frame.pitch_vel,
        .pitch_acc=vision_frame.pitch_acc,.limits=&vision_limits};
    VisionControlGimbalCommand_s vision_command={0};
    // 原九档保持：仅已经允许云台的跟随／小陀螺档可被视觉接管，失能档永不接管。
    const uint8_t vision_selected=(uint8_t)((mode.motion==INTEGRATED_FOLLOW || mode.motion==INTEGRATED_SPIN) &&
        pose_ok && vision_pose_ok && vision.rx_count!=vision_resume_after_rx_count &&
        VisionControlBuildGimbalCommand(&visual_input,&vision_command));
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
#endif
    if (mode.motion!=last_motion) ClearMotion(); // 模式切换先撤销旧参考系和积分目标。
    last_motion=mode.motion;
    uint32_t wanted=0u;
    if (mode.motion!=INTEGRATED_IDLE) wanted|=ROBOT_CONTROL_CHASSIS;
    if (mode.motion==INTEGRATED_FOLLOW || mode.motion==INTEGRATED_SPIN) wanted|=ROBOT_CONTROL_GIMBAL;
    const uint8_t shooter_on=vision_selected ? 1u : mode.shooter;
    const uint8_t idle=!wanted && !shooter_on;
    if (idle) RobotStopCommissioningFriction(); // 双下或左下右中要求全部卸力，不跨入主动制动。
    else if (CommissioningFrictionExternalNeedsPermit(shooter_on)) wanted|=ROBOT_CONTROL_SHOOTER;
    const RobotSafetyControlInputs_t inputs={.mode=vision_selected ? ROBOT_CONTROL_ASSIST : ROBOT_CONTROL_MANUAL,
        .manual={remote.radio_source_time_ms,REMOTE_RADIO_LEASE_MS,1u},
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
        .aim={vision.last_rx_ms,VISION_CONTROL_MAX_AGE_MS,vision_selected},
        .vision_fire_requested=(uint8_t)(vision_selected && vision_frame.mode==2u),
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
    StdCmdManualIntent_t intent={0};INS_Control_Snapshot_s ins={0};
    const uint8_t needs_gimbal=(wanted&ROBOT_CONTROL_GIMBAL)!=0u;
    uint8_t motion_valid=(wanted&ROBOT_CONTROL_CHASSIS) &&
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
            .mode=mode.motion==INTEGRATED_CHASSIS ? VEHICLE_PLAN_CHASSIS : mode.motion==INTEGRATED_SPIN ? VEHICLE_PLAN_SPIN : VEHICLE_PLAN_FOLLOW,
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
                vision_pitch_target_deg=seed_pitch_deg;
                vision_target_time_ms=now;vision_target_generation=safety.control_generation;vision_target_valid=1u;
            }
            const uint32_t dt_ms=now-vision_target_time_ms;
            vision_target_time_ms=now;
            if (dt_ms>INTEGRATED_VISION_MAX_STEP_MS || dt_ms>manual->max_dt_ms)
            {RobotStopCommissioningIntegratedCommand();return;}
            // SP yaw为单圈角，选择离当前枪口最近的等价圈；pitch先保持IMU单位再换为物理方向。
            const float goal_yaw=vision_yaw_target_deg+remainderf(vision_command.yaw-vision_yaw_target_deg,360.0f);
            const float dt_s=(float)dt_ms*0.001f;
            vision_yaw_target_deg=StepToward(vision_yaw_target_deg,goal_yaw,INTEGRATED_VISION_YAW_RATE_DPS*dt_s);
            vision_pitch_target_deg=StepToward(vision_pitch_target_deg,vision_command.pitch,INTEGRATED_VISION_PITCH_RATE_DPS*dt_s);
            target.yaw_deg=vision_yaw_target_deg;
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
    if (vision_selected) VisionGetSnapshot(&latest_frame,&latest_vision);
    const uint8_t vision_latest_ok=(uint8_t)(!vision_selected ||
        (latest_vision.online && latest_vision.has_valid_frame && latest_vision.rx_count==vision.rx_count &&
         latest_vision.last_rx_ms==vision.last_rx_ms && latest_frame.mode==vision_frame.mode &&
         (latest_frame.mode==1u || latest_frame.mode==2u)));
    if (!vision_latest_ok)
    {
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
        const Gimbal_Ctrl_Cmd_s aim={.yaw=target.yaw_deg,.pitch=gimbal->pitch_sign*target.pitch_deg,
            .gimbal_mode=GIMBAL_GYRO_MODE,.safety_generation=safety.control_generation};
        if (ok) ok=MessagePublishAtBounded(chassis_pub,&chassis,source,source,publish,MESSAGE_CLOCK_LOCAL,max_age)==MESSAGE_OK;
        if (ok && needs_gimbal)
        {
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
            const uint32_t aim_source=vision_selected ? vision.last_rx_ms : source;
            const uint32_t aim_age=vision_selected ? VISION_CONTROL_MAX_AGE_MS : max_age;
#else
            const uint32_t aim_source=source,aim_age=max_age;
#endif
            ok=MessagePublishAtBounded(gimbal_pub,&aim,aim_source,aim_source,publish,MESSAGE_CLOCK_LOCAL,aim_age)==MESSAGE_OK;
        }
        else if (!needs_gimbal) (void)MessagePublisherInvalidate(gimbal_pub); // 仅底盘模式不发布保持云台的命令。
        if (ok) planner=pending; // 成对成功后才保留积分状态。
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
    if (!ok) DisableAll(1u); // 来源或任一提交失败同时撤销整车旧目标。
    PlatformIrqRestore(saved);
    if (!ok) RobotSafetyUpdate();
}
