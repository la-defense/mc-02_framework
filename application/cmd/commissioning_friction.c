/** @file commissioning_friction.c
 * @brief 右开关中→上→中切换双轮；三档4000/6000/8000rpm，当前6000；正常关闭主动减速，联动配置加入空仓拨弹。
 */
#include "commissioning_friction.h"
#include "dji_motor.h"
#include "remote_control.h"
#include "robot_safety.h"
#include "robot_control_feedback_runtime.h"
#include "platform_irq.h"
#include "platform_sync.h"
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
#include "master_process.h"
#include "vision_control.h"
#define VISION_SHOOTER_MAX_AGE_MS 300u // 与整车视觉断线窗口一致；最后提交仍重查在线和 mode。
#endif
#include <math.h>
#include <stdlib.h>
static DJIMotorInstance *friction_test_motors[2];
static uint8_t requested_on, enable_sent, had_permit, gesture_phase, middle_seen;
static uint32_t last_radio_sequence,last_update;
#if !defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
static uint32_t gesture_since,request_since,enable_since;
#endif
static uint8_t braking, brake_zero_seen;
static uint32_t brake_since, brake_zero_since;
static float brake_initial_speed[2];
volatile uint8_t friction_brake_active_diag;
volatile uint32_t friction_brake_elapsed_ms_diag, friction_brake_timeouts_diag;
#if defined(MC02_PROFILE_COMMISSIONING_SHOOTER)
static DJIMotorInstance *shooter_loader_motor;
static uint8_t wheels_ready_seen, loader_neutral_seen, loader_armed;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
static uint8_t aim_feed_latched; // 首份可用 mode 2 开始送料；mode 1 保持到 mode 0 或失联停止。
#endif
static uint32_t wheels_ready_since, loader_neutral_since;
volatile float shooter_loader_ref_diag;
volatile uint8_t shooter_wheels_ready_diag;
static void StopLoader(void)
{
    if (shooter_loader_motor) {DJIMotorStop(shooter_loader_motor);DJIMotorSetRef(shooter_loader_motor,0.0f);}
    shooter_loader_ref_diag=0.0f;
}
static void ResetLoader(void)
{
    StopLoader();loader_armed=loader_neutral_seen=wheels_ready_seen=0u;shooter_wheels_ready_diag=0u; // 旧拨轮偏转不能在恢复后重放。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
    aim_feed_latched=0u; // mode 0、视觉断流或安全停止后，下一段需新的 mode 2 才送料。
#endif
}
#endif
volatile float friction_test_refs_diag[2]; // 转子协议rad/s；左正右负已在600rpm现场确认。
volatile uint8_t friction_test_on_diag; // 完整右开关手势切换的请求状态，不代表已取得电机许可。
static const float pair_direction=1.0f; // 改为−1可同时翻转两轮，始终保持等幅反向。
static const float speed_levels_rpm[3]={4000.0f,6000.0f,8000.0f}; // 用户给定三档，4000和6000已空仓试转，8000未试。
static const uint8_t speed_level=1u; // 本轮固定第二档6000rpm；右开关仅启停，不切换档位。
static void StopReferences(void)
{
    for (unsigned i=0u;i<2u;++i)
    {
        if (friction_test_motors[i] != NULL) {DJIMotorStop(friction_test_motors[i]);DJIMotorSetRef(friction_test_motors[i],0.0f);}
        friction_test_refs_diag[i]=0.0f; // 停止后诊断值不保留上次目标。
    }
}
void RobotStopCommissioningFriction(void)
{
#if !defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
    RobotSafetyRequestDisable(); // 独立测试自行管理许可；整车由唯一仲裁者管理。
    (void)RobotSafetyPublishControlInputs(NULL); // 失效来源不能续期。
#endif
    StopReferences(); // 清零双轮并停止驱动。
    requested_on=enable_sent=had_permit=gesture_phase=middle_seen=0u; // 失效后必须重新完成开关手势。
    last_radio_sequence=0u;friction_test_on_diag=0u;
    braking=brake_zero_seen=friction_brake_active_diag=0u; // 总失能或故障不继续主动制动。
#if defined(MC02_PROFILE_COMMISSIONING_SHOOTER)
    ResetLoader(); // 全局停止同时撤销拨弹参考和回中资格。
#endif
}
uint8_t CommissioningFrictionReleaseStartup(void)
{
    uint8_t ok=1u;
#if defined(MC02_PROFILE_COMMISSIONING_SHOOTER)
    if (shooter_loader_motor)
    {
        if (DJIMotorRollbackStartup(shooter_loader_motor)) shooter_loader_motor=NULL;
        else ok=0u; // 保留失败指针，启动不能放行。
    }
#endif
    for (unsigned i=0u;i<2u;++i)
        if (friction_test_motors[i] != NULL)
        {
            if (DJIMotorRollbackStartup(friction_test_motors[i])) friction_test_motors[i]=NULL; // 成功撤销才丢弃指针。
            else ok=0u; // 保留失败实例，启动不能放行。
        }
    return ok;
}
uint8_t CommissioningFrictionInit(const Robot_Config_s *config)
{
    if (config == NULL || friction_test_motors[0] || friction_test_motors[1]) return 0u;
    const Shoot_Config_s *s=&config->shoot_param;
#if defined(MC02_PROFILE_COMMISSIONING_SHOOTER)
    if (s->loader_motor_config.motor_type!=M3508 || s->loader_motor_config.can_init_config.can_bus!=PLATFORM_CAN_BUS_2 ||
        s->loader_motor_config.can_init_config.tx_id!=7u || s->loader_motor_config.output_axis.gear_ratio!=19.0f) return 0u;
#endif
    if (s->friction_motor_config.motor_type!=M3508 || s->friction_motor_config.output_axis.gear_ratio!=1.0f ||
        s->friction_motor_config.can_init_config.can_bus!=PLATFORM_CAN_BUS_2 ||
        s->friction_motor_id[0]!=8u || s->friction_motor_id[1]!=4u) return 0u;
    for (unsigned i=0u;i<2u;++i)
    {
        Motor_Init_Config_s motor=s->friction_motor_config; // 各轮用独立实例，不能共享PID历史。
        motor.can_init_config.tx_id=s->friction_motor_id[i]; // 左8、右4，其他槽位不登记。
        motor.output_role=MOTOR_OUTPUT_FRICTION; // 用途仍为摩擦轮，模式3单测或模式4空仓联动授权。
        motor.output_axis.direction=MOTOR_AXIS_DIRECTION_NORMAL; // 诊断协议符号直接对应转子反馈。
        motor.controller_setting_init_config.motor_reverse_flag=MOTOR_DIRECTION_NORMAL; // 方向只由下方候选参考符号指定一次。
        motor.controller_setting_init_config.outer_loop_type=SPEED_LOOP;
        motor.controller_setting_init_config.close_loop_type=SPEED_LOOP; // 电调处理内部电流环，应用只给速度环结果。
        motor.controller_setting_init_config.feedforward_flag=FEEDFORWARD_NONE;
        motor.controller_param_init_config.speed_PID=(PID_Init_Config_s){.Kp=60.0f,.Ki=0.0f,.Kd=0.0f,
            .MaxOut=2000.0f,.DtMin_s=0.0001f,.DtMax_s=0.02f}; // 空仓沿用已测输出上限，带弹负载尚未验收。
        friction_test_motors[i]=DJIMotorInit(&motor); // 两台都登记完成后才能启动。
        if (friction_test_motors[i]==NULL)
        {
            (void)CommissioningFrictionReleaseStartup(); // 第二台失败时尝试撤销第一台，不能留下部分登记继续运行。
            return 0u; // 即使清理失败也保留失败指针并拒绝启动，整车会锁存初始化故障。
        }
    }
#if defined(MC02_PROFILE_COMMISSIONING_SHOOTER)
    Motor_Init_Config_s loader=s->loader_motor_config;
    loader.output_role=MOTOR_OUTPUT_LOADER_TEST; // 空仓联动使用专用用途，不冒充普通击发。
    loader.output_axis.direction=MOTOR_AXIS_DIRECTION_NORMAL; // 正负直接对应转子协议，拨轮正侧映射到已确认的负转送料。
    loader.controller_setting_init_config.motor_reverse_flag=MOTOR_DIRECTION_NORMAL;
    loader.controller_setting_init_config.outer_loop_type=SPEED_LOOP;
    loader.controller_setting_init_config.close_loop_type=SPEED_LOOP;
    loader.controller_setting_init_config.feedforward_flag=FEEDFORWARD_NONE;
    loader.controller_param_init_config.speed_PID=(PID_Init_Config_s){.Kp=3000.0f,.Ki=0.0f,.Kd=0.0f,.MaxOut=12000.0f,.DtMin_s=0.0001f,.DtMax_s=0.02f};
    shooter_loader_motor=DJIMotorInit(&loader); // 三台全部登记成功才返回。
    if (!shooter_loader_motor) {(void)CommissioningFrictionReleaseStartup();return 0u;}
#endif
    return 1u;
}
// 使用统一输出轴速度；无效、过期、错误单位或非有限反馈都不能用于制动或拨弹许可。
static uint8_t ReadWheelSpeeds(uint32_t now,float speeds[2])
{
    for (unsigned i=0u;i<2u;++i)
    {
        Motor_Feedback_Snapshot_s feedback={0};
        if (DJIMotorGetFeedbackSnapshot(friction_test_motors[i],now,&feedback)!=MOTOR_FEEDBACK_OK ||
            !feedback.speed.valid || feedback.speed.unit!=MOTOR_UNIT_RAD_S ||
            feedback.speed.reference!=MOTOR_REFERENCE_OUTPUT_AXIS || !isfinite(feedback.speed.value) ||
            now-feedback.speed.source_time_ms>DJI_FEEDBACK_MAX_AGE_MS) return 0u;
        speeds[i]=feedback.speed.value;
    }
    return 1u;
}
static void FinishBrake(void)
{
#if !defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
    RobotSafetyRequestDisable();(void)RobotSafetyPublishControlInputs(NULL);
#endif
    StopReferences();braking=brake_zero_seen=friction_brake_active_diag=enable_sent=had_permit=0u; // 保留手势检测，下次必须明确操作才能打开。
#if defined(MC02_PROFILE_COMMISSIONING_SHOOTER)
    ResetLoader();
#endif
}
// 返回0表示本轮已停止；3秒目标降到零，再检查双轮低于5rpm并稳定100ms。
static uint8_t BuildBrakeReferences(uint32_t now,const float speeds[2],float refs[2])
{
    const uint32_t elapsed=now-brake_since;friction_brake_elapsed_ms_diag=elapsed;
    if (fabsf(speeds[0])<=0.523599f && fabsf(speeds[1])<=0.523599f)
    {
        if (!brake_zero_seen) {brake_zero_seen=1u;brake_zero_since=now;}
        if (now-brake_zero_since>=100u) {FinishBrake();return 0u;}
    }
    else brake_zero_seen=0u; // 任一轮重新高于阈值，重新累计停稳时间。
    if (elapsed>=4000u)
    {
        ++friction_brake_timeouts_diag;RobotStopCommissioningFriction();return 0u; // 超时有记录且退出驱动，不无限保持制动电流。
    }
    const float scale=elapsed<3000u ? 1.0f-(float)elapsed/3000.0f : 0.0f;
    for (unsigned i=0u;i<2u;++i) refs[i]=brake_initial_speed[i]*scale; // 从实际转速起步，不在提前关闭时继续加速。
    return 1u;
}
#if defined(MC02_PROFILE_COMMISSIONING_SHOOTER)
static float LoaderReference(const RemoteControlSnapshot_s *remote,uint32_t now,const float speeds[2],float target)
{
    const uint8_t ready=fabsf(speeds[0]-pair_direction*target)<=0.05f*target &&
        fabsf(speeds[1]+pair_direction*target)<=0.05f*target; // 同时核对幅值和正确旋向。
    if (!ready) {ResetLoader();return 0.0f;}
    if (!wheels_ready_seen) {wheels_ready_seen=1u;wheels_ready_since=now;}
    if (now-wheels_ready_since<100u) {StopLoader();return 0.0f;}
    shooter_wheels_ready_diag=1u;
    const int dial=remote->input.rc.dial;
    if (!loader_armed)
    {
        StopLoader();
        if (abs(dial)>40) {loader_neutral_seen=0u;return 0.0f;} // 带偏转不能在摩擦轮恢复后自动送料。
        if (!loader_neutral_seen) {loader_neutral_seen=1u;loader_neutral_since=now;return 0.0f;}
        if (now-loader_neutral_since<100u) return 0.0f;
        loader_armed=1u; // 就绪后回中100ms才接受新的正反偏转。
    }
    return abs(dial)<=40 ? 0.0f : fminf(fmaxf(-(float)dial/660.0f*6.0f,-6.0f),6.0f);
}
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
// 自动送料从首次 mode 2 开始，mode 1/2 持续；双轮到速仅作为只读诊断。
static float LoaderReferenceAim(uint8_t feed,uint32_t now,const float speeds[2],float target)
{
    const uint8_t ready=fabsf(speeds[0]-pair_direction*target)<=0.05f*target &&
        fabsf(speeds[1]+pair_direction*target)<=0.05f*target;
    if (!ready) {wheels_ready_seen=0u;shooter_wheels_ready_diag=0u;}
    else
    {
        if (!wheels_ready_seen) {wheels_ready_seen=1u;wheels_ready_since=now;}
        shooter_wheels_ready_diag=(uint8_t)(now-wheels_ready_since>=100u);
    }
    if (feed) aim_feed_latched=1u; // 第一份 mode 2 当拍开始，后续 mode 1 不清除送料请求。
    if (!aim_feed_latched) {StopLoader();return 0.0f;}
    return -6.0f; // 空仓已确认原始电机负转为送料；这里只用正向送料，不反转。
}
#endif
#endif
// 提交双轮与拨弹前复查同一份遥控；任一路失败整组清零。
static uint8_t CommitReferences(const RemoteControlSnapshot_s *remote,const float refs[2],float loader_ref,
    uint32_t generation,uint8_t automatic,uint8_t feed)
{
    (void)feed; // mode 2 只用于更新送料锁存；最终提交接受仍有效的 mode 1 或 2。
#if !defined(MC02_PROFILE_COMMISSIONING_SHOOTER)
    (void)loader_ref;
#endif
#if !defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
    (void)automatic;
#endif
    const PlatformIrqState_t irq=PlatformIrqSaveAndDisable(); // 最后检查到双轮提交之间不允许插入新停止帧。
    const uint32_t now=PlatformTimeNowMs();
    uint8_t current=RemoteControlRecoveryStillValid(remote,now);
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
    if (automatic)
    {
        Vision_Recv_s frame={0};Vision_Status_t status={0};
        VisionGetSnapshot(&frame,&status);
        current=(uint8_t)(current && status.online && status.has_valid_frame &&
            now-status.last_rx_ms<=VISION_SHOOTER_MAX_AGE_MS &&
            (frame.mode==1u || frame.mode==2u)); // mode 1/2 可延续已开始的送料；mode 0 或过期立即拒绝。
    }
#endif
    if (!current) RobotStopCommissioningFriction();
    else
    {
        for (unsigned i=0u;i<2u;++i)
        {
            DJIMotorEnable(friction_test_motors[i]); // 两台同一代际，不再单轮选择。
            if (!DJIMotorSetRefForGeneration(friction_test_motors[i],refs[i],generation))
            {RobotStopCommissioningFriction();break;} // 任一轮失败立即同时停止。
            friction_test_refs_diag[i]=refs[i]; // 仅公布实际接受的参考。
        }
#if defined(MC02_PROFILE_COMMISSIONING_SHOOTER)
        if (requested_on && !braking && loader_ref!=0.0f && enable_sent && had_permit)
        {
            DJIMotorEnable(shooter_loader_motor);
            if (DJIMotorSetRefForGeneration(shooter_loader_motor,loader_ref,generation)) shooter_loader_ref_diag=loader_ref;
            else RobotStopCommissioningFriction(); // 拨弹提交失败也同时撤销双轮，不能保留半套联动。
        }
        else StopLoader();
#endif
    }
    const uint8_t ok=enable_sent && had_permit; // 任一路提交失败都会清除这两个运行标记。
    PlatformIrqRestore(irq); // 恢复之前的中断状态。
    return ok;
}

#if !defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
// 只用新无线帧的源时刻计时；重复读取、启动档位和抖动都不能误开。
static void ObserveSwitch(const RemoteControlSnapshot_s *remote)
{
    if (remote->radio_sequence==last_radio_sequence) return; // 同一帧不能靠重复读取完成防抖。
    last_radio_sequence=remote->radio_sequence;
    const uint32_t source=remote->radio_source_time_ms;
    const uint8_t right=remote->input.rc.switch_right;
    if (gesture_phase==0u)
    {
        if (right!=RC_SW_MID) {middle_seen=0u;return;} // 启动在上档时先等待稳定中档。
        if (!middle_seen) {middle_seen=1u;gesture_since=source;return;} // 开始观察中档持续时间。
        if (source-gesture_since>=100u) gesture_phase=1u; // 中档稳定100ms后才接受上拨。
    }
    else if (gesture_phase==1u)
    {
        if (right==RC_SW_UP) {gesture_phase=2u;gesture_since=source;} // 上档开始计算快速返回窗口。
    }
    else if (gesture_phase==2u)
    {
        const uint32_t elapsed=source-gesture_since;
        if (elapsed>700u) {gesture_phase=middle_seen=0u;return;} // 上档停留过久不作为快速手势。
        if (right==RC_SW_MID)
        {
            gesture_phase=elapsed>=40u ? 3u : 0u; // 上档不足40ms视为抖动。
            middle_seen=0u;gesture_since=source; // 返回中档再连续确认40ms。
        }
    }
    else if (right!=RC_SW_MID) {gesture_phase=middle_seen=0u;} // 返回阶段跳档，整次手势作废。
    else if (source-gesture_since>=40u)
    {
        requested_on=(uint8_t)!requested_on;friction_test_on_diag=requested_on; // 完整手势只翻转一次。
        request_since=PlatformTimeNowMs();gesture_phase=1u; // 保持中档不重复触发。
    }
}
void CommissioningFrictionTask(void)
{
    if (!friction_test_motors[0] || !friction_test_motors[1]) return;
    RemoteControlSnapshot_s remote={0};RemoteControlGetSnapshot(&remote); // 同一轮的开关和无线来源。
    const uint32_t now=PlatformTimeNowMs();
    const uint8_t fresh=remote.remote_online && remote.radio_sequence!=0u && now-remote.radio_source_time_ms<=REMOTE_RADIO_LEASE_MS;
    RobotSafetySetRcOnline(fresh); // 失联使用既有停止路径。
    (void)RobotControlFeedbackPoll(NULL); // 两台真实速度、电流反馈都必须有效。
    if (!fresh || remote.input.rc.switch_left!=RC_SW_DOWN ||
        (remote.input.rc.switch_right!=RC_SW_MID && remote.input.rc.switch_right!=RC_SW_UP))
    {RobotStopCommissioningFriction();RobotSafetyUpdate();return;} // 左离开下档、右下档或失联立即停止。
    float speeds[2]={0.0f,0.0f};
    if (!ReadWheelSpeeds(now,speeds)) {RobotStopCommissioningFriction();return;} // 制动和送料都不能借用无效速度。
    ObserveSwitch(&remote); // 拨轮和摇杆不再选择摩擦轮或转速。
    if (requested_on && braking)
    {
        braking=brake_zero_seen=friction_brake_active_diag=0u; // 新的完整开手势可取消正常制动，重新给固定档位。
#if defined(MC02_PROFILE_COMMISSIONING_SHOOTER)
        ResetLoader(); // 重新升速后仍需双轮就绪与拨轮回中。
#endif
    }
    if (!requested_on && had_permit && !braking)
    {
        braking=friction_brake_active_diag=1u;brake_zero_seen=0u;brake_since=now;friction_brake_elapsed_ms_diag=0u;
        for (unsigned i=0u;i<2u;++i) brake_initial_speed[i]=speeds[i]; // 从关闭瞬间实际转速开始降目标。
#if defined(MC02_PROFILE_COMMISSIONING_SHOOTER)
        ResetLoader(); // 正常关闭先立即停拨弹，再给摩擦轮减速参考。
#endif
    }
    if (!requested_on && !braking)
    {
        RobotSafetyRequestDisable();(void)RobotSafetyPublishControlInputs(NULL); // 关闭时撤销旧许可与来源。
        StopReferences();enable_sent=had_permit=0u;RobotSafetyUpdate();return; // 保留手势检测供下次打开。
    }
    if (!enable_sent)
    {
        StopReferences(); // 等待停止条件解除期间保持零输出。
        if (now-request_since>1500u) {RobotStopCommissioningFriction();return;} // 不无限保留一次开请求。
        if (EstopIsLatched() && !EstopClearAfterDialRelease(1000u)) return; // 接收端的停止条件解除须连续满1秒。
        RobotSafetyRequestEnable();enable_sent=1u;enable_since=last_update=now; // 请求后等待真实反馈许可。
    }
    RobotSafetyControlInputs_t inputs={.mode=ROBOT_CONTROL_MANUAL,.manual={remote.radio_source_time_ms,REMOTE_RADIO_LEASE_MS,1u}};
    if (!RobotSafetyPublishControlInputs(&inputs)) {RobotStopCommissioningFriction();return;} // 来源发布失败即停。
    RobotSafetyUpdate(); // 先按当前输入计算许可。
    RobotSafetySnapshot_t safety;RobotControlPermits_t permits;uint8_t active=0u;
#if defined(MC02_PROFILE_COMMISSIONING_SHOOTER)
    const uint8_t needs_loader=1u;
#else
    const uint8_t needs_loader=0u;
#endif
    if (!RobotSafetyGetSnapshot(&safety) || !RobotSafetyGetOutputPermitsForGeneration(now,safety.control_generation,&permits,&active) ||
        !active || !permits.friction_test_only || permits.loader_test_only!=needs_loader || permits.functions!=ROBOT_CONTROL_SHOOTER || permits.fire_allowed)
    {
        if (had_permit || now-enable_since>100u) RobotStopCommissioningFriction(); // 丢许可或启动等待超时后需重新打手势。
        else {StopReferences();last_update=now;} // 首次等待期间更新运行计时，不把等待时间误算为任务长间隔。
        return;
    }
    had_permit=1u;
    const uint32_t elapsed=now-last_update;last_update=now; // 即使取消斜坡，也保留真实调用间隔检查。
    if (elapsed>20u) {RobotStopCommissioningFriction();return;} // 异常长间隔停止，不能继续执行旧开请求。
    const float max_rate=speed_levels_rpm[speed_level]*0.104719755f; // 直驱rpm换算为转子rad/s，不除拨弹减速比。
    float refs[2]={pair_direction*max_rate,-pair_direction*max_rate}; // 开启即给完整目标，正常关闭才使用减速轨迹。
    if (braking && !BuildBrakeReferences(now,speeds,refs)) return; // 已停稳或制动超时，本轮不再使能电机。
#if defined(MC02_PROFILE_COMMISSIONING_SHOOTER)
    const float loader_ref=braking ? 0.0f : LoaderReference(&remote,now,speeds,max_rate);
#endif
    (void)CommitReferences(&remote,refs,
#if defined(MC02_PROFILE_COMMISSIONING_SHOOTER)
        loader_ref,
#else
        0.0f,
#endif
        safety.control_generation,0u,0u);
}

#else
void CommissioningFrictionExternalSuspend(void)
{
    StopReferences();ResetLoader(); // 切档后等待新无线帧期间先卸力，不能续用旧参考。
    last_update=PlatformTimeNowMs(); // 命令任务仍按时运行，合法等待不能误算成任务停顿。
}
uint8_t CommissioningFrictionExternalNeedsPermit(uint8_t on)
{
    return on || had_permit || braking; // 正常关闭尚未停稳时继续保留摩擦轮制动许可。
}
static uint8_t ExternalStep(const RemoteControlSnapshot_s *remote,uint8_t on,
    uint8_t automatic,uint8_t feed,uint32_t generation)
{
    const uint32_t now=PlatformTimeNowMs(); // 整车同拍调用，仍保留原任务间隔检查。
    if (!remote || !friction_test_motors[0] || !friction_test_motors[1] || !shooter_loader_motor) return 0u;
    requested_on=on!=0u;friction_test_on_diag=requested_on; // 右上为持续请求，不再依赖手势翻转。
    if (!requested_on && !had_permit && !braking) {RobotStopCommissioningFriction();return 1u;}
    float speeds[2]={0.0f,0.0f};
    RobotControlPermits_t permits={0};uint8_t active=0u;
    if (!ReadWheelSpeeds(now,speeds) || !RobotSafetyGetOutputPermitsForGeneration(now,generation,&permits,&active) ||
        !active || !(permits.functions&ROBOT_CONTROL_SHOOTER) || !permits.friction_test_only ||
        !permits.loader_test_only || permits.fire_allowed)
    {RobotStopCommissioningFriction();return 0u;} // 整车只传代际，实际功能许可仍由安全管理复查。
    if (requested_on && braking) {braking=brake_zero_seen=friction_brake_active_diag=0u;ResetLoader();}
    if (!requested_on && had_permit && !braking)
    {
        braking=friction_brake_active_diag=1u;brake_zero_seen=0u;brake_since=now;friction_brake_elapsed_ms_diag=0u;
        for (unsigned i=0u;i<2u;++i) brake_initial_speed[i]=speeds[i]; // 从关闭瞬间实际轮速开始。
        ResetLoader(); // 先停拨弹，制动期间不送料。
    }
    if (!had_permit) last_update=now; // 首次运行先建立调用间隔，不能借用上次停机时刻。
    const uint32_t elapsed=now-last_update;last_update=now;
    if (elapsed>20u) {RobotStopCommissioningFriction();return 0u;}
    enable_sent=had_permit=1u; // 许可已经通过当前代际检查。
    const float rate=speed_levels_rpm[speed_level]*0.104719755f;
    float refs[2]={pair_direction*rate,-pair_direction*rate};
    const uint32_t old_timeouts=friction_brake_timeouts_diag;
    if (braking && !BuildBrakeReferences(now,speeds,refs))
        return friction_brake_timeouts_diag==old_timeouts; // 正常完成成功返回，超时交给整车停止处理。
    float loader_ref=0.0f;
    if (!braking)
    {
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
        loader_ref=automatic ? LoaderReferenceAim(feed,now,speeds,rate) : LoaderReference(remote,now,speeds,rate);
#else
        (void)automatic;(void)feed;
        loader_ref=LoaderReference(remote,now,speeds,rate);
#endif
    }
    return CommitReferences(remote,refs,loader_ref,generation,automatic,feed); // 共用已验收的双轮和拨弹提交。
}
uint8_t CommissioningFrictionExternalStep(const RemoteControlSnapshot_s *remote,uint8_t on,uint32_t generation)
{
    return ExternalStep(remote,on,0u,0u,generation); // 原整车继续使用拨轮人工供弹。
}
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
uint8_t CommissioningFrictionExternalAimStep(const RemoteControlSnapshot_s *remote,uint8_t on,
    uint8_t feed,uint32_t generation)
{
    return ExternalStep(remote,on,1u,feed,generation);
}
#endif
#endif
