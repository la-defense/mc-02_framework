/** @file commissioning_friction.c
 * @brief 右开关中→上→中切换固定600rpm双轮；左开关总许可，仅空仓测试。
 */
#include "commissioning_friction.h"
#include "dji_motor.h"
#include "remote_control.h"
#include "robot_safety.h"
#include "robot_control_feedback_runtime.h"
#include "platform_irq.h"
#include "platform_sync.h"
#include <math.h>
#include <stdlib.h>
static DJIMotorInstance *friction_test_motors[2];
static uint8_t requested_on, enable_sent, had_permit, gesture_phase, middle_seen;
static uint32_t gesture_since, last_radio_sequence, request_since, enable_since, last_update;
static float ramp_rate;
volatile float friction_test_refs_diag[2]; // 转子协议rad/s；当前左正右负，等待现场确认。
volatile uint8_t friction_test_on_diag; // 完整右开关手势切换的请求状态，不代表已取得电机许可。
static const float pair_direction=1.0f; // 改为−1可同时翻转两轮，始终保持等幅反向。
static const float max_rate=62.8318531f; // 直驱600rpm，未配置工作射速。
static const float acceleration=62.8318531f; // 600rpm/s，避免拨轮阶跃直接冲击轮组。
static void StopReferences(void)
{
    for (unsigned i=0u;i<2u;++i)
    {
        if (friction_test_motors[i] != NULL) {DJIMotorStop(friction_test_motors[i]);DJIMotorSetRef(friction_test_motors[i],0.0f);}
        friction_test_refs_diag[i]=0.0f; // 停止后诊断值不保留上次目标。
    }
    ramp_rate=0.0f; // 再次启动从零升速。
}
void RobotStopCommissioningFriction(void)
{
    RobotSafetyRequestDisable(); // 先撤销所有正在排队的旧许可。
    (void)RobotSafetyPublishControlInputs(NULL); // 失效来源不能续期。
    StopReferences(); // 清零双轮并停止驱动。
    requested_on=enable_sent=had_permit=gesture_phase=middle_seen=0u; // 失效后必须重新完成开关手势。
    last_radio_sequence=0u;friction_test_on_diag=0u;
}
uint8_t CommissioningFrictionReleaseStartup(void)
{
    uint8_t ok=1u;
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
    if (s->friction_motor_config.motor_type!=M3508 || s->friction_motor_config.output_axis.gear_ratio!=1.0f ||
        s->friction_motor_config.can_init_config.can_bus!=PLATFORM_CAN_BUS_2 ||
        s->friction_motor_id[0]!=8u || s->friction_motor_id[1]!=4u) return 0u;
    for (unsigned i=0u;i<2u;++i)
    {
        Motor_Init_Config_s motor=s->friction_motor_config; // 各轮用独立实例，不能共享PID历史。
        motor.can_init_config.tx_id=s->friction_motor_id[i]; // 左8、右4，其他槽位不登记。
        motor.output_role=MOTOR_OUTPUT_FRICTION; // 用途仍为摩擦轮，由模式3单独授权。
        motor.output_axis.direction=MOTOR_AXIS_DIRECTION_NORMAL; // 诊断协议符号直接对应转子反馈。
        motor.controller_setting_init_config.motor_reverse_flag=MOTOR_DIRECTION_NORMAL; // 方向只由下方候选参考符号指定一次。
        motor.controller_setting_init_config.outer_loop_type=SPEED_LOOP;
        motor.controller_setting_init_config.close_loop_type=SPEED_LOOP; // 电调处理内部电流环，应用只给速度环结果。
        motor.controller_setting_init_config.feedforward_flag=FEEDFORWARD_NONE;
        motor.controller_param_init_config.speed_PID=(PID_Init_Config_s){.Kp=60.0f,.Ki=0.0f,.Kd=0.0f,
            .MaxOut=2000.0f,.DtMin_s=0.0001f,.DtMax_s=0.02f}; // 初次转向检查使用低输出，尚不验工作负载。
        friction_test_motors[i]=DJIMotorInit(&motor); // 两台都登记完成后才能启动。
        if (friction_test_motors[i]==NULL)
        {
            (void)CommissioningFrictionReleaseStartup(); // 第二台失败时尝试撤销第一台，不能留下部分登记继续运行。
            return 0u; // 即使清理失败也保留失败指针并拒绝启动，整车会锁存初始化故障。
        }
    }
    return 1u;
}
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
    ObserveSwitch(&remote); // 拨轮和摇杆不再选择摩擦轮或转速。
    if (!requested_on)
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
    if (!RobotSafetyGetSnapshot(&safety) || !RobotSafetyGetOutputPermitsForGeneration(now,safety.control_generation,&permits,&active) ||
        !active || !permits.friction_test_only || permits.loader_test_only || permits.functions!=ROBOT_CONTROL_SHOOTER || permits.fire_allowed)
    {
        if (had_permit || now-enable_since>100u) RobotStopCommissioningFriction(); // 丢许可或启动等待超时后需重新打手势。
        else {StopReferences();last_update=now;} // 首次等待期间只更新升速起点，不跨过尚未取得许可的时间。
        return;
    }
    had_permit=1u;
    const uint32_t elapsed=now-last_update;last_update=now; // 升速使用实际调用间隔。
    if (elapsed>20u) {RobotStopCommissioningFriction();return;} // 长间隔不能一次跨过升速过程。
    const float step=acceleration*(float)elapsed*0.001f;
    ramp_rate+=fminf(max_rate-ramp_rate,step); // 两轮同时从零升到固定600rpm。
    const float refs[2]={pair_direction*ramp_rate,-pair_direction*ramp_rate}; // 一处符号控制两轮等幅反向。
    const PlatformIrqState_t irq=PlatformIrqSaveAndDisable(); // 最后检查到双轮提交之间不允许插入新停止帧。
    if (!RemoteControlRecoveryStillValid(&remote,PlatformTimeNowMs())) RobotStopCommissioningFriction();
    else
    {
        for (unsigned i=0u;i<2u;++i)
        {
            DJIMotorEnable(friction_test_motors[i]); // 两台同一代际，不再单轮选择。
            if (!DJIMotorSetRefForGeneration(friction_test_motors[i],refs[i],safety.control_generation))
            {RobotStopCommissioningFriction();break;} // 任一轮失败立即同时停止。
            friction_test_refs_diag[i]=refs[i]; // 仅公布实际接受的参考。
        }
    }
    PlatformIrqRestore(irq); // 恢复之前的中断状态。
}
