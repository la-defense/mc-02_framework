/** @file commissioning_loader.c
 * @brief 双下且拨轮回中满1秒后才允许手动低速正反；其他开关、失联与过期立即停。
 */
#include "commissioning_loader.h"
#include "dji_motor.h"
#include "remote_control.h"
#include "robot_safety.h"
#include "robot_control_feedback_runtime.h"
#include "platform_irq.h"
#include "platform_sync.h"
#include <math.h>
#include <stdlib.h>
static DJIMotorInstance *loader_test_motor;
static uint8_t armed, neutral_seen, had_permit;
static uint32_t neutral_since;
static const float loader_test_max_rad_s = 6.0f; // 用户要求3rad/s再翻倍，保留速度闭环；输出轴约57.3rpm，带载另行验收。
volatile float loader_test_ref_diag; // rad/s，供探针区分回中与正反测试。
static void StopReference(void)
{
    if (loader_test_motor != NULL) {DJIMotorStop(loader_test_motor);DJIMotorSetRef(loader_test_motor,0.0f);}
    loader_test_ref_diag=0.0f;
}
void RobotStopCommissioningLoader(void)
{
    RobotSafetyRequestDisable(); // 先撤销机构许可，阻止旧参考继续发送。
    (void)RobotSafetyPublishControlInputs(NULL); // 丢弃旧遥控来源，恢复后必须提供新输入。
    StopReference(); // 停止驱动并清零只读诊断参考。
    armed=neutral_seen=had_permit=0u; // 清除回中计时和已使能状态，不能恢复上次偏转。
}
uint8_t CommissioningLoaderInit(const Robot_Config_s *config)
{
    if (config == NULL || loader_test_motor != NULL) return 0u;
    Motor_Init_Config_s motor=config->shoot_param.loader_motor_config;
    if (motor.motor_type != M3508 || motor.can_init_config.can_bus != PLATFORM_CAN_BUS_2 ||
        motor.can_init_config.tx_id != 7u || motor.output_axis.gear_ratio != 19.0f) return 0u;
    motor.output_role=MOTOR_OUTPUT_LOADER_TEST;
    motor.output_axis.direction=MOTOR_AXIS_DIRECTION_NORMAL; // 本轮只定义协议正负，尚不定义送料方向。
    motor.controller_setting_init_config.outer_loop_type=SPEED_LOOP;
    motor.controller_setting_init_config.close_loop_type=SPEED_LOOP;
    motor.controller_setting_init_config.feedforward_flag=FEEDFORWARD_NONE;
    motor.controller_param_init_config.speed_PID=(PID_Init_Config_s){.Kp=3000.0f,.Ki=0,.Kd=0,
        .MaxOut=12000.0f,.DtMin_s=0.0001f,.DtMax_s=0.02f}; // 用户指定压弹／弹链负载的原始输出上限；本轮仍仅空仓。
    loader_test_motor=DJIMotorInit(&motor);
    return loader_test_motor != NULL;
}
uint8_t CommissioningLoaderReleaseStartup(void)
{
    if (loader_test_motor == NULL) return 1u;
    if (!DJIMotorRollbackStartup(loader_test_motor)) return 0u;
    loader_test_motor=NULL;
    return 1u;
}
void CommissioningLoaderTask(void)
{
    if (loader_test_motor == NULL) return;
    RemoteControlSnapshot_s remote={0};RemoteControlGetSnapshot(&remote); // 复制本轮遥控与接收时刻。
    const uint32_t now=PlatformTimeNowMs(); // 后续来源期限和回中计时共用当前时刻。
    const uint8_t fresh=remote.remote_online && remote.radio_sequence != 0u &&
        now-remote.radio_source_time_ms <= REMOTE_RADIO_LEASE_MS; // 只有真实新接收的无线电帧可以续期。
    RobotSafetySetRcOnline(fresh); // 把失联交给既有停止处理，不能用调用时刻伪造新鲜输入。
    (void)RobotControlFeedbackPoll(NULL); // 只绑定拨弹测试电机，真实速度反馈决定许可。
    if (!fresh || remote.input.rc.switch_left != RC_SW_DOWN || remote.input.rc.switch_right != RC_SW_DOWN)
    {RobotStopCommissioningLoader();RobotSafetyUpdate();return;} // 非双下或失联时撤销许可并清除回中记录。
    if (!armed)
    {
        StopReference(); // 等待回中时保持零输出。
        if (abs(remote.input.rc.dial)>40) {neutral_seen=0u;return;} // 不能带偏转使能。
        if (!neutral_seen) {neutral_seen=1u;neutral_since=now;return;} // 从第一次检测到回中开始计时。
        if (now-neutral_since<1000u) return; // 连续回中不足1秒不能请求使能。
        if (EstopIsLatched() && !EstopClearAfterDialRelease(1000u)) return; // 仅满足既有释放条件才能解除急停。
        RobotSafetyRequestEnable();armed=1u; // 此处仅请求许可，实际写入仍要检查机构和代际。
    }
    RobotSafetyControlInputs_t inputs={.mode=ROBOT_CONTROL_MANUAL,
        .manual={remote.radio_source_time_ms,REMOTE_RADIO_LEASE_MS,1u}}; // 保留无线电源时刻，不延长输入期限。
    if (!RobotSafetyPublishControlInputs(&inputs)) {RobotStopCommissioningLoader();return;} // 来源发布失败立即停止。
    RobotSafetyUpdate(); // 先按本轮输入计算许可，再取同一代际。
    RobotSafetySnapshot_t safety;RobotControlPermits_t permits;uint8_t active=0u;
    if (!RobotSafetyGetSnapshot(&safety) ||
        !RobotSafetyGetOutputPermitsForGeneration(now,safety.control_generation,&permits,&active) ||
        !active || !permits.loader_test_only || permits.functions!=ROBOT_CONTROL_SHOOTER || permits.fire_allowed)
    {if (had_permit) RobotStopCommissioningLoader();else StopReference();return;} // 启动可等待首个许可；运行中丢失许可必须重新回中。
    had_permit=1u; // 记录已进入运行态，后续失效不能沿用本轮使能。
    const int dial=remote.input.rc.dial;
    const float requested=abs(dial)<=40 ? 0.0f : -(float)dial/660.0f*loader_test_max_rad_s; // 用户要求反转拨轮映射；满幅仍为6rad/s，送料安装方向不改。
    const float reference=fminf(fmaxf(requested,-loader_test_max_rad_s),loader_test_max_rad_s); // 正反两侧使用同一上限。
    const PlatformIrqState_t previous=PlatformIrqSaveAndDisable(); // 防止检查到写参考之间被新停止帧打断。
    if (!RemoteControlRecoveryStillValid(&remote,PlatformTimeNowMs())) StopReference(); // 接收端已更新或期限已过时停止。
    else if (reference == 0.0f) StopReference(); // 回中不用等速度积分清除，直接停止驱动。
    else
    {
        DJIMotorEnable(loader_test_motor); // 非零速度才开启测试电机。
        if (DJIMotorSetRefForGeneration(loader_test_motor,reference,safety.control_generation))
            loader_test_ref_diag=reference; // 只有当前许可接受参考后才公布诊断值。
        else StopReference(); // 代际不匹配或测试许可失效时停止。
    }
    PlatformIrqRestore(previous); // 恢复进入本段之前的中断状态。
}
