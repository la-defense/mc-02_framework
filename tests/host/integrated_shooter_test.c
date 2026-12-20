/** @file commissioning_friction_test.c
 * @brief 生产摩擦轮入口的开关手势、平滑升速、停止与失效测试；不连接电机。
 */
#include "commissioning_friction.h"
#include "dji_motor.h"
#include "remote_control.h"
#include "robot_safety.h"
#include "robot_control_feedback_runtime.h"
#include "platform_irq.h"
#include "platform_sync.h"
#include "test_check.h"
#include <math.h>
#include <string.h>
#if defined(MC02_PROFILE_COMMISSIONING_SHOOTER)
#define TEST_MOTORS 3u
#else
#define TEST_MOTORS 2u
#endif
static DJIMotorInstance motors[3];
static Motor_Init_Config_s created[3];
static unsigned count, fail_second, released, enable_requests,global_disables,source_writes;
static uint8_t enabled[3], permit=1u, final_valid=1u, fire;
static float refs[3];
static float first_nonzero_ref[3]; // 捕获开启后首次实际提交，用于检查目标是否直接到档位。
static uint32_t now;
static uint8_t feedback_valid=1u, follow_speed=1u;
static float measured_speed[2];
extern volatile uint32_t friction_brake_timeouts_diag;
extern volatile uint8_t friction_brake_active_diag;
static RemoteControlSnapshot_s remote;
uint32_t PlatformTimeNowMs(void){return now;}
PlatformIrqState_t PlatformIrqSaveAndDisable(void){return 0u;}
void PlatformIrqRestore(PlatformIrqState_t s){(void)s;}
DJIMotorInstance *DJIMotorInit(const Motor_Init_Config_s *c)
{
    TEST_CHECK(count<TEST_MOTORS);const unsigned index=count++;created[index]=*c;
    if(fail_second && index==fail_second)return NULL; // 注入第二台登记失败，验证第一台仍能回退。
    return &motors[index];
}
uint8_t DJIMotorRollbackStartup(DJIMotorInstance *m){TEST_CHECK(m>=&motors[0] && m<&motors[TEST_MOTORS]);++released;return 1u;}
void DJIMotorStop(DJIMotorInstance *m){enabled[m-motors]=0u;}
void DJIMotorEnable(DJIMotorInstance *m){enabled[m-motors]=1u;}
void DJIMotorSetRef(DJIMotorInstance *m,float ref){refs[m-motors]=ref;}
uint8_t DJIMotorSetRefForGeneration(DJIMotorInstance *m,float ref,uint32_t gen)
{
    TEST_CHECK(gen==9u);const unsigned index=(unsigned)(m-motors);refs[index]=ref;
    if(first_nonzero_ref[index]==0.0f && ref!=0.0f)first_nonzero_ref[index]=ref; // 记录生产入口接受的第一条非零目标。
    return 1u;
}
Motor_Feedback_Status_e DJIMotorGetFeedbackSnapshot(const DJIMotorInstance *m,uint32_t time,Motor_Feedback_Snapshot_s *out)
{
    const unsigned index=(unsigned)(m-motors);
    if(!feedback_valid || index>=2u)return MOTOR_FEEDBACK_NOT_READY;
    *out=(Motor_Feedback_Snapshot_s){.sample_sequence=1u,.speed={measured_speed[index],MOTOR_UNIT_RAD_S,MOTOR_REFERENCE_OUTPUT_AXIS,time,1u,1u}};
    return MOTOR_FEEDBACK_OK;
}
void RemoteControlGetSnapshot(RemoteControlSnapshot_s *out){*out=remote;}
uint8_t RemoteControlRecoveryStillValid(const RemoteControlSnapshot_s *r,uint32_t n){(void)r;(void)n;return final_valid;}
uint8_t RobotControlFeedbackPoll(const MessageFreshness_t *f){TEST_CHECK(f==NULL);return 1u;}
void RobotSafetySetRcOnline(uint8_t online){(void)online;}
void RobotSafetyRequestDisable(void){++global_disables;}
void RobotSafetyRequestEnable(void){++enable_requests;}
void RobotSafetyUpdate(void){}
uint8_t RobotSafetyPublishControlInputs(const RobotSafetyControlInputs_t *in){++source_writes;if(in)TEST_CHECK(in->mode==ROBOT_CONTROL_MANUAL && !in->manual_fire_requested && in->manual.source_time_ms==remote.radio_source_time_ms);return 1u;}
uint8_t RobotSafetyGetSnapshot(RobotSafetySnapshot_t *out){memset(out,0,sizeof(*out));out->control_generation=9u;return 1u;}
uint8_t RobotSafetyGetOutputPermitsForGeneration(uint32_t n,uint32_t gen,RobotControlPermits_t *out,uint8_t *active){(void)n;TEST_CHECK(gen==9u);*active=1u;*out=(RobotControlPermits_t){.functions=permit?ROBOT_CONTROL_ALL:0u,.friction_test_only=1u,.loader_test_only=(TEST_MOTORS==3u),.fire_allowed=fire,
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
 .gimbal_source=ROBOT_CONTROL_SOURCE_VISION,
#endif
 };return 1u;}
uint8_t EstopIsLatched(void){return 0u;}
uint8_t EstopClearAfterDialRelease(uint32_t ms){TEST_CHECK(ms==1000u);return 1u;}

static uint8_t Cycle(uint8_t on)
{
    now+=2u;remote.radio_source_time_ms=now;remote.radio_sequence++;
    uint8_t ok=CommissioningFrictionExternalStep(&remote,on,9u);
    if(follow_speed)for(unsigned i=0u;i<2u;++i)if(enabled[i])measured_speed[i]=refs[i];
    return ok;
}
static void Run(uint32_t ms,uint8_t on){for(unsigned n=0u;n<ms;n+=2u)TEST_CHECK(Cycle(on));}
static void Stopped(void){for(unsigned i=0u;i<3u;++i)TEST_CHECK(!enabled[i] && refs[i]==0.0f);}
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
static uint8_t VisionCycle(uint8_t mode)
{
    now+=2u;remote.radio_source_time_ms=now;remote.radio_sequence++;
    const uint8_t ok=CommissioningFrictionExternalVisionStep(&remote,mode,9u);
    if(follow_speed)for(unsigned i=0u;i<2u;++i)if(enabled[i])measured_speed[i]=refs[i];
    return ok;
}
static void VisionModes(void)
{
    follow_speed=1u;RobotStopCommissioningFriction();measured_speed[0]=measured_speed[1]=0.0f;
    TEST_CHECK(VisionCycle(2u) && enabled[0] && enabled[1] && !enabled[2]); // 首帧mode 2先升双轮，不能在零转速送料。
    for(unsigned i=0u;i<55u;++i)TEST_CHECK(VisionCycle(2u));
    TEST_CHECK(enabled[2] && refs[2]==-6.0f);
    // 模拟误把跟踪帧交给发射入口。上一拍三台电机都在运行，本拍必须全部撤销。
    TEST_CHECK(!VisionCycle(1u));
    Stopped();
    TEST_CHECK(!CommissioningFrictionExternalNeedsPermit(0u)); // 不续用上次制动或运行许可。
    TEST_CHECK(!VisionCycle(1u)); // 连续跟踪不能重开双轮。
    Stopped();
    TEST_CHECK(VisionCycle(2u) && !enabled[2]); // 旧的双轮稳定时间已经清零。
    TEST_CHECK(!VisionCycle(1u));
    Stopped();
    TEST_CHECK(!VisionCycle(3u)); // 未定义的模式也不能保留参考。
    Stopped();
    TEST_CHECK(!VisionCycle(0u));Stopped();
    permit=0u;TEST_CHECK(!VisionCycle(2u));Stopped();permit=1u;
    fire=1u;TEST_CHECK(!VisionCycle(2u));Stopped();fire=0u;
    feedback_valid=0u;TEST_CHECK(!VisionCycle(2u));Stopped();feedback_valid=1u;
    final_valid=0u;TEST_CHECK(!VisionCycle(2u));Stopped();final_valid=1u;
}
#endif
int main(void)
{
    Robot_Config_s config={0};
    config.shoot_param.friction_motor_config=(Motor_Init_Config_s){.motor_type=M3508,.can_init_config={.can_bus=PLATFORM_CAN_BUS_2},.output_axis={1.0f,MOTOR_AXIS_DIRECTION_NORMAL}};
    config.shoot_param.friction_motor_id[0]=8u;config.shoot_param.friction_motor_id[1]=4u;
    config.shoot_param.loader_motor_config=(Motor_Init_Config_s){.motor_type=M3508,.can_init_config={.can_bus=PLATFORM_CAN_BUS_2,.tx_id=7u},.output_axis={19.0f,MOTOR_AXIS_DIRECTION_NORMAL}};
    TEST_CHECK(CommissioningFrictionInit(&config));
    remote.remote_online=1u;remote.input.rc.switch_left=RC_SW_UP;remote.input.rc.switch_right=RC_SW_UP;
    TEST_CHECK(Cycle(1u));TEST_CHECK(fabsf(refs[0]-628.318531f)<0.002f && fabsf(refs[1]+628.318531f)<0.002f);
    Run(250u,1u);
    for(unsigned wait=0u;wait<30u;++wait){now+=2u;CommissioningFrictionExternalSuspend();Stopped();}
    TEST_CHECK(Cycle(1u));Run(250u,1u); // 切档时等待新帧可超过20ms，仍无旧目标输出，恢复后重新回中。
    remote.input.rc.dial=330;TEST_CHECK(Cycle(1u) && enabled[2] && refs[2]==-3.0f);
    remote.input.rc.dial=-330;TEST_CHECK(Cycle(1u) && refs[2]==3.0f);
    TEST_CHECK(Cycle(0u) && friction_brake_active_diag && !enabled[2] && refs[2]==0.0f);
    Run(3200u,0u);Stopped();TEST_CHECK(!friction_brake_active_diag && friction_brake_timeouts_diag==0u);
    TEST_CHECK(Cycle(1u));Run(300u,1u);TEST_CHECK(!enabled[2]); // 一直偏转不能在重开后自动送料。
    remote.input.rc.dial=0;Run(250u,1u);remote.input.rc.dial=660;TEST_CHECK(Cycle(1u) && refs[2]==-6.0f);
    permit=0u;TEST_CHECK(!Cycle(1u));Stopped();permit=1u;
    TEST_CHECK(Cycle(1u));Run(300u,1u);RobotStopCommissioningFriction();Stopped();
    TEST_CHECK(!global_disables && !source_writes && !enable_requests); // 只有整车仲裁者可写全局来源与使能。
    TEST_CHECK(Cycle(1u));feedback_valid=0u;TEST_CHECK(!Cycle(0u));Stopped();feedback_valid=1u;
    TEST_CHECK(Cycle(1u));follow_speed=0u;TEST_CHECK(Cycle(0u));
    for(unsigned i=0u;i<1999u;++i)TEST_CHECK(Cycle(0u));
    TEST_CHECK(!Cycle(0u) && friction_brake_timeouts_diag==1u);Stopped(); // 物理不减速时4秒超时，不能假称停稳。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    VisionModes();
#endif
    return 0;
}
