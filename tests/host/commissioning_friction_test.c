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
static DJIMotorInstance motors[2];
static Motor_Init_Config_s created[2];
static unsigned count, fail_second, released, enable_requests;
static uint8_t enabled[2], permit=1u, final_valid=1u, fire;
static float refs[2];
static uint32_t now;
static RemoteControlSnapshot_s remote;
uint32_t PlatformTimeNowMs(void){return now;}
PlatformIrqState_t PlatformIrqSaveAndDisable(void){return 0u;}
void PlatformIrqRestore(PlatformIrqState_t s){(void)s;}
DJIMotorInstance *DJIMotorInit(const Motor_Init_Config_s *c)
{
    TEST_CHECK(count<2u);const unsigned index=count++;created[index]=*c;
    if(fail_second && index==1u)return NULL; // 注入第二台登记失败，验证第一台仍能回退。
    return &motors[index];
}
uint8_t DJIMotorRollbackStartup(DJIMotorInstance *m){TEST_CHECK(m==&motors[0] || m==&motors[1]);++released;return 1u;}
void DJIMotorStop(DJIMotorInstance *m){enabled[m-motors]=0u;}
void DJIMotorEnable(DJIMotorInstance *m){enabled[m-motors]=1u;}
void DJIMotorSetRef(DJIMotorInstance *m,float ref){refs[m-motors]=ref;}
uint8_t DJIMotorSetRefForGeneration(DJIMotorInstance *m,float ref,uint32_t gen){TEST_CHECK(gen==9u);refs[m-motors]=ref;return 1u;}
void RemoteControlGetSnapshot(RemoteControlSnapshot_s *out){*out=remote;}
uint8_t RemoteControlRecoveryStillValid(const RemoteControlSnapshot_s *r,uint32_t n){(void)r;(void)n;return final_valid;}
uint8_t RobotControlFeedbackPoll(const MessageFreshness_t *f){TEST_CHECK(f==NULL);return 1u;}
void RobotSafetySetRcOnline(uint8_t online){(void)online;}
void RobotSafetyRequestDisable(void){}
void RobotSafetyRequestEnable(void){++enable_requests;}
void RobotSafetyUpdate(void){}
uint8_t RobotSafetyPublishControlInputs(const RobotSafetyControlInputs_t *in){if(in)TEST_CHECK(in->mode==ROBOT_CONTROL_MANUAL && !in->manual_fire_requested && in->manual.source_time_ms==remote.radio_source_time_ms);return 1u;}
uint8_t RobotSafetyGetSnapshot(RobotSafetySnapshot_t *out){memset(out,0,sizeof(*out));out->control_generation=9u;return 1u;}
uint8_t RobotSafetyGetOutputPermitsForGeneration(uint32_t n,uint32_t gen,RobotControlPermits_t *out,uint8_t *active){(void)n;TEST_CHECK(gen==9u);*active=1u;*out=(RobotControlPermits_t){.functions=permit?ROBOT_CONTROL_SHOOTER:0u,.friction_test_only=1u,.fire_allowed=fire};return 1u;}
uint8_t EstopIsLatched(void){return 0u;}
uint8_t EstopClearAfterDialRelease(uint32_t ms){TEST_CHECK(ms==1000u);return 1u;}

static void Cycle(uint32_t n,uint8_t right)
{now=n;remote.radio_source_time_ms=n;remote.radio_sequence++;remote.input.rc.switch_right=right;CommissioningFrictionTask();}
static void Run(uint32_t ms,uint8_t right)
{const uint32_t end=now+ms;while(now<end)Cycle(now+2u,right);}
static void Gesture(void)
{Run(120u,RC_SW_MID);Run(60u,RC_SW_UP);Run(60u,RC_SW_MID);}
static void Stopped(void){TEST_CHECK(!enabled[0] && !enabled[1] && refs[0]==0.0f && refs[1]==0.0f);}
static void Running(void){TEST_CHECK(enabled[0] && enabled[1] && refs[0]>0.0f && refs[1]<0.0f && fabsf(refs[0]+refs[1])<0.001f);}
int main(int argc,char **argv)
{
    (void)argv;fail_second=argc>1;
    Robot_Config_s config={0};
    config.shoot_param.friction_motor_config=(Motor_Init_Config_s){.motor_type=M3508,.can_init_config={.can_bus=PLATFORM_CAN_BUS_2},.output_axis={1.0f,MOTOR_AXIS_DIRECTION_NORMAL}};
    config.shoot_param.friction_motor_id[0]=8u;config.shoot_param.friction_motor_id[1]=4u;
    if(fail_second){TEST_CHECK(!CommissioningFrictionInit(&config));TEST_CHECK(CommissioningFrictionReleaseStartup() && released==1u);return 0;}
    TEST_CHECK(CommissioningFrictionInit(&config));TEST_CHECK(count==2u && created[0].can_init_config.tx_id==8u && created[1].can_init_config.tx_id==4u);
    TEST_CHECK(created[0].output_axis.gear_ratio==1.0f && created[0].controller_param_init_config.speed_PID.MaxOut==2000.0f);
    remote.remote_online=1u;remote.input.rc.switch_left=RC_SW_DOWN;
    Run(200u,RC_SW_UP);Stopped();TEST_CHECK(!enable_requests); // 启动停在上档不能误开。
    Run(120u,RC_SW_MID);Run(20u,RC_SW_UP);Run(60u,RC_SW_MID);Stopped(); // 太短的上档抖动作废。
    Gesture();Running();
    float previous=refs[0];
    for(unsigned n=0u;n<500u;++n){Cycle(now+2u,RC_SW_MID);TEST_CHECK(refs[0]-previous<=0.126f);previous=refs[0];}
    TEST_CHECK(fabsf(refs[0]-62.8318531f)<0.002f);
    remote.input.rc.dial=-660;remote.input.rc.rocker_r_=660;Run(20u,RC_SW_MID);Running();
    remote.input.rc.dial=660;remote.input.rc.rocker_r_=-660;Run(20u,RC_SW_MID);TEST_CHECK(fabsf(refs[0]-62.8318531f)<0.002f); // 旋钮和摇杆不影响目标。
    Run(800u,RC_SW_UP);Run(120u,RC_SW_MID);Running(); // 长按上档不算完整快速手势。
    Gesture();Stopped();Run(1000u,RC_SW_MID);Stopped(); // 同一手势关闭后不会在中档重复翻转。
    remote.input.rc.switch_right=RC_SW_UP;
    for(unsigned n=0u;n<10u;++n){now+=2u;CommissioningFrictionTask();Stopped();} // 同一无线序号不完成新手势。
    Gesture();Running();permit=0u;Cycle(now+2u,RC_SW_MID);Stopped();permit=1u;Run(200u,RC_SW_MID);Stopped();
    Gesture();Running();fire=1u;Cycle(now+2u,RC_SW_MID);Stopped();fire=0u;Run(120u,RC_SW_MID);Stopped();
    Gesture();Running();remote.input.rc.switch_left=RC_SW_UP;Cycle(now+2u,RC_SW_MID);Stopped();remote.input.rc.switch_left=RC_SW_DOWN;Run(120u,RC_SW_MID);Stopped();
    Gesture();Running();Cycle(now+2u,RC_SW_DOWN);Stopped();Run(120u,RC_SW_MID);Stopped(); // 右下档立即停止。
    Gesture();Running();now=remote.radio_source_time_ms+REMOTE_RADIO_LEASE_MS+1u;CommissioningFrictionTask();Stopped();Run(120u,RC_SW_MID);Stopped();
    final_valid=0u;Gesture();Stopped();final_valid=1u;Run(120u,RC_SW_MID);Stopped(); // 最后提交检查失败不能重放开请求。
    Gesture();Running();Cycle(now+21u,RC_SW_MID);Stopped(); // 来源新鲜但调用间隔异常也停止。
    permit=0u;Gesture();Stopped();Run(60u,RC_SW_MID);permit=1u;Run(20u,RC_SW_MID);Running(); // 初次许可等待的时间不计入升速。
    RobotStopCommissioningFriction();permit=0u;Gesture();Run(120u,RC_SW_MID);Stopped();permit=1u;Run(120u,RC_SW_MID);Stopped(); // 等待超时后恢复许可不会自行启动。
    TEST_CHECK(CommissioningFrictionReleaseStartup() && released==2u);
    return 0;
}
