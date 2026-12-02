/** @file commissioning_loader_test.c
 * @brief 用生产测试入口检查空仓拨轮使能、停机和真实来源期限；不运行电机。
 */
#include "commissioning_loader.h"
#include "dji_motor.h"
#include "remote_control.h"
#include "robot_safety.h"
#include "robot_control_feedback_runtime.h"
#include "platform_irq.h"
#include "platform_sync.h"
#include "test_check.h"
#include <string.h>
static DJIMotorInstance motor;
static Motor_Init_Config_s created;
static unsigned init_count, enabled, enable_requests, stops;
static float reference;
static uint32_t now;
static uint8_t permit=1u, final_valid=1u, fire;
static RemoteControlSnapshot_s remote;
uint32_t PlatformTimeNowMs(void){return now;}
PlatformIrqState_t PlatformIrqSaveAndDisable(void){return 0u;}
void PlatformIrqRestore(PlatformIrqState_t x){(void)x;}
DJIMotorInstance *DJIMotorInit(const Motor_Init_Config_s *c){created=*c;++init_count;return &motor;}
uint8_t DJIMotorRollbackStartup(DJIMotorInstance *m){(void)m;return 1u;}
void DJIMotorStop(DJIMotorInstance *m){(void)m;enabled=0u;++stops;}
void DJIMotorEnable(DJIMotorInstance *m){(void)m;enabled=1u;}
void DJIMotorSetRef(DJIMotorInstance *m,float ref){(void)m;reference=ref;}
uint8_t DJIMotorSetRefForGeneration(DJIMotorInstance *m,float ref,uint32_t gen)
{TEST_CHECK(m==&motor && gen==9u);reference=ref;return 1u;}
void RemoteControlGetSnapshot(RemoteControlSnapshot_s *out){*out=remote;}
uint8_t RemoteControlRecoveryStillValid(const RemoteControlSnapshot_s *r,uint32_t n){(void)r;(void)n;return final_valid;}
uint8_t RobotControlFeedbackPoll(const MessageFreshness_t *p){TEST_CHECK(p==NULL);return 1u;}
void RobotSafetySetRcOnline(uint8_t online){(void)online;}
void RobotSafetyRequestDisable(void){enabled=0u;}
void RobotSafetyRequestEnable(void){++enable_requests;}
void RobotSafetyUpdate(void){}
uint8_t RobotSafetyPublishControlInputs(const RobotSafetyControlInputs_t *in)
{if(in!=NULL)TEST_CHECK(in->mode==ROBOT_CONTROL_MANUAL && in->manual.source_time_ms==remote.radio_source_time_ms && !in->manual_fire_requested);return 1u;}
uint8_t RobotSafetyGetSnapshot(RobotSafetySnapshot_t *out){memset(out,0,sizeof(*out));out->control_generation=9u;return 1u;}
uint8_t RobotSafetyGetOutputPermitsForGeneration(uint32_t n,uint32_t gen,RobotControlPermits_t *out,uint8_t *active)
{(void)n;TEST_CHECK(gen==9u);*active=1u;*out=(RobotControlPermits_t){.functions=permit?ROBOT_CONTROL_SHOOTER:0u,.loader_test_only=1u,.fire_allowed=fire};return 1u;}
uint8_t EstopIsLatched(void){return 0u;}
uint8_t EstopClearAfterDialRelease(uint32_t ms){TEST_CHECK(ms==1000u);return 1u;}
static void Cycle(uint32_t n,int dial)
{now=n;remote.radio_source_time_ms=n;remote.radio_sequence++;remote.input.rc.dial=(int16_t)dial;CommissioningLoaderTask();}
int main(void)
{
    Robot_Config_s config={0};
    config.shoot_param.loader_motor_config=(Motor_Init_Config_s){.motor_type=M3508,
        .can_init_config={.can_bus=PLATFORM_CAN_BUS_2,.tx_id=7u},.output_axis={19.0f,MOTOR_AXIS_DIRECTION_NORMAL}};
    TEST_CHECK(CommissioningLoaderInit(&config));
    TEST_CHECK(init_count==1u && created.output_role==MOTOR_OUTPUT_LOADER_TEST && created.controller_param_init_config.speed_PID.MaxOut==12000.0f);
    remote.remote_online=1u;remote.input.rc.switch_left=remote.input.rc.switch_right=RC_SW_DOWN;
    Cycle(0u,660);Cycle(1500u,660);TEST_CHECK(!enabled && !enable_requests);
    Cycle(1501u,0);Cycle(2500u,0);TEST_CHECK(!enable_requests);
    Cycle(2501u,0);TEST_CHECK(enable_requests==1u && reference==0.0f && !enabled);
    Cycle(2503u,660);TEST_CHECK(enabled && reference==6.0f);
    Cycle(2504u,330);TEST_CHECK(enabled && reference==3.0f); // 半幅必须给半速，不能仅按正负决定固定转速。
    Cycle(2505u,-660);TEST_CHECK(enabled && reference==-6.0f);
    Cycle(2506u,-330);TEST_CHECK(enabled && reference==-3.0f); // 反向幅度也保持线性对应。
    Cycle(2507u,0);TEST_CHECK(!enabled && reference==0.0f);
    Cycle(2509u,400);remote.input.rc.switch_right=RC_SW_UP;Cycle(2511u,400);
    TEST_CHECK(!enabled && reference==0.0f);
    remote.input.rc.switch_right=RC_SW_DOWN;Cycle(2513u,400);TEST_CHECK(!enabled);
    Cycle(2515u,0);Cycle(3515u,0);Cycle(3517u,400);TEST_CHECK(enabled);
    permit=0u;Cycle(3519u,400);TEST_CHECK(!enabled && reference==0.0f);
    permit=1u;Cycle(3521u,400);TEST_CHECK(!enabled); // 许可失效后必须再次回中，不能自动重放偏转。
    Cycle(3523u,0);Cycle(4523u,0);fire=1u;Cycle(4525u,660);TEST_CHECK(!enabled);
    fire=0u;Cycle(4527u,0);Cycle(5527u,0);final_valid=0u;Cycle(5529u,660);TEST_CHECK(!enabled);
    final_valid=1u;Cycle(5531u,0);Cycle(6531u,0);Cycle(6533u,660);TEST_CHECK(enabled);
    now=remote.radio_source_time_ms+REMOTE_RADIO_LEASE_MS+1u;CommissioningLoaderTask();TEST_CHECK(!enabled && reference==0.0f);
    return 0;
}
