/** @file integrated_aim_shooter_test.c
 * @brief 用生产发射入口核对视觉送料等待、换档及过期停止；不连接电机。
 */
#include "commissioning_friction.h"
#include "dji_motor.h"
#include "master_process.h"
#include "platform_irq.h"
#include "robot_safety.h"
#include "test_check.h"
#include <math.h>
#include <string.h>
static DJIMotorInstance motors[3];
static float refs[3],speeds[2];
static uint8_t enabled[3],vision_mode=1u,vision_fresh=1u,radio_valid=1u;
static uint32_t now=1000u,vision_rx_ms=1000u;
uint32_t PlatformTimeNowMs(void){return now;}
PlatformIrqState_t PlatformIrqSaveAndDisable(void){return 0u;}
void PlatformIrqRestore(PlatformIrqState_t state){(void)state;}
void VisionGetSnapshot(Vision_Recv_s *frame,Vision_Status_t *status)
{
    *frame=(Vision_Recv_s){.mode=vision_mode};
    *status=(Vision_Status_t){.online=1u,.has_valid_frame=1u,.last_rx_ms=vision_rx_ms};
}
DJIMotorInstance *DJIMotorInit(const Motor_Init_Config_s *config)
{static unsigned next;TEST_CHECK(config && next<3u);return &motors[next++];}
uint8_t DJIMotorRollbackStartup(DJIMotorInstance *motor){(void)motor;return 1u;}
void DJIMotorStop(DJIMotorInstance *motor){enabled[motor-motors]=0u;}
void DJIMotorEnable(DJIMotorInstance *motor){enabled[motor-motors]=1u;}
void DJIMotorSetRef(DJIMotorInstance *motor,float ref){refs[motor-motors]=ref;}
uint8_t DJIMotorSetRefForGeneration(DJIMotorInstance *motor,float ref,uint32_t generation)
{TEST_CHECK(generation==9u);refs[motor-motors]=ref;return 1u;}
Motor_Feedback_Status_e DJIMotorGetFeedbackSnapshot(const DJIMotorInstance *motor,uint32_t stamp,
    Motor_Feedback_Snapshot_s *output)
{
    const unsigned index=(unsigned)(motor-motors);
    if(index>=2u)return MOTOR_FEEDBACK_NOT_READY;
    *output=(Motor_Feedback_Snapshot_s){.sample_sequence=1u,
        .speed={speeds[index],MOTOR_UNIT_RAD_S,MOTOR_REFERENCE_OUTPUT_AXIS,stamp,1u,1u}};
    return MOTOR_FEEDBACK_OK;
}
uint8_t RemoteControlRecoveryStillValid(const RemoteControlSnapshot_s *remote,uint32_t stamp)
{(void)remote;(void)stamp;return radio_valid;}
uint8_t RobotSafetyGetOutputPermitsForGeneration(uint32_t stamp,uint32_t generation,
    RobotControlPermits_t *permits,uint8_t *active)
{
    (void)stamp;TEST_CHECK(generation==9u);*active=1u;
    *permits=(RobotControlPermits_t){.functions=ROBOT_CONTROL_SHOOTER,
        .friction_test_only=1u,.loader_test_only=1u,.fire_allowed=0u};
    return 1u;
}
static uint8_t Step(const RemoteControlSnapshot_s *remote,uint8_t mode)
{
    now+=2u;vision_mode=mode;if(vision_fresh)vision_rx_ms=now;
    const uint8_t ok=CommissioningFrictionExternalAimStep(remote,1u,mode==2u,9u);
    for(unsigned i=0u;i<2u;++i)if(enabled[i])speeds[i]=refs[i];
    return ok;
}
int main(void)
{
    Robot_Config_s config={0};RemoteControlSnapshot_s remote={0};
    config.shoot_param.friction_motor_config=(Motor_Init_Config_s){.motor_type=M3508,
        .can_init_config={.can_bus=PLATFORM_CAN_BUS_2},.output_axis={1.0f,MOTOR_AXIS_DIRECTION_NORMAL}};
    config.shoot_param.friction_motor_id[0]=8u;config.shoot_param.friction_motor_id[1]=4u;
    config.shoot_param.loader_motor_config=(Motor_Init_Config_s){.motor_type=M3508,
        .can_init_config={.can_bus=PLATFORM_CAN_BUS_2,.tx_id=7u},
        .output_axis={19.0f,MOTOR_AXIS_DIRECTION_NORMAL}};
    TEST_CHECK(CommissioningFrictionInit(&config));
    // mode 2先转摩擦轮；即使反馈已到目标，前100ms也不送料。
    TEST_CHECK(Step(&remote,2u));TEST_CHECK(fabsf(refs[0]-628.318531f)<0.002f && refs[2]==0.0f);
    for(unsigned i=0u;i<50u;++i)TEST_CHECK(Step(&remote,2u) && refs[2]==0.0f);
    TEST_CHECK(Step(&remote,2u) && enabled[2] && refs[2]==-6.0f);
    TEST_CHECK(Step(&remote,1u) && !enabled[2] && refs[2]==0.0f); // 2→1立即停拨弹。
    TEST_CHECK(Step(&remote,2u) && refs[2]==-6.0f); // 双轮持续就绪可直接恢复送料。
    vision_fresh=0u;now+=51u;
    TEST_CHECK(!CommissioningFrictionExternalAimStep(&remote,1u,1u,9u));
    for(unsigned i=0u;i<3u;++i)TEST_CHECK(!enabled[i] && refs[i]==0.0f); // 最终提交处重新检查视觉期限。
    return 0;
}
