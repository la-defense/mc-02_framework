#ifndef MC02_SHOOT_FAKE_DJI_MOTOR_H
#define MC02_SHOOT_FAKE_DJI_MOTOR_H
#include <stdint.h>
#include "robot_messages.h"
typedef struct { float total_angle; } Shoot_Motor_Measure_s;
typedef struct {
    Shoot_Motor_Measure_s measure;
    Motor_Output_Axis_Config_s output_axis;
    float ref;
    uint8_t enabled;
    Closeloop_Type_e close_loop_type;
    Closeloop_Type_e outer_loop;
} DJIMotorInstance;
typedef struct {
    uint8_t online, enabled;
    float speed_aps, angle_single_round, total_angle;
    int16_t current;
    uint8_t temperature;
} DJIMotorSummary_t;
DJIMotorInstance *DJIMotorInit(const Motor_Init_Config_s *config);
uint8_t DJIMotorRollbackStartup(DJIMotorInstance *motor);
void DJIMotorSetRef(DJIMotorInstance *motor, float ref);
uint8_t DJIMotorSetRefForGeneration(DJIMotorInstance *motor, float ref, uint32_t generation); // 测试替身复核发射命令的安全代际。
void DJIMotorStop(DJIMotorInstance *motor);
void DJIMotorEnable(DJIMotorInstance *motor);
void DJIMotorOuterLoop(DJIMotorInstance *motor, Closeloop_Type_e loop);
void DJIMotorGetSummary(DJIMotorInstance *motor, DJIMotorSummary_t *summary);
Motor_Feedback_Status_e DJIMotorGetFeedbackSnapshot(const DJIMotorInstance *motor,
                                                     uint32_t now_ms,
                                                     Motor_Feedback_Snapshot_s *snapshot);
extern DJIMotorInstance shoot_fake_motors[5];
extern uint32_t shoot_fake_motor_init_count;
#endif
