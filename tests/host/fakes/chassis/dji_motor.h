#ifndef MC02_HOST_CHASSIS_DJI_MOTOR_H
#define MC02_HOST_CHASSIS_DJI_MOTOR_H
#include <stddef.h>
#include <stdint.h>
#include "main.h"
// PID 参数复用生产声明，替身只记录电机调用。
#include "../../../../framework/modules/motor/motor_pid.h"
#include "../../../../framework/platform/api/platform_resources.h"
#include "../../../../framework/modules/motor/motor_output_role.h"
typedef PID_Init_Config_s ChassisPidConfig_s;
typedef struct { ChassisPidConfig_s speed_PID, current_PID; } ChassisControllerParam_s;
typedef struct {
    int angle_feedback_source, speed_feedback_source, outer_loop_type, close_loop_type;
    int motor_reverse_flag;
} ChassisControllerSetting_s;
typedef enum { MOTOR_AXIS_DIRECTION_REVERSE = -1, MOTOR_AXIS_DIRECTION_NORMAL = 1 } Motor_Axis_Direction_e;
typedef struct { float gear_ratio; Motor_Axis_Direction_e direction; } Motor_Output_Axis_Config_s;
typedef PlatformCanEndpoint_t ChassisCanConfig_s; // 与生产车型配置使用相同逻辑总线类型。
typedef struct {
    ChassisCanConfig_s can_init_config;
    ChassisControllerParam_s controller_param_init_config;
    ChassisControllerSetting_s controller_setting_init_config;
    Motor_Output_Axis_Config_s output_axis;
    int motor_type;
    MotorOutputRole_t output_role; // 保留生产配置中的机构身份。
    uint16_t dji_chassis_output_limit_raw; // 记录底盘交给每台轮电机的报文限幅。
} Motor_Init_Config_s;
typedef struct {
    float ref;
    uint8_t enabled;
    uint8_t feedback_online;       // 守护器通信状态，由测试单独控制。
    uint8_t feedback_speed_valid;  // 速度字段是否有效。
    uint8_t feedback_current_valid; // 电流字段是否有效。
    uint32_t feedback_age_ms;      // 测试指定的反馈年龄，超过20ms视为过期。
    uint32_t feedback_source_time_ms; // 估速测试提供的原始轮速接收时刻。
    uint32_t feedback_sequence; // 每轮独立推进，模拟驱动的反馈序号。
    uint32_t feedback_continuity_generation; // 注入两轮底盘任务之间出现的反馈间断。
    float feedback_speed_rad_s; // 已换算到输出轴的测试速度。
    uint8_t feedback_wrong_unit; // 注入不符合接口的速度单位。
    unsigned stop_count, enable_count, set_ref_order, enable_order;
} DJIMotorInstance;
typedef struct { uint8_t online; uint8_t current_filter_valid; float current_feedback; uint32_t feedback_sample_count; } DJIMotorSummary_t;
#define DJI_FEEDBACK_MAX_AGE_MS 20u // 与生产 DJI 反馈期限一致，单位 ms。
enum { MOTOR_UNIT_RAD_S = 1, MOTOR_REFERENCE_OUTPUT_AXIS = 1 };
typedef struct {
    uint32_t continuity_generation; // 与生产接口一样，零也是合法代次。
    struct {
        uint8_t valid, unit, reference;
        float value;
        uint32_t source_time_ms;
        uint32_t sequence; // 与生产速度字段一样，零保留为没有样本。
    } speed;
    struct { uint8_t valid; } current;
} Motor_Feedback_Snapshot_s;
typedef enum {
    MOTOR_FEEDBACK_OK = 0,
    MOTOR_FEEDBACK_BAD_ARGUMENT,
    MOTOR_FEEDBACK_NOT_READY,
    MOTOR_FEEDBACK_STALE
} Motor_Feedback_Status_e;
enum { MOTOR_FEED = 0, SPEED_LOOP = 1, CURRENT_LOOP = 2, M3508 = 1,
       MOTOR_DIRECTION_NORMAL = 0, MOTOR_DIRECTION_REVERSE = 1 };
DJIMotorInstance *DJIMotorInit(const Motor_Init_Config_s *config);
uint8_t DJIMotorRollbackStartup(DJIMotorInstance *motor);
void DJIMotorSetRef(DJIMotorInstance *motor, float ref);
typedef enum {
    DJI_CHASSIS_SOURCE_DIRECTION = 0, // 大 yaw 方向反馈的发布编号。
    DJI_CHASSIS_SOURCE_REFEREE_POWER, // 裁判供电区间的编号。
} DJIChassisReferenceKind_t;
typedef uint8_t (*DJIChassisReferenceSourceCheck_t)(DJIChassisReferenceKind_t kind, uint32_t sequence, uint32_t now_ms);
uint8_t DJIMotorBindChassisReferenceSource(DJIChassisReferenceSourceCheck_t check);
uint8_t DJIMotorSetChassisRefUntilWithSource(DJIMotorInstance *motor, float ref, uint32_t generation,
                                            uint32_t deadline_ms, uint32_t source_sequence); // 测试替身记录代际、期限和方向来源。
uint8_t DJIMotorSetChassisRefUntilWithPower(DJIMotorInstance *motor, float ref, uint32_t generation,
                                           uint32_t deadline_ms, uint32_t power_generation); // 记录同一轮的裁判供电来源。
void DJIMotorStop(DJIMotorInstance *motor);
void DJIMotorEnable(DJIMotorInstance *motor);
void DJIMotorGetSummary(DJIMotorInstance *motor, DJIMotorSummary_t *summary);
Motor_Feedback_Status_e DJIMotorGetFeedbackSnapshot(DJIMotorInstance *motor, uint32_t now_ms,
                                                     Motor_Feedback_Snapshot_s *snapshot);
uint8_t DJIMotorSpeedFeedbackIsContinuous(const DJIMotorInstance *motor,
                                          uint32_t generation, uint32_t now_ms);
#endif
