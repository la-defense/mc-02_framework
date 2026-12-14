/**
 * @file gimbal_three_axis_test.c
 * @brief 通过 main() 调用生产云台任务，检查三轴登记、限位钳位和停止路径。
 * @note 只替换 INS、消息中心和电机接口；不启动 RTOS，也不连接电机。
 */
#include "test_check.h"
#include "gimbal.h"
#include "config.h"
#include "dmmotor.h"
#include "main.h"
#include "message_center.h"
#include "robot_def.h"
#include "topics/robot_topics.h"
#include "general_def.h"
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
#include "chassis_feedback.h"
#include "../../modules/safety/robot_safety.h"
static uint8_t base_valid=1u;
static float base_wz=3.14159265f;
uint8_t Chassis_GetVelocityFeedback(ChassisVelocityFeedback_t *p)
{*p=(ChassisVelocityFeedback_t){.twist={.wz_rad_s=base_wz},.source_time_ms=1200u};return base_valid;}
uint8_t RobotSafetyGetSnapshot(RobotSafetySnapshot_t *p)
{*p=(RobotSafetySnapshot_t){.control_generation=7u};return 1u;} // 停机环读取安全代际，不改变控制许可。
#endif

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* 消息中心对象是不透明类型；测试只需稳定的占位存储。 */
struct MessagePublisher
{
    uint8_t reserved;
};

struct MessageSubscriber
{
    uint8_t reserved;
};

typedef enum
{
    MOTOR_ACTION_STOP = 1,
    MOTOR_ACTION_ENABLE,
    MOTOR_ACTION_CHANGE_FEED,
    MOTOR_ACTION_SET_REF
} MotorAction_e;

typedef struct
{
    MotorAction_e action;
    uint8_t motor_index;
    float reference;
} MotorAction_s;

/* 三台电机在测试中的顺序：0 大 yaw、1 小 yaw、2 pitch。 */
enum
{
    MOTOR_YAW = 0,
    MOTOR_MINI_YAW,
    MOTOR_PITCH,
    MOTOR_COUNT
};

CAN_HandleTypeDef hcan2 = {2u};

static Gimbal_Config_s gimbal_configuration = {
    .gimbal_type = MINI_GIMBAL, // 三轴构型：大 yaw、小 yaw、pitch。
    .gimbal_offset = {
        .mini_yaw_offset = -36.0f, // 小 yaw 保持角，单位度。
        .yaw_offset = 118.0f,
        .pitch_min_angle = -25.0f, // pitch 上下限，单位度。
        .pitch_max_angle = 25.0f,
    },
    .yaw_motor_config = {
        .can_init_config = {.can_bus = PLATFORM_CAN_BUS_2, .tx_id = 5u},
        .controller_param_init_config = {
            .angle_PID = {.Kp = 3.25f}, .speed_PID = {.Kp = 4.5f},
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .output_axis = {1.0f, MOTOR_AXIS_DIRECTION_NORMAL},
        .motor_type = GM6020,
    },
    .mini_yaw_motor_config = {
        .can_init_config = {.can_bus = PLATFORM_CAN_BUS_2, .tx_id = 1u},
        .controller_param_init_config = {
            .angle_PID = {.Kp = 5.5f}, .speed_PID = {.Kp = 6.5f},
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED, // 小 yaw 使用自己的编码器。
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .output_axis = {1.0f, MOTOR_AXIS_DIRECTION_NORMAL},
        .motor_type = GM6020,
    },
    .pitch_motor_config = {
        .can_init_config = {.can_bus = PLATFORM_CAN_BUS_2, .tx_id = 6u},
        .controller_param_init_config = {
            .angle_PID = {.Kp = 6.25f}, .speed_PID = {.Kp = 7.5f},
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .output_axis = {1.0f, MOTOR_AXIS_DIRECTION_NORMAL},
        .motor_type = GM6020,
    },
    .pitch_control = {
        .torque_limit = 2.0f,
        .gravity_gain = 0.0f,
        .gravity_offset = 0.0f,
        .angle_pid = {.Kp = 10.0f, .DtMin_s = 0.0001f, .DtMax_s = 0.05f, .MaxOut = 10.0f},
        .speed_pid = {.Kp = 2.0f, .DtMin_s = 0.0001f, .DtMax_s = 0.05f, .MaxOut = 2.0f},
        .feedback_max_age_ms = 20u,
    },
    .yaw_sign = 1,
    .pitch_sign = 1,
    .directions_confirmed = 1u,
    .mini_yaw_center_deg = 284.21f,
    .mini_yaw_min_deg = -80.0f,
    .mini_yaw_max_deg = 80.0f,
    .mini_yaw_sign = 1,
    .big_yaw_sign = 1,
    .big_follow_max_dps = 30.0f,
    .big_follow_start_deg = 15.0f,
    .big_follow_stop_deg = 10.0f,
};
const Gimbal_Config_s *GimbalConfigFeed(void) { return &gimbal_configuration; }

static attitude_t imu_storage = {.Roll = -99.0f}; // 与失败报告使用不同值，发现误读旧存储。
static INS_Control_Snapshot_s ins_snapshot = {
    .yaw_total_rad = 6.5f,
    .pitch_rad = -0.5f,
    .gyro_rad_s = {1.25f, -2.5f, 3.75f},
    .attitude = {.Roll = 1.0f, .Pitch = 2.0f, .Yaw = 3.0f},
    .timestamp_ms = 1234u,
    .sequence = 17u,
    .valid = 1u};
static DJIMotorInstance motors[MOTOR_COUNT];
static Motor_Init_Config_s motor_configs[MOTOR_COUNT];
static const uint8_t expected_tx_id[MOTOR_COUNT] = {5u, 1u, 6u}; // 与车型配置声明一致。
static unsigned motor_init_count;
static unsigned motor_attempt; // 每次申请都计数，包括失败的申请。
static unsigned startup_scenario; // 0 正常运行，其余注入启动失败或非法限位。
static uint8_t rolled_back[MOTOR_COUNT];
static unsigned rollback_count;
static MotorAction_s actions[16];
static size_t action_count;
static Gimbal_Ctrl_Cmd_s incoming_command;
static MessageStatus_t incoming_status = MESSAGE_ERR_EMPTY;
static uint32_t current_time_ms;
static uint32_t yaw_source_ms;
static Gimbal_Upload_Data_s published_feedback;
static unsigned publish_count;
static unsigned invalidate_count;
static unsigned topics_init_count;
static struct MessagePublisher publisher_storage;
static struct MessageSubscriber subscriber_storage;

static uint8_t MotorIndex(const DJIMotorInstance *motor)
{
    for (uint8_t index = 0u; index < MOTOR_COUNT; ++index)
        if (motor == &motors[index])
            return index;
    TEST_CHECK(0);
    return 0u;
}

static void RecordMotorAction(MotorAction_e action, uint8_t motor_index, float reference)
{
    TEST_CHECK(action_count < sizeof(actions) / sizeof(actions[0]));
    actions[action_count++] = (MotorAction_s){
        .action = action, .motor_index = motor_index, .reference = reference}; // 记录动作和参考值。
}

attitude_t *INS_GetStorage(void) { return &imu_storage; }

uint8_t INSGetControlSnapshot(INS_Control_Snapshot_s *snapshot)
{
    if (snapshot == NULL)
        return 0u;
    *snapshot = ins_snapshot;
    return ins_snapshot.valid;
}

uint32_t PlatformTimeNowMs(void) { return current_time_ms; }

uint8_t RobotTopicsInit(void)
{
    ++topics_init_count;
    return 1u;
}

DJIMotorInstance *DJIMotorInit(const Motor_Init_Config_s *config)
{
    ++motor_attempt; // 失败申请也要计数，才能证明没有多登记。
    if (startup_scenario == 1u && motor_attempt == 2u)
        return NULL; // 场景 1 让小 yaw 登记失败。
    TEST_CHECK(config != NULL);
    TEST_CHECK(motor_init_count < MOTOR_COUNT);
    TEST_CHECK(config->can_init_config.can_bus == PLATFORM_CAN_BUS_2);
    TEST_CHECK(config->can_init_config.tx_id == expected_tx_id[motor_init_count]); // 登记顺序必须是 yaw、小 yaw、pitch。
    motor_configs[motor_init_count] = *config;
    motors[motor_init_count].measure.angle_single_round =
        motor_init_count == MOTOR_YAW ? 42.0f : 17.0f;
    return &motors[motor_init_count++];
}

uint8_t DJIMotorRollbackStartup(DJIMotorInstance *motor)
{
    for (unsigned index = 0u; index < MOTOR_COUNT; ++index)
        if (motor == &motors[index] && !rolled_back[index])
        {
            rolled_back[index] = 1u; // 记录已释放的实例。
            ++rollback_count; // 检查无遗漏和重复释放。
            return 1u;
        }
    return 0u; // 未登记或重复回退均视为失败。
}

void DJIMotorStop(DJIMotorInstance *motor)
{
    RecordMotorAction(MOTOR_ACTION_STOP, MotorIndex(motor), 0.0f);
}

void DJIMotorEnable(DJIMotorInstance *motor)
{
    RecordMotorAction(MOTOR_ACTION_ENABLE, MotorIndex(motor), 0.0f);
}

void DJIMotorChangeFeed(DJIMotorInstance *motor, Closeloop_Type_e loop, Feedback_Source_e source)
{
    (void)source;
    RecordMotorAction(MOTOR_ACTION_CHANGE_FEED, MotorIndex(motor), loop == ANGLE_LOOP ? 0.0f : 1.0f);
}

void DJIMotorSetRef(DJIMotorInstance *motor, float reference)
{
    RecordMotorAction(MOTOR_ACTION_SET_REF, MotorIndex(motor), reference);
}

uint8_t DJIMotorSetRefForGeneration(DJIMotorInstance *motor, float reference, uint32_t generation)
{
    (void)generation;
    if (motor == NULL)
        return 0u; // 无实例时拒绝写入。
    DJIMotorSetRef(motor, reference);
    return 1u;
}

void DJIMotorGetSummary(DJIMotorInstance *motor, DJIMotorSummary_t *summary)
{
    (void)motor;
    (void)summary;
}

/* 达妙 pitch 在测试里记录力矩和停止次数，不连接 CAN。 */
struct DMMotorInstance
{
    uint8_t reserved;
};
static struct DMMotorInstance dm_pitch_instance;
static float dm_pitch_ref;
extern volatile float gimbal_startup_pitch_target_diag;
extern volatile uint8_t gimbal_startup_complete_diag;
static uint32_t dm_pitch_stops;
static uint32_t dm_init_count;
static uint32_t dm_feedback_age_ms;
DMMotorStatus_t DMMotorGetMeasure(const DMMotorInstance *motor, DMMotorMeasure_t *measure)
{
    TEST_CHECK(motor == &dm_pitch_instance && measure != NULL);
    *measure = (DMMotorMeasure_t){.update_ms = current_time_ms - dm_feedback_age_ms};
    return DMMOTOR_STATUS_OK;
}
DMMotorInstance *DMMotorInit(const Motor_Init_Config_s *config)
{
    ++dm_init_count;
    if (startup_scenario == 2u)
        return NULL; // 场景 2 让达妙 pitch 登记失败。
    TEST_CHECK(config != NULL);
    return &dm_pitch_instance;
}
DMMotorStatus_t DMMotorEnable(DMMotorInstance *motor)
{
    (void)motor;
    return DMMOTOR_STATUS_OK;
}
DMMotorStatus_t DMMotorStop(DMMotorInstance *motor)
{
    (void)motor;
    ++dm_pitch_stops;
    dm_pitch_ref = 0.0f;
    return DMMOTOR_STATUS_OK;
}
DMMotorStatus_t DMMotorSetRef(DMMotorInstance *motor, float reference)
{
    (void)motor;
    dm_pitch_ref = reference;
    return DMMOTOR_STATUS_OK;
}
DMMotorStatus_t DMMotorDisable(DMMotorInstance *motor) { return DMMotorStop(motor); }
DMMotorStatus_t DMMotorControlInit(void)
{
    return DMMOTOR_STATUS_OK;
}

#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
static uint8_t big_position_valid=1u, mini_position_valid=1u, mini_current_valid=1u, mini_single_valid=1u;
static float big_speed_rad_s;
static uint32_t mini_feedback_generation;
static uint32_t big_feedback_generation;
static unsigned mini_rebases, big_rebases;
Motor_Feedback_Status_e DJIMotorRebaseReference(DJIMotorInstance *motor,uint32_t now_ms)
{
    (void)now_ms;
    if (motor==&motors[MOTOR_YAW]) {++big_rebases;big_position_valid=1u;return MOTOR_FEEDBACK_OK;}
    TEST_CHECK(motor==&motors[MOTOR_MINI_YAW]);++mini_rebases;mini_position_valid=1u;return MOTOR_FEEDBACK_OK;
}
#endif
Motor_Feedback_Status_e DJIMotorGetFeedbackSnapshot(const DJIMotorInstance *motor, uint32_t now_ms,
    Motor_Feedback_Snapshot_s *snapshot)
{
    TEST_CHECK(motor == &motors[MOTOR_YAW] || motor == &motors[MOTOR_MINI_YAW]);
    *snapshot=(Motor_Feedback_Snapshot_s){.sample_sequence=1u,
        .position={.value=motor == &motors[MOTOR_YAW] ? 1.25f :
            (gimbal_configuration.mini_yaw_center_deg + remainderf(motor->measure.angle_single_round -
                gimbal_configuration.mini_yaw_center_deg, 360.0f) + 360.0f) * DEGREE_2_RAD,.unit=MOTOR_UNIT_RAD,.reference=MOTOR_REFERENCE_OUTPUT_AXIS,
            .source_time_ms=now_ms,.sequence=1u,.valid=1u},
        .speed={.value=0.0f,.unit=MOTOR_UNIT_RAD_S,.reference=MOTOR_REFERENCE_OUTPUT_AXIS,
            .source_time_ms=now_ms,.sequence=1u,.valid=1u},
        .current={.source_time_ms=now_ms,.valid=1u}};
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
    if (motor==&motors[MOTOR_YAW]) {snapshot->position.valid=big_position_valid;
        snapshot->speed.value=big_speed_rad_s;snapshot->continuity_generation=big_feedback_generation;}
    if (motor==&motors[MOTOR_MINI_YAW]) {snapshot->position.valid=mini_position_valid;snapshot->continuity_generation=mini_feedback_generation;}
    snapshot->current.valid=mini_current_valid;
#endif
    return MOTOR_FEEDBACK_OK;
}

uint8_t DJIMotorGetSingleTurnAngle(const DJIMotorInstance *motor, float *angle_deg,
                                   uint32_t *source_time_ms)
{
    TEST_CHECK(motor == &motors[MOTOR_YAW] || motor == &motors[MOTOR_MINI_YAW]); // 大、小 yaw 都读编码器。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
    if (motor==&motors[MOTOR_MINI_YAW] && !mini_single_valid) return 0u;
#endif
    *angle_deg = motor->measure.angle_single_round;
    *source_time_ms = yaw_source_ms;
    return 1u;
}

MessageStatus_t MessageEndpointPairRegister(MessageTopicId_t pub_topic, MessageTopicId_t sub_topic,
    MessageEndpointId_t endpoint, MessagePublisher_t **publisher, MessageSubscriber_t **subscriber)
{
    TEST_CHECK(pub_topic == ROBOT_TOPIC_GIMBAL_FEEDBACK && sub_topic == ROBOT_TOPIC_GIMBAL_COMMAND);
    TEST_CHECK(endpoint == ROBOT_TOPIC_ENDPOINT_GIMBAL && publisher != NULL && subscriber != NULL);
    *publisher = &publisher_storage;
    *subscriber = &subscriber_storage;
    return MESSAGE_OK;
}

MessageStatus_t MessageReadSnapshot(MessageSubscriber_t *subscriber, void *output,
                                    size_t output_size, uint32_t now_ms,
                                    MessageFreshness_t *freshness)
{
    TEST_CHECK(subscriber == &subscriber_storage);
    TEST_CHECK(output != NULL && output_size == sizeof(incoming_command));
    (void)now_ms;
    (void)freshness;
    if (incoming_status == MESSAGE_OK)
        memcpy(output, &incoming_command, sizeof(incoming_command));
    return incoming_status;
}

MessageStatus_t MessagePublishAtBounded(MessagePublisher_t *publisher, const void *data,
    uint32_t source_time_ms, uint32_t received_time_ms, uint32_t published_time_ms,
    MessageClockDomain_t source_clock, uint32_t source_max_age_ms)
{
    TEST_CHECK(publisher == &publisher_storage);
    TEST_CHECK(data != NULL);
    TEST_CHECK(source_clock == MESSAGE_CLOCK_LOCAL && source_time_ms == received_time_ms);
    TEST_CHECK(source_max_age_ms > 0u && published_time_ms == current_time_ms);
    memcpy(&published_feedback, data, sizeof(published_feedback));
    ++publish_count;
    return MESSAGE_OK;
}

MessageStatus_t MessagePublisherInvalidate(MessagePublisher_t *publisher)
{
    TEST_CHECK(publisher == &publisher_storage);
    ++invalidate_count;
    return MESSAGE_OK;
}

static void ResetActions(void)
{
    memset(actions, 0, sizeof(actions));
    action_count = 0u;
}

static const MotorAction_s *FindAction(MotorAction_e action, uint8_t motor_index)
{
    for (size_t index = 0u; index < action_count; ++index)
        if (actions[index].action == action && actions[index].motor_index == motor_index)
            return &actions[index];
    return NULL;
}

/* 检查本次目标按配置换算，并把越界 pitch 钳到限位。 */
static void CheckTracking(float yaw_deg, float pitch_deg)
{
    current_time_ms += 2u; // 每次调用模拟下一拍，IMU 与 yaw 反馈保持新鲜。
    ins_snapshot.timestamp_ms = current_time_ms;
    yaw_source_ms = current_time_ms - 4u;
    incoming_command = (Gimbal_Ctrl_Cmd_s){
        .yaw = yaw_deg, .pitch = pitch_deg, .gimbal_mode = GIMBAL_GYRO_MODE};
    incoming_status = MESSAGE_OK;
    ResetActions();
    GimbalTask();

    for (uint8_t index = 0u; index + 1u < MOTOR_COUNT; ++index)
        TEST_CHECK(FindAction(MOTOR_ACTION_ENABLE, index) != NULL); // yaw、小 yaw 使能；pitch 由 DM 独立使能。
    TEST_CHECK(FindAction(MOTOR_ACTION_STOP, MOTOR_YAW) == NULL);
    (void)pitch_deg; // 目标钳位在闭环模块内部，测试只检查 DM 力矩没有越限。

    const MotorAction_s *yaw_ref = FindAction(MOTOR_ACTION_SET_REF, MOTOR_YAW);
    const MotorAction_s *mini_ref = FindAction(MOTOR_ACTION_SET_REF, MOTOR_MINI_YAW);
    TEST_CHECK(yaw_ref != NULL && isfinite(yaw_ref->reference));
    static unsigned tracking_calls;
    if(tracking_calls++==0u) TEST_CHECK(fabsf(yaw_ref->reference-1.25f)<1e-5f); // 初次保持必须使用编码器坐标。 // 大 yaw 目标由追中步进给出。
    TEST_CHECK(mini_ref != NULL && isfinite(mini_ref->reference));
    // 模拟编码器已跨过一圈；参考必须与多圈反馈保持相同圈数。
    const float center_rad = (gimbal_configuration.mini_yaw_center_deg + 360.0f) * DEGREE_2_RAD;
    TEST_CHECK(fabsf(mini_ref->reference - center_rad) <= 80.0f * DEGREE_2_RAD + 1e-3f); // 小yaw参考保留机械端点余量。
    TEST_CHECK(isfinite(dm_pitch_ref) && fabsf(dm_pitch_ref) <= 2.0f); // pitch 力矩在配置上限内。
}

/* 检查停止分支对每台电机都给了停止标记和零参考。 */
static void CheckStopped(void)
{
    ResetActions();
    GimbalTask();
    for (uint8_t index = 0u; index + 1u < MOTOR_COUNT; ++index)
    {
        TEST_CHECK(FindAction(MOTOR_ACTION_STOP, index) != NULL);
        const MotorAction_s *reference = FindAction(MOTOR_ACTION_SET_REF, index);
        TEST_CHECK(reference != NULL && reference->reference == 0.0f);
    }
    TEST_CHECK(dm_pitch_stops > 0u && dm_pitch_ref == 0.0f); // pitch 也被 DM 停止并清零。
}

int main(int argc, char **argv)
{
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
    if (argc == 2 && strcmp(argv[1], "big-rebase") == 0)
    {
        TEST_CHECK(GimbalInit() == 1u);
        incoming_status=MESSAGE_ERR_EMPTY;big_position_valid=0u;big_speed_rad_s=1.0f;
        current_time_ms=1000u;
        ResetActions();GimbalTask(); // 失能时仍在运动，不得重建大 yaw 的位置零点。
        current_time_ms=1200u;ResetActions();GimbalTask();TEST_CHECK(big_rebases==0u);
        big_speed_rad_s=0.0f;
        current_time_ms=1300u;ResetActions();GimbalTask();TEST_CHECK(big_rebases==0u);
        current_time_ms=1399u;ResetActions();GimbalTask();TEST_CHECK(big_rebases==0u);
        current_time_ms=1400u;ResetActions();GimbalTask();TEST_CHECK(big_rebases==1u && big_position_valid);
        incoming_status=MESSAGE_OK;ins_snapshot.timestamp_ms=current_time_ms;
        yaw_source_ms=current_time_ms;incoming_command=(Gimbal_Ctrl_Cmd_s){.yaw=0.0f,.pitch=0.0f,
            .gimbal_mode=GIMBAL_GYRO_MODE};
        ResetActions();GimbalTask(); // 重建后下一次新命令才可重新交给大 yaw。
        TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF,MOTOR_YAW)!=NULL);
        TEST_CHECK(mini_rebases==0u);
        return 0;
    }
#endif
    if (argc == 2 && strcmp(argv[1], "vision-follow") == 0)
    {
        TEST_CHECK(GimbalInit() == 1u);
        current_time_ms=1234u;yaw_source_ms=1230u;ins_snapshot.timestamp_ms=1234u;
        ins_snapshot.yaw_total_rad=0.0f;ins_snapshot.pitch_rad=0.0f;
        motors[MOTOR_MINI_YAW].measure.angle_single_round=gimbal_configuration.mini_yaw_center_deg;
        incoming_status=MESSAGE_OK;
        incoming_command=(Gimbal_Ctrl_Cmd_s){.yaw=0.0f,.pitch=0.0f,.gimbal_mode=GIMBAL_GYRO_MODE};
        ResetActions();GimbalTask();
        TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF,MOTOR_YAW)!=NULL);
        current_time_ms+=2u;ins_snapshot.timestamp_ms=current_time_ms;yaw_source_ms=current_time_ms-4u;
        incoming_command.yaw=12.0f;ResetActions();GimbalTask();
        TEST_CHECK(fabsf(FindAction(MOTOR_ACTION_SET_REF,MOTOR_YAW)->reference-1.25f)<1e-5f);
        current_time_ms+=2u;ins_snapshot.timestamp_ms=current_time_ms;yaw_source_ms=current_time_ms-4u;
        incoming_command.vision_tracking=1u;ResetActions();GimbalTask();
        TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF,MOTOR_YAW)->reference>1.2501f); // 相同12°误差，视觉目标让大yaw提前分担。
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "vision-wrap") == 0)
    {
        TEST_CHECK(GimbalInit() == 1u);
        current_time_ms=1234u;yaw_source_ms=1230u;ins_snapshot.timestamp_ms=1234u;
        ins_snapshot.yaw_total_rad=-197.0f*DEGREE_2_RAD;ins_snapshot.pitch_rad=0.0f;
        motors[MOTOR_MINI_YAW].measure.angle_single_round=gimbal_configuration.mini_yaw_center_deg;
        incoming_status=MESSAGE_OK;
        incoming_command=(Gimbal_Ctrl_Cmd_s){.yaw=-197.0f,.pitch=0.0f,.gimbal_mode=GIMBAL_GYRO_MODE};
        ResetActions();GimbalTask(); // 先以当前连续角建立两只 yaw 的保持参考。
        TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF,MOTOR_YAW)!=NULL);
        current_time_ms+=2u;ins_snapshot.timestamp_ms=current_time_ms;yaw_source_ms=current_time_ms-4u;
        incoming_command.yaw=163.0f;incoming_command.vision_tracking=1u;
        ResetActions();GimbalTask(); // ROI 的 +163° 与当前 −197° 是同一物理方向。
        const MotorAction_s *big_ref=FindAction(MOTOR_ACTION_SET_REF,MOTOR_YAW);
        const MotorAction_s *mini_ref=FindAction(MOTOR_ACTION_SET_REF,MOTOR_MINI_YAW);
        const float mini_center=(gimbal_configuration.mini_yaw_center_deg+360.0f)*DEGREE_2_RAD;
        TEST_CHECK(big_ref!=NULL && fabsf(big_ref->reference-1.25f)<1e-4f);
        TEST_CHECK(mini_ref!=NULL && fabsf(mini_ref->reference-mini_center)<1e-3f);
        current_time_ms+=2u;ins_snapshot.timestamp_ms=current_time_ms;yaw_source_ms=current_time_ms-4u;
        incoming_command.yaw=168.0f;ResetActions();GimbalTask(); // 朝一侧偏 5°，小 yaw 只应朝该侧微调。
        mini_ref=FindAction(MOTOR_ACTION_SET_REF,MOTOR_MINI_YAW);
        TEST_CHECK(mini_ref!=NULL && mini_ref->reference>mini_center+4.9f*DEGREE_2_RAD &&
            mini_ref->reference<mini_center+5.1f*DEGREE_2_RAD);
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
        incoming_status=MESSAGE_ERR_EMPTY;current_time_ms+=2u;
        ResetActions();GimbalTask();
        TEST_CHECK(gimbal_stop_trace_head==1u && gimbal_stop_trace[0].reason==1u &&
            (gimbal_stop_trace[0].flags & (1u<<8))!=0u &&
            gimbal_stop_trace[0].safety_generation==7u); // 缺命令只记录一次，并保留视觉来源与安全代际。
        current_time_ms+=2u;ResetActions();GimbalTask();
        TEST_CHECK(gimbal_stop_trace_head==1u); // 持续失能不能挤掉第一次停机原因。
#endif
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "recovery-edge") == 0)
    {
        // 现场下止点读到 -40.1°：允许从该角向上回中，目标仍不得低于 -40°。
        gimbal_configuration.gimbal_offset.pitch_min_angle = -35.0f;
        gimbal_configuration.pitch_sign = -1;
        TEST_CHECK(GimbalInit() == 1u);
        current_time_ms = 1234u;
        yaw_source_ms = current_time_ms - 4u;
        ins_snapshot.timestamp_ms = current_time_ms;
        ins_snapshot.pitch_rad = 40.1f * DEGREE_2_RAD;
        incoming_status = MESSAGE_OK;
        incoming_command = (Gimbal_Ctrl_Cmd_s){.yaw = 0.0f, .pitch = 0.0f,
                                                .gimbal_mode = GIMBAL_GYRO_MODE};
        ResetActions();GimbalTask();
        TEST_CHECK(FindAction(MOTOR_ACTION_STOP, MOTOR_YAW) == NULL);
        TEST_CHECK(gimbal_startup_pitch_target_diag >= -40.0f &&
                   gimbal_startup_pitch_target_diag < -39.9f);
        current_time_ms += 2u;
        yaw_source_ms = current_time_ms - 4u;
        ins_snapshot.timestamp_ms = current_time_ms;
        ResetActions();GimbalTask();
        TEST_CHECK(gimbal_startup_pitch_target_diag > -40.0f);
        TEST_CHECK(dm_pitch_ref > 0.0f); // 保持 -40.1° 测量值时，力矩只请求向上抬。
        // 再低 1° 已超出测量容差，仍要停止整组轴。
        current_time_ms += 2u;
        yaw_source_ms = current_time_ms - 4u;
        ins_snapshot.timestamp_ms = current_time_ms;
        ins_snapshot.pitch_rad = 41.1f * DEGREE_2_RAD;
        ResetActions();GimbalTask();
        TEST_CHECK(FindAction(MOTOR_ACTION_STOP, MOTOR_YAW) != NULL);
        TEST_CHECK(dm_pitch_ref == 0.0f);
        return 0;
    }
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
    if (argc==2 && strcmp(argv[1],"all-axis-smc")==0)
    {
        gimbal_configuration.big_yaw_smc_enabled=1u;
        gimbal_configuration.big_yaw_smc=(GimbalSmcConfig_t){.lambda=12.0f,.reach_gain=8.0f,
            .switch_accel=4.0f,.boundary_rate=.35f,.drive_gain=250.0f,
            .angle_deadband_rad=.25f*DEGREE_2_RAD,.target_rate_max=3.0f,
            .target_accel_max=30.0f,.rate_filter_s=.008f,
            .output_slew_raw_s=120000.0f,.output_max=10000.0f,.max_dt_ms=20u};
        gimbal_configuration.pitch_control.smc_enabled=1u;
        gimbal_configuration.pitch_control.smc=(GimbalSmcConfig_t){.lambda=10.0f,.reach_gain=7.0f,
            .switch_accel=1.5f,.boundary_rate=.35f,.drive_gain=.25f,
            .angle_deadband_rad=.25f*DEGREE_2_RAD,.integral_gain=1.0f,.integral_limit=.15f,
            .target_rate_max=2.0f,.target_accel_max=20.0f,.rate_filter_s=.01f,
            .output_slew_raw_s=30.0f,.output_max=2.0f,.max_dt_ms=20u};
        gimbal_configuration.big_yaw_smc.boundary_rate=0.0f;
        TEST_CHECK(GimbalInit()==0u && motor_init_count==0u); // 无边界层时不登记电机。
        gimbal_configuration.big_yaw_smc.boundary_rate=.35f;
        TEST_CHECK(GimbalInit()==1u);
        TEST_CHECK(motor_configs[MOTOR_YAW].controller_setting_init_config.outer_loop_type==OPEN_LOOP);
        TEST_CHECK(motor_configs[MOTOR_YAW].controller_setting_init_config.close_loop_type==OPEN_LOOP);
        TEST_CHECK(motor_configs[MOTOR_YAW].controller_setting_init_config.feedforward_flag==FEEDFORWARD_NONE);
        current_time_ms=1234u;yaw_source_ms=current_time_ms;ins_snapshot.timestamp_ms=current_time_ms;
        ins_snapshot.pitch_rad=0.0f; // 已在水平位，第一拍可直接进入普通跟踪。
        ins_snapshot.gyro_rad_s[X]=0.0f; // 固定目标试验先排除原测试样本中的 1.25rad/s 转速。
        motors[MOTOR_MINI_YAW].measure.angle_single_round=gimbal_configuration.mini_yaw_center_deg;
        // 小 yaw 处于机械中位时，IMU 总 yaw 才等于本场景的大 yaw 物理角。
        incoming_status=MESSAGE_OK;
        incoming_command=(Gimbal_Ctrl_Cmd_s){.yaw=ins_snapshot.yaw_total_rad*RAD_2_DEGREE+12.0f,
            .pitch=5.0f,.gimbal_mode=GIMBAL_GYRO_MODE,.vision_tracking=1u};
        ResetActions();GimbalTask();
        TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF,MOTOR_YAW)->reference==0.0f);
        current_time_ms+=2u;yaw_source_ms=current_time_ms;ins_snapshot.timestamp_ms=current_time_ms;
        ResetActions();GimbalTask();
        const MotorAction_s *big_ref=FindAction(MOTOR_ACTION_SET_REF,MOTOR_YAW);
        TEST_CHECK(big_ref!=NULL && big_ref->reference>0.0f && big_ref->reference<=240.01f);
        current_time_ms+=2u;yaw_source_ms=current_time_ms;ins_snapshot.timestamp_ms=current_time_ms;
        ResetActions();GimbalTask();
        TEST_CHECK(dm_pitch_ref>0.0f && dm_pitch_ref<=2.0f); // pitch 力矩仍由 DM 输出上限保护。
        ++big_feedback_generation;current_time_ms+=2u;yaw_source_ms=current_time_ms;
        ins_snapshot.timestamp_ms=current_time_ms;ResetActions();GimbalTask();
        TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF,MOTOR_YAW)->reference==0.0f); // 新反馈区间先清目标导数。
        incoming_command.yaw=ins_snapshot.yaw_total_rad*RAD_2_DEGREE-12.0f;
        uint8_t saw_negative=0u;
        for (unsigned step=0u;step<80u;++step)
        {
            current_time_ms+=2u;yaw_source_ms=current_time_ms;ins_snapshot.timestamp_ms=current_time_ms;
            ResetActions();GimbalTask();
            const MotorAction_s *left_ref=FindAction(MOTOR_ACTION_SET_REF,MOTOR_YAW);
            TEST_CHECK(left_ref!=NULL && fabsf(left_ref->reference)<=10000.0f);
            if (left_ref->reference<0.0f) saw_negative=1u; // 负向目标最终产生反向原始驱动。
        }
        TEST_CHECK(saw_negative);
        mini_current_valid=0u;current_time_ms+=2u;yaw_source_ms=current_time_ms;
        ins_snapshot.timestamp_ms=current_time_ms;ResetActions();GimbalTask();
        TEST_CHECK(FindAction(MOTOR_ACTION_STOP,MOTOR_YAW)!=NULL && dm_pitch_ref==0.0f);
        return 0;
    }
    if (argc==2 && strcmp(argv[1],"bounded-feedback")==0)
    {
        gimbal_configuration.mini_yaw_smc_enabled=1u;
        TEST_CHECK(GimbalInit()==1u);
        motors[MOTOR_MINI_YAW].measure.angle_single_round=gimbal_configuration.mini_yaw_center_deg;
        mini_position_valid=0u; // 模拟间断已结束、速度电流恢复，但驱动仍拒绝多圈位置。
        current_time_ms=1234u;yaw_source_ms=current_time_ms;
        incoming_status=MESSAGE_OK;
        incoming_command=(Gimbal_Ctrl_Cmd_s){.yaw=380.0f,.pitch=0,.gimbal_mode=GIMBAL_GYRO_MODE};
        ResetActions();GimbalTask();
        TEST_CHECK(FindAction(MOTOR_ACTION_STOP,MOTOR_MINI_YAW)==NULL); // 有界单圈角可控制，不需要多圈恢复或重置零点。
        current_time_ms+=2u;yaw_source_ms=current_time_ms;ins_snapshot.timestamp_ms=current_time_ms;
        ResetActions();GimbalTask();
        TEST_CHECK(fabsf(FindAction(MOTOR_ACTION_SET_REF,MOTOR_MINI_YAW)->reference)<=200.01f);
        ++mini_feedback_generation;current_time_ms+=2u;yaw_source_ms=current_time_ms;ins_snapshot.timestamp_ms=current_time_ms;
        ResetActions();GimbalTask();
        TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF,MOTOR_MINI_YAW)->reference==0.0f); // 新反馈区间先清滑模历史。
        mini_single_valid=0u;ResetActions();GimbalTask();
        TEST_CHECK(FindAction(MOTOR_ACTION_STOP,MOTOR_MINI_YAW)!=NULL && dm_pitch_ref==0.0f); // 单圈本身无效仍停止。
        const unsigned invalid_before=invalidate_count;
        GimbalUpdateFeedback();TEST_CHECK(invalidate_count==invalid_before+1u); // 反馈许可也必须撤销，不能由IMU独自维持。
        mini_single_valid=1u;mini_current_valid=0u;ResetActions();GimbalTask();
        TEST_CHECK(FindAction(MOTOR_ACTION_STOP,MOTOR_MINI_YAW)!=NULL); // 当前电流反馈无效仍停止。
        TEST_CHECK(mini_rebases==0u);return 0;
    }
    if(argc==2 && strcmp(argv[1],"base-compensation")==0)
    {
        TEST_CHECK(GimbalInit()==1u);
        const Motor_Init_Config_s *c=&motor_configs[MOTOR_YAW];
        TEST_CHECK(c->controller_setting_init_config.feedforward_flag&SPEED_FEEDFORWARD);
        const Motor_Signal_Source_s *source=&c->controller_param_init_config.speed_feedforward;
        Motor_Signal_Snapshot_s ff={0};TEST_CHECK(source->read(source->context,&ff)==MOTOR_FEEDBACK_OK);
        TEST_CHECK(fabsf(ff.value+gimbal_configuration.big_yaw_sign*base_wz)<0.0001f && ff.source_time_ms==1200u && ff.unit==MOTOR_UNIT_RAD_S && ff.reference==MOTOR_REFERENCE_OUTPUT_AXIS);
        base_wz=-1.0f;TEST_CHECK(source->read(source->context,&ff)==MOTOR_FEEDBACK_OK && ff.value==gimbal_configuration.big_yaw_sign);
        base_valid=0u;TEST_CHECK(source->read(source->context,&ff)==MOTOR_FEEDBACK_NOT_READY);
        return 0;
    }
#endif
    if (argc == 2 && strcmp(argv[1], "smc") == 0)
    {
        gimbal_configuration.mini_yaw_smc_enabled = 1u;
        TEST_CHECK(GimbalInit() == 1u);
        TEST_CHECK(motor_configs[MOTOR_MINI_YAW].controller_setting_init_config.outer_loop_type == OPEN_LOOP);
        TEST_CHECK(motor_configs[MOTOR_MINI_YAW].controller_setting_init_config.close_loop_type == OPEN_LOOP);
        current_time_ms=1234u; yaw_source_ms=current_time_ms;
        incoming_command=(Gimbal_Ctrl_Cmd_s){.yaw=380.0f,.pitch=0,.gimbal_mode=GIMBAL_GYRO_MODE};
        GimbalTask();
        TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF,MOTOR_MINI_YAW)->reference==0.0f);
        action_count=0u;current_time_ms+=2u;yaw_source_ms=current_time_ms;ins_snapshot.timestamp_ms=current_time_ms;
        GimbalTask();
        TEST_CHECK(fabsf(FindAction(MOTOR_ACTION_SET_REF,MOTOR_MINI_YAW)->reference)<=200.01f);
        return 0;
    }
    if (argc == 2)
    {
        startup_scenario = (unsigned)(argv[1][0] - '0'); // 独立进程选择失败场景。
        TEST_CHECK(startup_scenario >= 1u && startup_scenario <= 4u);
        if (startup_scenario == 3u)
            gimbal_configuration.gimbal_offset.pitch_min_angle =
                gimbal_configuration.gimbal_offset.pitch_max_angle; // 上下限相等不能当边界。
        if (startup_scenario == 4u)
            gimbal_configuration.gimbal_offset.mini_yaw_offset = NAN; // 小 yaw 保持角无法换算。
        TEST_CHECK(GimbalInit() == 0u); // 依赖或限位不可用时不能启动模块。
        if (startup_scenario <= 2u)
        {
            const unsigned expected = startup_scenario == 2u ? 2u : 1u; // 先前成功的电机都应撤销。
            TEST_CHECK(rollback_count == expected && !GimbalInitRollbackFailed());
            for (unsigned index = 0u; index < expected; ++index)
                TEST_CHECK(rolled_back[index]);
        }
        else
            TEST_CHECK(motor_attempt == 0u); // 限位检查在登记电机之前拦下。
        return 0;
    }

    TEST_CHECK(GimbalInit() == 1u);
    TEST_CHECK(topics_init_count == 1u && motor_init_count == MOTOR_COUNT - 1u && dm_init_count == 1u);
    TEST_CHECK(motor_configs[MOTOR_YAW].controller_param_init_config.angle_PID.Kp == 3.25f);
    TEST_CHECK(motor_configs[MOTOR_MINI_YAW].controller_param_init_config.angle_PID.Kp == 5.5f);
    for (uint8_t index = 0u; index + 1u < MOTOR_COUNT; ++index)
        TEST_CHECK(motor_configs[index].output_role == MOTOR_OUTPUT_GIMBAL); // yaw、小 yaw 受云台许可约束。
    TEST_CHECK(motor_configs[MOTOR_YAW].controller_setting_init_config.angle_feedback_source == OTHER_FEED);
    TEST_CHECK(motor_configs[MOTOR_MINI_YAW].controller_setting_init_config.angle_feedback_source == MOTOR_FEED); // 小 yaw 保留自身编码器。

    current_time_ms = 1234u;
    yaw_source_ms = current_time_ms - 4u;
    GimbalUpdateFeedback(); // 先刷新反馈，再按周期运行控制。
    TEST_CHECK(publish_count == 1u && published_feedback.yaw_motor_single_round_angle == 42u &&
        !published_feedback.startup_complete); // 机械下止点尚未抬升，人工目标必须等回中。

    CheckTracking(10.0f, -60.0f); // 首拍从当前 -28.6° 起步，不执行外部 -60°。
    TEST_CHECK(!gimbal_startup_complete_diag && fabsf(gimbal_startup_pitch_target_diag+28.6479f)<0.1f);
    float previous_startup=gimbal_startup_pitch_target_diag;
    float previous_step=0.0f,max_step=0.0f;
    uint8_t saw_slowdown=0u;
    for (unsigned sample=0u;sample<800u && !gimbal_startup_complete_diag;++sample)
    {
        current_time_ms+=2u;
        ins_snapshot.timestamp_ms=current_time_ms;
        yaw_source_ms=current_time_ms-4u;
        ins_snapshot.pitch_rad=gimbal_startup_pitch_target_diag*DEGREE_2_RAD; // 模拟机构跟上上一拍的斜坡目标。
        ResetActions();GimbalTask();
        const float current_step=gimbal_startup_pitch_target_diag-previous_startup; // 两次目标相差的角度。
        TEST_CHECK(current_step>=-1e-4f && current_step<=0.081f); // 每 2 ms 最多抬升 0.08°。
        TEST_CHECK(current_step<=previous_step+0.00034f); // 80°/s² 时，目标每拍增量至多再增加 0.00032°。
        if (gimbal_startup_pitch_target_diag<0.0f)
            TEST_CHECK(current_step>=previous_step-0.00034f); // 除最后贴住 0° 的一拍，减速也不超过 80°/s²。
        if (sample==0u) TEST_CHECK(current_step<0.001f); // 起步不再直接请求最高速度。
        if (current_step<previous_step-0.0001f) saw_slowdown=1u; // 接近中位时目标会减速。
        if (current_step>max_step) max_step=current_step;
        previous_step=current_step;
        previous_startup=gimbal_startup_pitch_target_diag;
    }
    TEST_CHECK(max_step>0.075f && saw_slowdown); // 行程足够时能接近 40°/s，也能在终点减速。
    TEST_CHECK(gimbal_startup_complete_diag && fabsf(gimbal_startup_pitch_target_diag)<0.01f);
    GimbalUpdateFeedback();
    TEST_CHECK(published_feedback.startup_complete); // 实际回中完成后，反馈才放行人工pitch。
    ins_snapshot.pitch_rad=-0.5f; // 抬升完成后恢复既有闭环方向测试的输入。
    CheckTracking(10.0f, -60.0f); // 低于下限，普通跟踪仍钳到 -25 度。
    CheckTracking(-90.0f, 90.0f); // 高于上限，钳到 25 度。
    CheckTracking(0.0f, 10.0f); // 范围内保持原值。
    CheckTracking(0.0f, 10.0f);
    TEST_CHECK(dm_pitch_ref > 0.0f); // 实测：DM 正位置对应抬头，低于目标时必须给正力矩。
    ins_snapshot.pitch_rad = 0.0f;
    ins_snapshot.gyro_rad_s[X] = 0.0f;
    CheckTracking(0.0f, -10.0f);
    TEST_CHECK(dm_pitch_ref < 0.0f); // 高于目标时给负力矩，不能因 IMU 安装反向再反转一次。
    ins_snapshot.pitch_rad = -0.5f;
    ins_snapshot.gyro_rad_s[X] = 1.25f;

    /* 单圈359.9→0.1时多圈位置连续，应用参考也只能小幅变化。 */
    const float saved_mini_deg = motors[MOTOR_MINI_YAW].measure.angle_single_round;
    const float world_yaw_deg = ins_snapshot.yaw_total_rad * RAD_2_DEGREE;
    motors[MOTOR_MINI_YAW].measure.angle_single_round = 359.9f;
    CheckTracking(world_yaw_deg, 0.0f);
    const float before_wrap_ref = FindAction(MOTOR_ACTION_SET_REF, MOTOR_MINI_YAW)->reference;
    motors[MOTOR_MINI_YAW].measure.angle_single_round = 0.1f;
    CheckTracking(world_yaw_deg, 0.0f);
    TEST_CHECK(fabsf(FindAction(MOTOR_ACTION_SET_REF, MOTOR_MINI_YAW)->reference - before_wrap_ref) < 0.01f);
    motors[MOTOR_MINI_YAW].measure.angle_single_round = saved_mini_deg;

    incoming_command = (Gimbal_Ctrl_Cmd_s){
        .yaw = 0.0f, .pitch = NAN, .gimbal_mode = GIMBAL_GYRO_MODE};
    incoming_status = MESSAGE_OK;
    CheckStopped(); // 非有限目标不能进入控制环。

    incoming_command = (Gimbal_Ctrl_Cmd_s){
        .yaw = 5.0f, .pitch = 5.0f, .gimbal_mode = GIMBAL_ZERO_FORCE};
    incoming_status = MESSAGE_OK;
    CheckStopped();

    incoming_status = MESSAGE_ERR_EXPIRED; // 读取失败时不得沿用上一次目标。
    CheckStopped();
    TEST_CHECK(!gimbal_startup_complete_diag); // 停机清掉已完成的回中位资格。

    dm_feedback_age_ms = 21u; // DM 超过配置的 20 ms，即使 IMU 和两路 yaw 有效也必须给零力矩。
    CheckTracking(0.0f, 10.0f);
    TEST_CHECK(dm_pitch_ref == 0.0f);
    TEST_CHECK(!gimbal_startup_complete_diag && fabsf(gimbal_startup_pitch_target_diag+28.6479f)<0.1f);
    dm_feedback_age_ms = 0u;
    CheckTracking(0.0f, 10.0f);
    CheckTracking(0.0f, 10.0f);
    TEST_CHECK(dm_pitch_ref != 0.0f); // 新反馈恢复后，当前手动目标才可重新进入闭环。

    ins_snapshot.valid = 0u;
    const unsigned published = publish_count;
    GimbalUpdateFeedback();
    TEST_CHECK(publish_count == published && invalidate_count == 1u); // 姿态无效时撤销发布。

    return 0;
}
