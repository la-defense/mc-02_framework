/**
 * @file gimbal_three_axis_test.c
 * @brief 通过 main() 调用生产云台任务，检查三轴登记、限位钳位和停止路径。
 * @note 只替换 INS、消息中心和电机接口；不启动 RTOS，也不连接电机。
 */
#include "../../test_check.h"
#include "gimbal.h"
#include "config.h"
#include "dmmotor.h"
#include "main.h"
#include "message_center.h"
#include "robot_messages.h"
#include "topics/robot_topics.h"
#include "general_def.h"
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
#include "sentry_pitch_record.h"
#endif
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
#include "chassis_feedback.h"
static uint8_t base_valid=1u;
static float base_wz=3.14159265f;
static uint32_t base_source_ms=1200u;
uint8_t Chassis_GetVelocityFeedback(ChassisVelocityFeedback_t *p)
{*p=(ChassisVelocityFeedback_t){.twist={.wz_rad_s=base_wz},.source_time_ms=base_source_ms};return base_valid;}
#endif

#include <math.h>
#include <stddef.h>
#include <stdio.h>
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
static float big_motor_position = 1.25f; // 大轴连续角，允许测试注入编码器取整后的角度。
static float mini_motor_speed; // 小轴相对大框的实测速度，单位 rad/s。
static float big_motor_speed; // 大 yaw 相对底盘的实测速度，单位 rad/s。
static uint32_t command_age_ms; // 最近一次原始收帧距本拍的时间，单位 ms。
static uint32_t big_feedback_generation; // 模拟大 yaw 编码器换段，检查旧滑模历史不会重放。
const Gimbal_Config_s *GimbalConfigFeed(void) { return &gimbal_configuration; }

static attitude_t imu_storage = {.Roll = -99.0f}; // 与失败报告使用不同值，发现误读旧存储。
static INS_Control_Snapshot_s ins_snapshot = {
    .yaw_total_rad = 6.5f,
    .pitch_rad = -0.5f,
    .gyro_rad_s = {1.25f, -2.5f, 3.75f},
    .attitude = {.Roll = 1.0f, .Pitch = 2.0f, .Yaw = 3.0f},
    .timestamp_ms = 1234u,
    .sequence = 17u,
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    .q = {1.0f, 0.0f, 0.0f, 0.0f}, // 默认水平静止。
#endif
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
static uint32_t dm_pitch_stops;
static uint32_t dm_pitch_enables;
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
    ++dm_pitch_enables;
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
static uint8_t mini_position_valid=1u, mini_current_valid=1u, mini_single_valid=1u;
static uint32_t mini_feedback_generation;
static unsigned mini_rebases;
Motor_Feedback_Status_e DJIMotorRebaseReference(DJIMotorInstance *motor,uint32_t now_ms)
{(void)now_ms;TEST_CHECK(motor==&motors[MOTOR_MINI_YAW]);++mini_rebases;mini_position_valid=1u;return MOTOR_FEEDBACK_OK;}
#endif
Motor_Feedback_Status_e DJIMotorGetFeedbackSnapshot(const DJIMotorInstance *motor, uint32_t now_ms,
    Motor_Feedback_Snapshot_s *snapshot)
{
    TEST_CHECK(motor == &motors[MOTOR_YAW] || motor == &motors[MOTOR_MINI_YAW]);
    *snapshot=(Motor_Feedback_Snapshot_s){.sample_sequence=1u,
        .position={.value=motor == &motors[MOTOR_YAW] ? big_motor_position :
            (gimbal_configuration.mini_yaw_center_deg + remainderf(motor->measure.angle_single_round -
                gimbal_configuration.mini_yaw_center_deg, 360.0f) + 360.0f) * DEGREE_2_RAD,.unit=MOTOR_UNIT_RAD,.reference=MOTOR_REFERENCE_OUTPUT_AXIS,
            .source_time_ms=now_ms,.sequence=1u,.valid=1u},
        .speed={.value=motor == &motors[MOTOR_YAW] ? big_motor_speed : mini_motor_speed,.unit=MOTOR_UNIT_RAD_S,.reference=MOTOR_REFERENCE_OUTPUT_AXIS,
            .source_time_ms=now_ms,.sequence=1u,.valid=1u},
        .current={.source_time_ms=now_ms,.valid=1u}};
    if (motor==&motors[MOTOR_YAW]) snapshot->continuity_generation=big_feedback_generation;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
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
    if (freshness)
        *freshness = (MessageFreshness_t){.valid=1u, .sequence=1u, .source_clock=MESSAGE_CLOCK_LOCAL,
            .source_time_ms=now_ms-command_age_ms, .received_time_ms=now_ms-command_age_ms, .published_time_ms=now_ms};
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

#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
// 全部反馈和驱动都是测试替身，但取消息、换方向和选择目标类型经过生产 GimbalTask。
static void RunSampledAxis(uint32_t now)
{
    current_time_ms = now;
    yaw_source_ms = now;
    base_source_ms = now;
    ins_snapshot.timestamp_ms = now;
    ResetActions();
    GimbalTask();
}

// 给两个算法完全相同的理想匀速反馈。目标角在两次收帧之间不变，不模拟真实电机。
static float RampResidual(unsigned interval, float speed, uint8_t use_rate)
{
    incoming_command = (Gimbal_Ctrl_Cmd_s){.gimbal_mode=GIMBAL_ZERO_FORCE};
    RunSampledAxis(current_time_ms + 2u); // 每段都清除控制器历史。
    incoming_command.gimbal_mode = GIMBAL_GYRO_MODE;
    incoming_command.pitch_sampled = 1u;
    incoming_command.trajectory_axes = use_rate ? GIMBAL_TRAJECTORY_PITCH : 0u;
    incoming_command.pitch_vel = -speed; // 速度输入单位为度/秒；物理抬头在 IMU 上为负。
    float sum = 0.0f;
    for (unsigned ms = 0u; ms <= 1200u; ms += 2u)
    {
        command_age_ms = ms % interval; // 保持最近的采样，不能预知下一个目标。
        incoming_command.pitch = -speed * (float)(ms - command_age_ms) * 0.001f;
        ins_snapshot.pitch_rad = -speed * (float)ms * 0.001f * DEGREE_2_RAD;
        ins_snapshot.gyro_rad_s[X] = -speed * DEGREE_2_RAD;
        RunSampledAxis(current_time_ms + 2u);
        TEST_CHECK(isfinite(dm_pitch_ref) && fabsf(dm_pitch_ref) <= 3.6f);
        if (ms > 200u) // 不比较起步，剩余 500 拍都在 0.25° 位置死区内。
        {
            const float residual = dm_pitch_ref - 1.2f; // 已给出理想跟随反馈，配平外的力矩越小越好。
            sum += residual * residual;
        }
    }
    return sqrtf(sum / 500.0f);
}

static void CheckRamp(void)
{
    gimbal_configuration.mini_yaw_smc_enabled = 1u;
    gimbal_configuration.big_yaw_smc_enabled = 1u;
    gimbal_configuration.pitch_sign = -1;
    gimbal_configuration.pitch_control.smc_enabled = 1u;
    gimbal_configuration.pitch_control.gravity_offset = 1.2f;
    gimbal_configuration.pitch_control.torque_limit = 3.6f;
    ins_snapshot.yaw_total_rad = 0.0f;
    current_time_ms = 2000u;
    base_wz = 0.0f;
    TEST_CHECK(GimbalInit());
    motors[MOTOR_MINI_YAW].measure.angle_single_round = gimbal_configuration.mini_yaw_center_deg;
    incoming_status = MESSAGE_OK;
    const unsigned periods[] = {2u, 10u, 20u};
    for (unsigned i = 0u; i < 3u; ++i)
    {
        for (int direction = -1; direction <= 1; direction += 2)
        {
            const float speed = 5.0f * (float)direction;
            const float angular = RampResidual(periods[i], speed, 0u);
            const float with_rate = RampResidual(periods[i], speed, 1u);
            printf("period_ms=%u speed_dps=%.1f angle_only_rms=%.8f with_rate_rms=%.8f\n",
                   periods[i], (double)speed, (double)angular, (double)with_rate);
            TEST_CHECK(with_rate < 1e-5f);
            if (periods[i] > 2u) TEST_CHECK(angular > 0.01f); // 阶梯目标的角差分确实产生了额外力矩。
        }
    }
}

// 指令走实际取消息和电机接口。反馈固定在零位，只比较控制器请求，不声称电机真的转过。
static void InitTrajectoryAxes(void)
{
    gimbal_configuration.mini_yaw_smc_enabled = 1u;
    gimbal_configuration.big_yaw_smc_enabled = 1u;
    gimbal_configuration.pitch_sign = -1;
    gimbal_configuration.pitch_control.smc_enabled = 1u;
    gimbal_configuration.pitch_control.gravity_offset = 1.2f;
    gimbal_configuration.pitch_control.torque_limit = 3.6f;
    ins_snapshot.pitch_rad = ins_snapshot.yaw_total_rad = 0.0f;
    memset(ins_snapshot.gyro_rad_s, 0, sizeof(ins_snapshot.gyro_rad_s));
    base_wz = 0.0f;
    TEST_CHECK(GimbalInit());
    motors[MOTOR_MINI_YAW].measure.angle_single_round = gimbal_configuration.mini_yaw_center_deg;
    incoming_status = MESSAGE_OK;
}

// 按整车调用顺序把同一拍的偏航和俯仰交给记录器，不以直接写入测试值代替任务接线。
static void CheckMotionLog(void)
{
    InitTrajectoryAxes();
    SentryPitchReset();
    incoming_command = (Gimbal_Ctrl_Cmd_s){
        .gimbal_mode = GIMBAL_GYRO_MODE, .pitch_sampled = 1u, .safety_generation = 31u,
        .trajectory_axes = GIMBAL_TRAJECTORY_YAW | GIMBAL_TRAJECTORY_PITCH, .yaw = 2.0f, .pitch = -1.0f,
    };
    base_wz = 1.25f; // 只记入轮速工况，不能驱动大轴。
    for (uint32_t now = 3000u; now <= 3500u; now += 2u)
    {
        SentryPitchBegin(now);
        sentry_pitch_stage.flags = SP_SELECTED | SP_READY | SP_RC | SP_ENABLE | SP_PUBLISHED |
            SP_ONLINE | SP_HAS_FRAME | SP_LEGAL | SP_AFTER_GATE | SP_SAFETY | SP_HEALTHY;
        sentry_pitch_stage.generation = incoming_command.safety_generation;
        sentry_pitch_stage.last_rx_ms = now;
        sentry_pitch_stage.wire = (2u << 22) | (2u << 16);
        RunSampledAxis(now);
        TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF, MOTOR_YAW)->reference == 0.0f);
        SentryPitchFinish();
    }
    SentryPitchBegin(3502u);
    sentry_pitch_stage.flags = SP_RC | SP_ONLINE | SP_HAS_FRAME | SP_SAFETY | SP_HEALTHY;
    sentry_pitch_stage.last_rx_ms = 3502u;
    SentryPitchFinish();
    const volatile SentryMotionLog_s *log = &sentry_motion_log;
    TEST_CHECK(log->magic == SM_MAGIC && log->reason == SM_RELEASE && log->samples == 250u);
    const volatile SentryMotionWindow_s *w = &log->data[0];
    TEST_CHECK(w->first_ms == 3002u && w->last_ms == 3500u && w->max_gap_ms == 2u);
    TEST_CHECK(w->yaw_motion == 250u && w->pitch_motion == 250u && w->split_imu == 0u);
    TEST_CHECK(w->yaw_sum2 == 1000.0f && fabsf(w->pitch_sum2 - 250.0f) < 0.01f);
    TEST_CHECK(w->wheel_wz2 == 390.625f && w->big_sum2 == 0.0f && w->mini_sum2 > 0.0f);
    TEST_CHECK(w->torque_sum2 > 0.0f && w->mini_peak < 0.01f);
}

// 向外请求不能吃掉制动余量。已接近边界且静止时不硬拉；收到向内目标后可以退出。
static void CheckTravelReserve(void)
{
    InitTrajectoryAxes();
    uint32_t ms = 2700u;
    for (int sign = -1; sign <= 1; sign += 2)
    for (unsigned mode = 0u; mode < 3u; ++mode)
    {
        incoming_command = (Gimbal_Ctrl_Cmd_s){.gimbal_mode = GIMBAL_ZERO_FORCE};
        RunSampledAxis(ms += 2u);
        const float rel = 72.0f * (float)sign;
        motors[MOTOR_MINI_YAW].measure.angle_single_round = gimbal_configuration.mini_yaw_center_deg + rel;
        ins_snapshot.yaw_total_rad = rel * DEGREE_2_RAD;
        mini_motor_speed = 0.0f;
        ins_snapshot.gyro_rad_s[Z] = 0.0f;
        incoming_command = (Gimbal_Ctrl_Cmd_s){
            .gimbal_mode = GIMBAL_GYRO_MODE, .pitch_sampled = mode != 0u,
            .trajectory_axes = mode == 2u ? GIMBAL_TRAJECTORY_YAW : 0u,
            .yaw = (float)sign * 95.0f, .yaw_vel = (float)sign * 60.0f, .yaw_acc = (float)sign * 200.0f,
        };
        for (unsigned i = 0u; i < 10u; ++i)
        {
            RunSampledAxis(ms += 2u);
            const MotorAction_s *mini = FindAction(MOTOR_ACTION_SET_REF, MOTOR_MINI_YAW);
            TEST_CHECK(mini && !FindAction(MOTOR_ACTION_STOP, MOTOR_MINI_YAW));
            TEST_CHECK(fabsf(mini->reference) < 1.0f);
        }
        TEST_CHECK(!sentry_motion_stage.yaw_motion);
        mini_motor_speed = ins_snapshot.gyro_rad_s[Z] = (float)sign * 0.3f;
        RunSampledAxis(ms += 2u);
        TEST_CHECK((float)sign * FindAction(MOTOR_ACTION_SET_REF, MOTOR_MINI_YAW)->reference < -1.0f);
        mini_motor_speed = ins_snapshot.gyro_rad_s[Z] = 0.0f;
        incoming_command.yaw = 0.0f;
        RunSampledAxis(ms += 2u);
        TEST_CHECK((float)sign * FindAction(MOTOR_ACTION_SET_REF, MOTOR_MINI_YAW)->reference < -1.0f);
    }
}

// 模拟末端偏了 1° 后停住。先在中心建立大轴世界目标，再注入误差，否则上电零位也会一起移动。
static void CheckVisualRestoring(void)
{
    InitTrajectoryAxes();
    uint32_t ms = 5000u;
    for (int sign = -1; sign <= 1; sign += 2)
    for (unsigned mode = 0u; mode < 3u; ++mode)
    {
        incoming_command = (Gimbal_Ctrl_Cmd_s){.gimbal_mode = GIMBAL_ZERO_FORCE};
        RunSampledAxis(ms += 2u);
        ins_snapshot.yaw_total_rad = ins_snapshot.pitch_rad = 0.0f;
        incoming_command = (Gimbal_Ctrl_Cmd_s){
            .gimbal_mode = GIMBAL_GYRO_MODE, .pitch_sampled = mode != 0u,
            .trajectory_axes = mode == 2u ? GIMBAL_TRAJECTORY_YAW | GIMBAL_TRAJECTORY_PITCH : 0u,
        };
        RunSampledAxis(ms += 2u);
        TEST_CHECK(dm_pitch_ref == 0.0f);
        ins_snapshot.yaw_total_rad = -(float)sign * DEGREE_2_RAD;
        ins_snapshot.pitch_rad = (float)sign * DEGREE_2_RAD; // 物理抬头为正，IMU 的 X 角方向相反。
        for (unsigned i = 0u; i < 250u; ++i)
            RunSampledAxis(ms += 2u);
        const float big = (float)sign * FindAction(MOTOR_ACTION_SET_REF, MOTOR_YAW)->reference;
        const float mini = (float)sign * FindAction(MOTOR_ACTION_SET_REF, MOTOR_MINI_YAW)->reference;
        const float delta = (float)sign * (dm_pitch_ref - 1.2f); // 只比较纠偏，不把配平算进去。
        printf("fixture=%u sign=%d big=%.4f mini=%.4f pitch_delta=%.6f\n",
               mode, sign, (double)big, (double)mini, (double)delta);
        if (!mode)
        {
            TEST_CHECK(fabsf(big - 125.664f) < 0.1f && fabsf(mini - 340.339f) < 0.1f);
            TEST_CHECK(fabsf(delta - 0.091630f) < 1e-4f);
        }
        else
        {
            TEST_CHECK(big > 135.0f && big < 165.0f);
            TEST_CHECK(mini > 500.0f && mini < 650.0f);
            TEST_CHECK(delta > 0.20f && delta < 0.22f);
        }
    }
}

// 每组只增加同帧的 2 rad/s²，保持角度和测量不变。比较差值，排除承重与回正项的变化。
static void CheckVisualPitchWeight(void)
{
    InitTrajectoryAxes();
    uint32_t ms = 8000u;
    const float errors[] = {0.0f, 4.0f, 6.0f, 8.0f, 9.0f};
    const float expected[] = {0.04f, 0.04f, 0.022f, 0.004f, 0.004f};
    for (unsigned i = 0u; i < sizeof(errors) / sizeof(errors[0]); ++i)
    {
        incoming_command = (Gimbal_Ctrl_Cmd_s){.gimbal_mode = GIMBAL_ZERO_FORCE};
        RunSampledAxis(ms += 2u);
        incoming_command = (Gimbal_Ctrl_Cmd_s){
            .gimbal_mode = GIMBAL_GYRO_MODE, .pitch_sampled = 1u, .pitch = -errors[i],
            .trajectory_axes = GIMBAL_TRAJECTORY_PITCH,
        };
        command_age_ms = 0u;
        for (unsigned j = 0u; j < 100u; ++j) RunSampledAxis(ms += 2u);
        const float base = dm_pitch_ref;
        incoming_command.pitch_acc = -2.0f / DEGREE_2_RAD;
        RunSampledAxis(ms += 2u);
        printf("pitch_error=%.1f accel_delta=%.6f\n", (double)errors[i], (double)(dm_pitch_ref - base));
        TEST_CHECK(fabsf(dm_pitch_ref - base - expected[i]) < 0.0001f);
        command_age_ms = 21u;
        RunSampledAxis(ms += 2u);
        TEST_CHECK(fabsf(dm_pitch_ref - base) < 0.0001f); // 导数失效，角度回正仍在。
    }
}

// 小轴若直接按上拍输出改增益，固定角差也可能出现两拍一循环的抖动。每组独立建时基。
static void CheckVisualRipple(void)
{
    InitTrajectoryAxes();
    uint32_t ms = 10000u;
    float worst = 0.0f;
    const float rates[] = {0.0f, 30.0f, -30.0f, 60.0f, -60.0f, 90.0f, -90.0f};
    for (unsigned i = 0u; i < sizeof(rates) / sizeof(rates[0]); ++i)
    for (unsigned step = 0u; step <= 240u; ++step)
    {
        incoming_command = (Gimbal_Ctrl_Cmd_s){.gimbal_mode = GIMBAL_ZERO_FORCE};
        RunSampledAxis(ms += 2u);
        incoming_command = (Gimbal_Ctrl_Cmd_s){
            .gimbal_mode = GIMBAL_GYRO_MODE, .pitch_sampled = 1u,
            .trajectory_axes = GIMBAL_TRAJECTORY_YAW, .yaw = (float)step * 0.1f, .yaw_vel = rates[i],
        };
        float low = 6001.0f, high = -6001.0f;
        for (unsigned j = 0u; j <= 150u; ++j)
        {
            RunSampledAxis(ms += 2u);
            const MotorAction_s *out = FindAction(MOTOR_ACTION_SET_REF, MOTOR_MINI_YAW);
            TEST_CHECK(out && fabsf(out->reference) <= 6000.01f && !FindAction(MOTOR_ACTION_STOP, MOTOR_MINI_YAW));
            if (j <= 110u) continue;
            low = fminf(low, out->reference);
            high = fmaxf(high, out->reference);
        }
        worst = fmaxf(worst, high - low);
    }
    printf("ripple_cases=1687 last_40_peak_to_peak=%.6f\n", (double)worst);
    TEST_CHECK(worst < 1.0f);
}

// 保持使能时切换来源、改变目标和撤掉导数。失能不受普通斜率限制，三轴立即归零。
static void CheckVisualHandover(void)
{
    InitTrajectoryAxes();
    uint32_t ms = 4000u;
    float last[3] = {0.0f}, peak[3] = {0.0f};
    for (unsigned j = 0u; j < 800u; ++j)
    {
        const unsigned phase = (j / 40u) % 4u;
        incoming_command = (Gimbal_Ctrl_Cmd_s){
            .gimbal_mode = GIMBAL_GYRO_MODE, .pitch_sampled = phase != 0u,
            .trajectory_axes = phase == 2u ? GIMBAL_TRAJECTORY_YAW | GIMBAL_TRAJECTORY_PITCH : 0u,
            .yaw = phase ? 24.0f : -24.0f, .pitch = phase ? -12.0f : 12.0f,
            .yaw_vel = 60.0f, .pitch_vel = 40.0f,
        };
        RunSampledAxis(ms += 2u);
        TEST_CHECK(!FindAction(MOTOR_ACTION_STOP, MOTOR_YAW) && !FindAction(MOTOR_ACTION_STOP, MOTOR_MINI_YAW));
        const float now[3] = {FindAction(MOTOR_ACTION_SET_REF, MOTOR_YAW)->reference,
                              FindAction(MOTOR_ACTION_SET_REF, MOTOR_MINI_YAW)->reference, dm_pitch_ref};
        TEST_CHECK(fabsf(now[0]) <= 6000.01f && fabsf(now[1]) <= 6000.01f && fabsf(now[2]) <= 3.6001f);
        for (unsigned k = 0u; k < 3u; ++k)
        {
            if (j >= 2u) peak[k] = fmaxf(peak[k], fabsf(now[k] - last[k])); // 不计从初始零值启用配平的一拍。
            last[k] = now[k];
        }
    }
    printf("step_big=%.4f step_mini=%.4f step_pitch=%.6f\n", (double)peak[0], (double)peak[1], (double)peak[2]);
    TEST_CHECK(peak[0] <= 200.01f && peak[1] <= 200.01f && peak[2] <= 0.06001f);
    TEST_CHECK(peak[0] > 0.0f && peak[1] > 0.0f && peak[2] > 0.0f);
    incoming_command.gimbal_mode = GIMBAL_ZERO_FORCE;
    RunSampledAxis(ms += 2u);
    TEST_CHECK(FindAction(MOTOR_ACTION_STOP, MOTOR_YAW) && FindAction(MOTOR_ACTION_STOP, MOTOR_MINI_YAW));
    TEST_CHECK(dm_pitch_ref == 0.0f);
    incoming_command.gimbal_mode = GIMBAL_GYRO_MODE;
    RunSampledAxis(ms += 2u);
    TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF, MOTOR_YAW)->reference == 0.0f);
    TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF, MOTOR_MINI_YAW)->reference == 0.0f && dm_pitch_ref == 0.0f);
}

// 轮速显示底盘旋转，但车体、两轴和 IMU 都不动。有效轮速只说明采样及时，不能证明车体在转。
static void CheckWheelSlip(void)
{
    InitTrajectoryAxes();
    incoming_command = (Gimbal_Ctrl_Cmd_s){.gimbal_mode = GIMBAL_GYRO_MODE};
    float peak_big = 0.0f, peak_mini = 0.0f;
    for (unsigned i = 0; i <= 600u; i += 2u)
    {
        // 轮速先正后负，依次经过手动保持、视觉仅角度和带导数的目标。
        base_wz = i < 300u ? 2.0f : -2.0f;
        incoming_command.pitch_sampled = i >= 100u;
        incoming_command.trajectory_axes = i >= 200u ? GIMBAL_TRAJECTORY_YAW : 0u;
        RunSampledAxis(1600u + i);
        const MotorAction_s *big = FindAction(MOTOR_ACTION_SET_REF, MOTOR_YAW);
        const MotorAction_s *mini = FindAction(MOTOR_ACTION_SET_REF, MOTOR_MINI_YAW);
        TEST_CHECK(big && mini && isfinite(big->reference) && isfinite(mini->reference));
        TEST_CHECK(!FindAction(MOTOR_ACTION_STOP, MOTOR_YAW) && !FindAction(MOTOR_ACTION_STOP, MOTOR_MINI_YAW));
        peak_big = fmaxf(peak_big, fabsf(big->reference));
        peak_mini = fmaxf(peak_mini, fabsf(mini->reference));
    }
    printf("wheel_only_peak_raw big=%.4f mini=%.4f\n", (double)peak_big, (double)peak_mini);
    TEST_CHECK(peak_big < 1.0f && peak_mini < 1.0f);

    // IMU 绕 X 倾斜 30°，总偏航速度 0.30 rad/s 都来自小轴，大轴仍静止。
    ins_snapshot.q[0] = 0.965925826f;
    ins_snapshot.q[1] = 0.258819045f;
    ins_snapshot.pitch_rad = 30.0f * DEGREE_2_RAD;
    ins_snapshot.gyro_rad_s[Y] = 0.15f;
    ins_snapshot.gyro_rad_s[Z] = 0.259807621f;
    mini_motor_speed = 0.30f;
    base_wz = 0.0f;
    RunSampledAxis(2202u);
    TEST_CHECK(fabsf(FindAction(MOTOR_ACTION_SET_REF, MOTOR_YAW)->reference) < 1.0f);
    mini_motor_speed = 0.0f; // 同样的 IMU 速度现在只来自大轴，应当制动。
    RunSampledAxis(2204u);
    TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF, MOTOR_YAW)->reference < -1.0f);

    ins_snapshot.q[0] = 0.0f; // 姿态不可信时不能回到轮速推算大轴的路径。
    RunSampledAxis(2206u);
    TEST_CHECK(FindAction(MOTOR_ACTION_STOP, MOTOR_YAW) && FindAction(MOTOR_ACTION_STOP, MOTOR_MINI_YAW));
    TEST_CHECK(dm_pitch_ref == 0.0f);
    ins_snapshot.q[0] = 0.965925826f;
    RunSampledAxis(2208u);
    TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF, MOTOR_YAW)->reference == 0.0f);
    RunSampledAxis(2210u);
    TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF, MOTOR_YAW)->reference < -1.0f);
    ++mini_feedback_generation; // 大轴也依赖小轴反馈，换段首拍不能沿用上段的大轴输出。
    RunSampledAxis(2212u);
    TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF, MOTOR_YAW)->reference == 0.0f);
    mini_motor_speed = NAN;
    RunSampledAxis(2214u);
    TEST_CHECK(FindAction(MOTOR_ACTION_STOP, MOTOR_YAW) && dm_pitch_ref == 0.0f);
}

// 让大轴相对底盘反转，末端保持世界角。固定转速只隔离位置取整的影响，不代表实车完全无滑移。
static void CheckInertialHold(void)
{
    InitTrajectoryAxes();
    gimbal_configuration.big_follow_max_dps = 120.0f;
    const float quantum = 6.283185307f / 8192.0f; // GM6020 每圈 8192 格。
    const float speeds[] = {0.6f, -0.6f, 3.14159265f, -3.14159265f};
    uint32_t now = 1500u;
    for (unsigned i = 0; i < sizeof(speeds) / sizeof(speeds[0]); ++i)
    {
        incoming_command = (Gimbal_Ctrl_Cmd_s){.gimbal_mode = GIMBAL_ZERO_FORCE};
        RunSampledAxis(now);
        TEST_CHECK(FindAction(MOTOR_ACTION_STOP, MOTOR_YAW) && dm_pitch_ref == 0.0f);
        // 交替覆盖仅角度和带同帧导数的视觉目标。末端世界速度均为零。
        incoming_command = (Gimbal_Ctrl_Cmd_s){
            .gimbal_mode = GIMBAL_GYRO_MODE, .pitch_sampled = 1u,
            .trajectory_axes = (i & 1u) ? GIMBAL_TRAJECTORY_YAW : 0u};
        base_wz = speeds[i];
        big_motor_speed = -base_wz;
        float peak = 0.0f;
        for (unsigned ms = 0; ms <= 1000u; ms += 2u)
        {
            const float encoder = 1.25f + big_motor_speed * (float)ms * 0.001f;
            big_motor_position = roundf(encoder / quantum) * quantum;
            now += 2u;
            RunSampledAxis(now);
            const MotorAction_s *out = FindAction(MOTOR_ACTION_SET_REF, MOTOR_YAW);
            TEST_CHECK(out && !FindAction(MOTOR_ACTION_STOP, MOTOR_YAW));
            TEST_CHECK(isfinite(out->reference));
            peak = fmaxf(peak, fabsf(out->reference));
        }
        printf("base_rad_s=%.4f hold_peak_raw=%.4f\n", (double)base_wz, (double)peak);
        TEST_CHECK(peak < 1.0f); // 原始输出不足 1 个整数单位；不能靠停止整组轴通过。
        incoming_command.yaw = 30.0f;
        now += 2u;
        RunSampledAxis(now);
        const MotorAction_s *out = FindAction(MOTOR_ACTION_SET_REF, MOTOR_YAW);
        TEST_CHECK(out && out->reference > 0.0f && out->reference <= 200.01f); // 真实跟随仍有方向和斜率限制。
        ++big_feedback_generation;
        now += 2u;
        RunSampledAxis(now);
        TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF, MOTOR_YAW)->reference == 0.0f);
        now += 2u;
    }
    // 新 IMU 和电机帧不能给旧轮速续期。恢复首拍从零开始，非有限速度同样停机。
    current_time_ms = yaw_source_ms = ins_snapshot.timestamp_ms = now;
    base_source_ms = now - 100u;
    ResetActions();
    GimbalTask();
    TEST_CHECK(FindAction(MOTOR_ACTION_STOP, MOTOR_YAW) && FindAction(MOTOR_ACTION_STOP, MOTOR_MINI_YAW));
    TEST_CHECK(dm_pitch_ref == 0.0f);
    RunSampledAxis(now + 2u);
    TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF, MOTOR_YAW)->reference == 0.0f);
    big_motor_speed = NAN;
    RunSampledAxis(now + 4u);
    TEST_CHECK(FindAction(MOTOR_ACTION_STOP, MOTOR_YAW) && dm_pitch_ref == 0.0f);
}

// 接收生产命令任务发布的话题，使用生产 GimbalTask 计算，电机替身只记录最终参考。
static void CheckTrackingTopic(void)
{
    InitTrajectoryAxes();
    float yaw[5] = {0}, pitch[5] = {0};
    for (unsigned sample = 0u; sample < 5u; ++sample)
    for (unsigned mode = 1u; mode <= 2u; ++mode)
    {
        // 各组从相同静止反馈开始，不让上一次残留的输出影响对照。
        incoming_command = (Gimbal_Ctrl_Cmd_s){.gimbal_mode = GIMBAL_ZERO_FORCE};
        RunSampledAxis(current_time_ms + 2u);
        unsigned id, source_mode, age, generation, axes;
        // 云台话题按字节紧凑排列，不能把成员地址作为要求自然对齐的 float * 交给 scanf。
        float yaw_deg, pitch_deg, yaw_vel, yaw_acc, pitch_vel, pitch_acc;
        TEST_CHECK(scanf("%u %u %u %u %u %f %f %f %f %f %f", &id, &source_mode, &age, &generation, &axes,
                         &yaw_deg, &pitch_deg, &yaw_vel, &yaw_acc, &pitch_vel, &pitch_acc) == 11);
        TEST_CHECK(id == sample && source_mode == mode && age <= 2u);
        TEST_CHECK(yaw_deg == 0.0f && pitch_deg == 0.0f);
        TEST_CHECK(axes == (GIMBAL_TRAJECTORY_YAW | GIMBAL_TRAJECTORY_PITCH));
        incoming_command = (Gimbal_Ctrl_Cmd_s){
            .gimbal_mode = GIMBAL_GYRO_MODE, .pitch_sampled = 1u,
            .safety_generation = generation, .trajectory_axes = (uint8_t)axes,
            .yaw = yaw_deg, .pitch = pitch_deg, .yaw_vel = yaw_vel, .yaw_acc = yaw_acc,
            .pitch_vel = pitch_vel, .pitch_acc = pitch_acc,
        };
        command_age_ms = age;
        RunSampledAxis(current_time_ms + 2u); // 首拍只建立控制器时间基准。
        TEST_CHECK(dm_pitch_ref == 0.0f);
        command_age_ms += 2u;
        RunSampledAxis(current_time_ms + 2u);
        const MotorAction_s *mini = FindAction(MOTOR_ACTION_SET_REF, MOTOR_MINI_YAW);
        const MotorAction_s *big = FindAction(MOTOR_ACTION_SET_REF, MOTOR_YAW);
        TEST_CHECK(mini && big && big->reference == 0.0f);
        TEST_CHECK(isfinite(mini->reference) && isfinite(dm_pitch_ref));
        printf("case=%u mode=%u mini_ref=%.6f pitch_ref=%.6f\n", sample, mode, mini->reference, dm_pitch_ref);
        if (mode == 1u)
        {
            yaw[sample] = mini->reference;
            pitch[sample] = dm_pitch_ref;
        }
        else
        {
            TEST_CHECK(mini->reference == yaw[sample] && dm_pitch_ref == pitch[sample]);
        }
    }
    // 相同角度下，单独改变速度或加速度必须只改变对应轴，不能只在记录中看见非零数。
    TEST_CHECK(fabsf(pitch[0] - 1.2f) < 1e-5f && fabsf(yaw[0]) < 1e-5f);
    TEST_CHECK(yaw[1] > yaw[0] && yaw[2] > yaw[0] && yaw[3] == yaw[0] && yaw[4] == yaw[0]);
    TEST_CHECK(pitch[3] < pitch[0] && pitch[4] < pitch[0] && pitch[1] == pitch[0] && pitch[2] == pitch[0]);
}

static void CheckTrajectoryAxes(void)
{
    const float d = 57.295779513f;
    InitTrajectoryAxes();
    incoming_command = (Gimbal_Ctrl_Cmd_s){
        .pitch_sampled = 1u, .gimbal_mode = GIMBAL_GYRO_MODE,
        .trajectory_axes = GIMBAL_TRAJECTORY_YAW | GIMBAL_TRAJECTORY_PITCH,
        .yaw_acc = 2.0f * d, .pitch_acc = 2.0f * d};
    RunSampledAxis(1300u);
    TEST_CHECK(dm_pitch_ref == 0.0f); // 首拍不加配平，也不加外部导数。
    RunSampledAxis(1302u);
    TEST_CHECK(fabsf(dm_pitch_ref - 1.16f) < 1e-5f); // 正向 IMU 加速度是物理低头，1.2 − 0.2×0.1×2。
    TEST_CHECK(fabsf(FindAction(MOTOR_ACTION_SET_REF,MOTOR_MINI_YAW)->reference - 20.0f) < 0.001f);
    TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF,MOTOR_YAW)->reference == 0.0f); // 不能向两个轴重复加相同前馈。
    incoming_command.yaw_acc = incoming_command.pitch_acc = 0.0f;
    incoming_command.yaw_vel = 0.30f * d;
    incoming_command.pitch_vel = -0.10f * d;
    base_wz = 0.20f;
    big_motor_speed = 0.10f;
    ins_snapshot.gyro_rad_s[Z] = 0.30f; // 总偏航与本拍底盘、大轴和小轴速度一致。
    RunSampledAxis(1304u);
    TEST_CHECK(fabsf(FindAction(MOTOR_ACTION_SET_REF,MOTOR_MINI_YAW)->reference) < 0.001f); // 底盘和大轴已经实现总速度。
    TEST_CHECK(fabsf(dm_pitch_ref - 1.22f) < 1e-5f); // 本应到 1.248，但从 1.16 起每 2 ms 最多加 0.06。
    incoming_command.yaw_vel = 0.0f;
    RunSampledAxis(1306u);
    TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF,MOTOR_MINI_YAW)->reference < 0.0f); // 零世界速度仍须抵消基座旋转。
    command_age_ms = 21u;
    incoming_command.pitch_acc = 3.0f * d;
    incoming_command.yaw_acc = 3.0f * d;
    for (unsigned ms = 1308u; ms <= 1316u; ms += 2u)
        RunSampledAxis(ms);
    TEST_CHECK(fabsf(dm_pitch_ref - 1.2f) < 1e-5f); // 话题刚发布，但 USB 收到的原帧已过期。
    TEST_CHECK(fabsf(FindAction(MOTOR_ACTION_SET_REF,MOTOR_MINI_YAW)->reference) < 0.001f);
    command_age_ms = 0u;
    incoming_command.gimbal_mode = GIMBAL_ZERO_FORCE;
    RunSampledAxis(1317u); // 清掉前一段的角度历史，再从端点静止开始。
    incoming_command.gimbal_mode = GIMBAL_GYRO_MODE;
    incoming_command.pitch_vel = 0.0f;
    incoming_command.pitch_acc = -2.0f * d;
    incoming_command.pitch = -25.0f;
    ins_snapshot.pitch_rad = -25.0f / d;
    RunSampledAxis(1318u);
    RunSampledAxis(1320u);
    TEST_CHECK(fabsf(dm_pitch_ref - 1.2f) < 1e-5f); // 到达上限后不能再叠加向外的加速度。
    incoming_command.pitch_vel = NAN;
    RunSampledAxis(1322u);
    TEST_CHECK(FindAction(MOTOR_ACTION_STOP,MOTOR_YAW) && dm_pitch_ref == 0.0f);
    incoming_command.pitch_vel = 0.0f;
    incoming_command.pitch_sampled = 0u;
    RunSampledAxis(1324u);
    TEST_CHECK(FindAction(MOTOR_ACTION_STOP,MOTOR_YAW)); // 来源不符不能采用任一导数。
    incoming_command.pitch_sampled = 1u;
    incoming_command.trajectory_axes = 0x80u;
    RunSampledAxis(1326u);
    TEST_CHECK(FindAction(MOTOR_ACTION_STOP,MOTOR_MINI_YAW)); // 未定义的轴位也不能放行。
    // 大轴还没追上时，小轴已经到达独立限位。不能用总目标的速度或加速度继续向外推。
    motors[MOTOR_MINI_YAW].measure.angle_single_round = gimbal_configuration.mini_yaw_center_deg + 80.0f - 360.0f;
    ins_snapshot.yaw_total_rad = 80.0f * DEGREE_2_RAD;
    base_wz = big_motor_speed = 0.0f;
    ins_snapshot.gyro_rad_s[Z] = 0.0f;
    incoming_command.trajectory_axes = GIMBAL_TRAJECTORY_YAW;
    incoming_command.yaw = 90.0f;
    incoming_command.yaw_vel = 0.4f * d;
    incoming_command.yaw_acc = 2.0f * d;
    RunSampledAxis(1328u);
    RunSampledAxis(1330u);
    TEST_CHECK(fabsf(FindAction(MOTOR_ACTION_SET_REF,MOTOR_MINI_YAW)->reference) < 0.001f);
}

static void CheckSampledAxis(void)
{
    gimbal_configuration.mini_yaw_smc_enabled = 1u;
    gimbal_configuration.big_yaw_smc_enabled = 1u;
    gimbal_configuration.pitch_sign = -1;
    gimbal_configuration.pitch_control.smc_enabled = 1u;
    gimbal_configuration.pitch_control.gravity_offset = 1.2f;
    gimbal_configuration.pitch_control.torque_limit = 3.6f;
    ins_snapshot.pitch_rad = 0.0f;
    ins_snapshot.gyro_rad_s[X] = 0.0f;
    TEST_CHECK(GimbalInit() == 1u);
    incoming_status = MESSAGE_OK;
    incoming_command = (Gimbal_Ctrl_Cmd_s){
        .yaw = 380.0f, .pitch_sampled = 1u, .gimbal_mode = GIMBAL_GYRO_MODE};
    for (unsigned ms = 2u; ms <= 1200u; ms += 2u)
    {
        // IMU 正向对应物理低头，每 10 ms 变化 0.015°。只比较相对配平的校正项。
        incoming_command.pitch = ms <= 200u ? 0.0f : (float)((ms - 200u) / 10u) * 0.015f;
        RunSampledAxis(1234u + ms);
        if (ms == 2u)
            TEST_CHECK(dm_pitch_ref == 0.0f);
        if (ms > 400u)
            TEST_CHECK(dm_pitch_ref > 0.0f && dm_pitch_ref < 1.2f);
    }
    const uint32_t enables = dm_pitch_enables;
    const uint32_t stops = dm_pitch_stops;
    incoming_command.pitch_sampled = 2u;
    RunSampledAxis(2436u);
    TEST_CHECK(dm_pitch_stops > stops && dm_pitch_ref == 0.0f && dm_pitch_enables == enables);
    TEST_CHECK(FindAction(MOTOR_ACTION_STOP, MOTOR_YAW) != NULL);
    incoming_command.pitch_sampled = 1u;
    RunSampledAxis(2438u);
    TEST_CHECK(dm_pitch_ref == 0.0f); // 重新开始时不继承错误前的输出。
    RunSampledAxis(2440u);
    TEST_CHECK(dm_pitch_ref > 0.0f && dm_pitch_ref < 1.2f);
    dm_feedback_age_ms = 21u;
    RunSampledAxis(2442u);
    TEST_CHECK(dm_pitch_ref == 0.0f);
    dm_feedback_age_ms = 0u;
    RunSampledAxis(2444u);
    TEST_CHECK(dm_pitch_ref == 0.0f);
    RunSampledAxis(2446u);
    TEST_CHECK(dm_pitch_ref > 0.0f && dm_pitch_ref < 1.2f);
}
#endif

int main(int argc, char **argv)
{
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    if (argc == 2 && strcmp(argv[1], "visual-pitch-weight") == 0)
    {
        CheckVisualPitchWeight();
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "visual-restoring") == 0)
    {
        CheckVisualRestoring();
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "visual-handover") == 0)
    {
        CheckVisualHandover();
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "visual-ripple") == 0)
    {
        CheckVisualRipple();
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "travel-reserve") == 0)
    {
        CheckTravelReserve();
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "motion-log") == 0)
    {
        CheckMotionLog();
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "inertial-config") == 0)
    {
        // 这台车的小轴是正向直驱。单圈角与输出轴速度不能采用两套减速比或方向。
        gimbal_configuration.big_yaw_smc_enabled = gimbal_configuration.mini_yaw_smc_enabled = 1u;
        Motor_Output_Axis_Config_s *axis = &gimbal_configuration.mini_yaw_motor_config.output_axis;
        axis->gear_ratio = 2.0f;
        TEST_CHECK(!GimbalInit() && motor_attempt == 0u);
        axis->gear_ratio = 1.0f;
        axis->direction = MOTOR_AXIS_DIRECTION_REVERSE;
        TEST_CHECK(!GimbalInit() && motor_attempt == 0u);
        axis->direction = MOTOR_AXIS_DIRECTION_NORMAL;
        gimbal_configuration.yaw_sign = 0;
        TEST_CHECK(!GimbalInit() && motor_attempt == 0u);
        gimbal_configuration.yaw_sign = 1;
        gimbal_configuration.mini_yaw_center_deg = NAN;
        TEST_CHECK(!GimbalInit() && motor_attempt == 0u);
        gimbal_configuration.mini_yaw_center_deg = 284.21f;
        TEST_CHECK(GimbalInit());
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "wheel-slip") == 0)
    {
        CheckWheelSlip();
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "inertial-hold") == 0)
    {
        CheckInertialHold();
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "ramp") == 0)
    {
        CheckRamp();
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "tracking-topic") == 0)
    {
        CheckTrackingTopic();
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "trajectory") == 0)
    {
        CheckTrajectoryAxes();
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "sampled-pitch") == 0)
    {
        CheckSampledAxis();
        return 0;
    }
#endif
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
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
        gimbal_configuration.big_yaw_smc_enabled = 1u;
        gimbal_configuration.pitch_control.smc_enabled = 1u;
        TEST_CHECK(GimbalInit() == 1u);
        TEST_CHECK(motor_configs[MOTOR_YAW].controller_setting_init_config.outer_loop_type == OPEN_LOOP);
        TEST_CHECK(motor_configs[MOTOR_YAW].controller_setting_init_config.close_loop_type == OPEN_LOOP);
        TEST_CHECK(motor_configs[MOTOR_MINI_YAW].controller_setting_init_config.outer_loop_type == OPEN_LOOP);
        TEST_CHECK(motor_configs[MOTOR_MINI_YAW].controller_setting_init_config.close_loop_type == OPEN_LOOP);
        current_time_ms=1234u; yaw_source_ms=current_time_ms;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
        base_source_ms=current_time_ms;
#endif
        incoming_status=MESSAGE_OK; // 测试实际云台控制，不能让空消息的停止分支掩盖滑模路径。
        incoming_command=(Gimbal_Ctrl_Cmd_s){.yaw=380.0f,.pitch=0,.gimbal_mode=GIMBAL_GYRO_MODE};
        GimbalTask();
        TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF,MOTOR_YAW)->reference==0.0f);
        TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF,MOTOR_MINI_YAW)->reference==0.0f);
        action_count=0u;current_time_ms+=2u;yaw_source_ms=current_time_ms;ins_snapshot.timestamp_ms=current_time_ms;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
        base_source_ms=current_time_ms;
#endif
        GimbalTask();
        TEST_CHECK(isfinite(FindAction(MOTOR_ACTION_SET_REF,MOTOR_YAW)->reference));
        TEST_CHECK(fabsf(FindAction(MOTOR_ACTION_SET_REF,MOTOR_YAW)->reference)<=200.01f);
        TEST_CHECK(fabsf(FindAction(MOTOR_ACTION_SET_REF,MOTOR_MINI_YAW)->reference)<=200.01f);
        TEST_CHECK(isfinite(dm_pitch_ref) && fabsf(dm_pitch_ref)<=gimbal_configuration.pitch_control.torque_limit);
        incoming_command.yaw=500.0f; // 追中目标在大yaw正方向，开环输出应为正。
        current_time_ms+=2u;yaw_source_ms=current_time_ms;ins_snapshot.timestamp_ms=current_time_ms;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
        base_source_ms=current_time_ms;
#endif
        ResetActions();GimbalTask();
        TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF,MOTOR_YAW)->reference>0.0f);
        ++big_feedback_generation; // 反馈换段后首帧只建立时间基准。
        current_time_ms+=2u;yaw_source_ms=current_time_ms;ins_snapshot.timestamp_ms=current_time_ms;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
        base_source_ms=current_time_ms;
#endif
        ResetActions();GimbalTask();
        TEST_CHECK(FindAction(MOTOR_ACTION_SET_REF,MOTOR_YAW)->reference==0.0f);
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
        base_valid=0u; // 轮速失效时不再沿用滑模输出，即使 IMU 和电机反馈仍新鲜。
        ResetActions();GimbalTask();
        TEST_CHECK(FindAction(MOTOR_ACTION_STOP,MOTOR_YAW)!=NULL);
#endif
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
    TEST_CHECK(publish_count == 1u && published_feedback.yaw_motor_single_round_angle == 42u);

    CheckTracking(10.0f, -60.0f); // 低于下限，钳到 -25 度。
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

    dm_feedback_age_ms = 21u; // DM 超过配置的 20 ms，即使 IMU 和两路 yaw 有效也必须给零力矩。
    CheckTracking(0.0f, 10.0f);
    TEST_CHECK(dm_pitch_ref == 0.0f);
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
