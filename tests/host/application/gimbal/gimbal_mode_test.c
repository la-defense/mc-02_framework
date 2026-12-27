/**
 * @file gimbal_mode_test.c
 * @brief 通过 main() 调用生产 GimbalTask，检查模式、参考单位和失效命令处理。
 * @note 只替换 INS、消息中心和电机接口；由独立主机测试运行，不启动 RTOS 或连接电机。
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

#include <stddef.h>
#include <stdint.h>
#include <math.h>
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
    Closeloop_Type_e loop;
    Feedback_Source_e source;
    float reference;
} MotorAction_s;

CAN_HandleTypeDef hcan3 = {3u};

static Gimbal_Config_s gimbal_configuration = {
    .gimbal_type = SINGLE_GIMBAL,
    .yaw_motor_config = {
        .can_init_config = {.can_bus = PLATFORM_CAN_BUS_3, .tx_id = 1u},
        .controller_param_init_config = {
            .angle_PID = {.Kp = 3.25f}, .speed_PID = {.Kp = 4.5f},
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .output_axis = {1.0f, MOTOR_AXIS_DIRECTION_NORMAL},
        .motor_type = GM6020,
    },
    .pitch_motor_config = {
        .can_init_config = {.can_bus = PLATFORM_CAN_BUS_3, .tx_id = 2u},
        .controller_param_init_config = {
            .angle_PID = {.Kp = 6.25f}, .speed_PID = {.Kp = 7.5f},
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .output_axis = {1.0f, MOTOR_AXIS_DIRECTION_NORMAL},
        .motor_type = GM6020,
    },
};
const Gimbal_Config_s *GimbalConfigFeed(void) { return &gimbal_configuration; }

static attitude_t imu_storage = {.Roll = -99.0f}; // 与快照使用不同值，发现误读旧存储。
static INS_Control_Snapshot_s ins_snapshot = {
    .yaw_rad = 0.25f,
    .yaw_total_rad = 6.5f,
    .pitch_rad = -0.5f,
    .gyro_rad_s = {1.25f, -2.5f, 3.75f},
    .attitude = {.Roll = 1.0f, .Pitch = 2.0f, .Yaw = 3.0f}, // 上报使用这份度制姿态。
    .timestamp_ms = 1234u,
    .sequence = 17u,
    .valid = 1u};
static DJIMotorInstance motors[2];
static Motor_Init_Config_s motor_configs[2];
static unsigned motor_init_count;
static unsigned startup_scenario, motor_attempt, rollback_count; // 记录启动失败注入与清理次数。
static uint8_t rolled_back[2]; // 检查两台电机分别被撤销。
static MotorAction_s actions[16];
static uint8_t reject_generation_reference; // 模拟云台参考被安全管理拒绝。
static uint32_t observed_generation; // 检查云台是否保留命令携带的代际。
static size_t action_count;
static Gimbal_Ctrl_Cmd_s incoming_command;
static MessageStatus_t incoming_status = MESSAGE_ERR_EMPTY;
static uint32_t current_time_ms;
static Gimbal_Upload_Data_s published_feedback;
static unsigned publish_count;
static unsigned invalidate_count; // 记录旧消息何时被撤销。
static uint32_t yaw_source_ms, published_source_ms, published_max_age_ms; // 核对两路来源与交付期限。
static uint8_t yaw_valid = 1u; // 模拟编码器当前是否有合法反馈。
static unsigned topics_init_count;
static struct MessagePublisher publisher_storage;
static struct MessageSubscriber subscriber_storage;

static uint8_t MotorIndex(const DJIMotorInstance *motor)
{
    TEST_CHECK(motor == &motors[0] || motor == &motors[1]);
    return (uint8_t)(motor == &motors[1]);
}

static void RecordMotorAction(MotorAction_s action)
{
    TEST_CHECK(action_count < sizeof(actions) / sizeof(actions[0]));
    actions[action_count++] = action;
}

attitude_t *INS_GetStorage(void)
{
    if (startup_scenario == 5u) return NULL; // 模拟姿态存储不可用。
    return &imu_storage;
}

uint8_t INSGetControlSnapshot(INS_Control_Snapshot_s *snapshot)
{
    if (snapshot == NULL)
        return 0u;
    *snapshot = ins_snapshot;
    return ins_snapshot.valid;
}

uint32_t PlatformTimeNowMs(void)
{
    return current_time_ms;
}

uint8_t RobotTopicsInit(void)
{
    ++topics_init_count;
    return 1u;
}

DJIMotorInstance *DJIMotorInit(const Motor_Init_Config_s *config)
{
    ++motor_attempt; // 每次电机申请均记录，包括失败的申请。
    if (startup_scenario == motor_attempt && startup_scenario <= 2u) return NULL; // 分别注入第一、二台失败。
    TEST_CHECK(config != NULL);
    TEST_CHECK(motor_init_count < 2u);
    TEST_CHECK(config->can_init_config.can_bus == PLATFORM_CAN_BUS_3);
    TEST_CHECK(config->can_init_config.tx_id == motor_init_count + 1u);
    motor_configs[motor_init_count] = *config;
    motors[motor_init_count].measure.angle_single_round =
        motor_init_count == 0u ? 42.0f : 17.0f;
    return &motors[motor_init_count++];
}

uint8_t DJIMotorRollbackStartup(DJIMotorInstance *motor)
{
    if (startup_scenario == 4u) return 0u; // 模拟启动资源无法安全释放。
    for (unsigned i = 0u; i < 2u; ++i)
        if (motor == &motors[i] && !rolled_back[i])
        {
            rolled_back[i] = 1u; // 记录已释放的指定实例。
            ++rollback_count; // 检查无遗漏和重复释放。
            return 1u;
        }
    return 0u; // 未登记或重复回退均视为失败。
}

void DJIMotorStop(DJIMotorInstance *motor)
{
    RecordMotorAction((MotorAction_s){.action = MOTOR_ACTION_STOP,
                                      .motor_index = MotorIndex(motor)});
}

void DJIMotorEnable(DJIMotorInstance *motor)
{
    RecordMotorAction((MotorAction_s){.action = MOTOR_ACTION_ENABLE,
                                      .motor_index = MotorIndex(motor)});
}

void DJIMotorChangeFeed(DJIMotorInstance *motor, Closeloop_Type_e loop,
                        Feedback_Source_e source)
{
    RecordMotorAction((MotorAction_s){.action = MOTOR_ACTION_CHANGE_FEED,
                                      .motor_index = MotorIndex(motor),
                                      .loop = loop,
                                      .source = source});
}

void DJIMotorSetRef(DJIMotorInstance *motor, float reference)
{
    RecordMotorAction((MotorAction_s){.action = MOTOR_ACTION_SET_REF,
                                      .motor_index = MotorIndex(motor),
                                      .reference = reference});
}

uint8_t DJIMotorSetRefForGeneration(DJIMotorInstance *motor, float reference, uint32_t generation)
{
    observed_generation = generation; // 记录命令交给电机的原代际。
    if (motor == NULL) return 0u; // 无实例时拒绝写入。
    if (reject_generation_reference && MotorIndex(motor) == 1u) return 0u; // 大 yaw 已写入后拒绝 pitch。
    DJIMotorSetRef(motor, reference); // 沿用已有的调用记录。
    return 1u;
}

void DJIMotorGetSummary(DJIMotorInstance *motor, DJIMotorSummary_t *summary)
{
    (void)motor;
    (void)summary;
}

/* 达妙 pitch 在测试里只记录力矩和停止次数，不连接 CAN。 */
struct DMMotorInstance
{
    uint8_t reserved;
};
static struct DMMotorInstance dm_pitch_instance;
static float dm_pitch_ref;
static uint32_t dm_pitch_stops;
DMMotorInstance *DMMotorInit(const Motor_Init_Config_s *config)
{
    (void)config;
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

DMMotorStatus_t DMMotorGetMeasure(const DMMotorInstance *motor, DMMotorMeasure_t *measure)
{
    (void)motor;
    (void)measure;
    return DMMOTOR_STATUS_NOT_READY; // 本文件只验两轴 DJI 构型，不提供 DM 反馈。
}

Motor_Feedback_Status_e DJIMotorGetFeedbackSnapshot(const DJIMotorInstance *motor, uint32_t now_ms,
    Motor_Feedback_Snapshot_s *snapshot)
{
    (void)motor;
    *snapshot=(Motor_Feedback_Snapshot_s){.position={.unit=MOTOR_UNIT_RAD,
        .reference=MOTOR_REFERENCE_OUTPUT_AXIS,.source_time_ms=now_ms,.sequence=1u,.valid=1u}};
    return MOTOR_FEEDBACK_OK;
}

uint8_t DJIMotorGetSingleTurnAngle(const DJIMotorInstance *motor, float *angle_deg, uint32_t *source_time_ms)
{
    TEST_CHECK(motor == &motors[0]); // 云台方向只使用 yaw 编码器。
    if (!yaw_valid) return 0u;
    *angle_deg = motor->measure.angle_single_round;
    *source_time_ms = yaw_source_ms;
    return 1u;
}

MessagePublisher_t *MessagePublisherRegister(MessageTopicId_t topic_id,
                                             MessageEndpointId_t endpoint_id)
{
    TEST_CHECK(topic_id == ROBOT_TOPIC_GIMBAL_FEEDBACK);
    TEST_CHECK(endpoint_id == ROBOT_TOPIC_ENDPOINT_GIMBAL);
    return &publisher_storage;
}

MessageSubscriber_t *MessageSubscriberRegister(MessageTopicId_t topic_id,
                                               MessageEndpointId_t endpoint_id)
{
    TEST_CHECK(topic_id == ROBOT_TOPIC_GIMBAL_COMMAND);
    TEST_CHECK(endpoint_id == ROBOT_TOPIC_ENDPOINT_GIMBAL);
    return &subscriber_storage;
}

MessageStatus_t MessageEndpointPairRegister(MessageTopicId_t pub_topic, MessageTopicId_t sub_topic,
    MessageEndpointId_t endpoint, MessagePublisher_t **publisher, MessageSubscriber_t **subscriber)
{
    TEST_CHECK(pub_topic == ROBOT_TOPIC_GIMBAL_FEEDBACK && sub_topic == ROBOT_TOPIC_GIMBAL_COMMAND);
    TEST_CHECK(endpoint == ROBOT_TOPIC_ENDPOINT_GIMBAL && publisher != NULL && subscriber != NULL);
    if (startup_scenario == 3u || startup_scenario == 4u) return MESSAGE_ERR_CAPACITY; // 注入成对登记失败。
    *publisher = &publisher_storage; // 成功时同时交付发布句柄。
    *subscriber = &subscriber_storage; // 成功时同时交付订阅句柄。
    return MESSAGE_OK;
}

MessageStatus_t MessageReadSnapshot(MessageSubscriber_t *subscriber, void *output,
                                    size_t output_size, uint32_t now_ms,
                                    MessageFreshness_t *freshness)
{
    TEST_CHECK(subscriber == &subscriber_storage);
    TEST_CHECK(output != NULL && output_size == sizeof(incoming_command));
    TEST_CHECK(now_ms == current_time_ms);
    TEST_CHECK(freshness == NULL);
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
    TEST_CHECK(published_time_ms == current_time_ms);
    memcpy(&published_feedback, data, sizeof(published_feedback));
    published_source_ms = source_time_ms;
    published_max_age_ms = source_max_age_ms;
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

static const MotorAction_s *FindAction(MotorAction_e action, uint8_t motor_index,
                                       Closeloop_Type_e loop)
{
    for (size_t index = 0u; index < action_count; ++index)
    {
        if (actions[index].action == action &&
            actions[index].motor_index == motor_index &&
            (action != MOTOR_ACTION_CHANGE_FEED || actions[index].loop == loop))
            return &actions[index];
    }
    return NULL;
}

static void CheckActiveMode(gimbal_mode_e mode, float yaw_deg, float pitch_deg)
{
    incoming_command = (Gimbal_Ctrl_Cmd_s){
        .yaw = yaw_deg,
        .pitch = pitch_deg,
        .gimbal_mode = mode};
    incoming_status = MESSAGE_OK;
    ResetActions();

    GimbalUpdateFeedback(); // 遵循整车周期顺序，先刷新反馈再运行控制。
    GimbalTask();

    TEST_CHECK(action_count == 8u);
    for (uint8_t motor_index = 0u; motor_index < 2u; ++motor_index)
    {
        TEST_CHECK(FindAction(MOTOR_ACTION_ENABLE, motor_index, OPEN_LOOP) != NULL);
        TEST_CHECK(FindAction(MOTOR_ACTION_STOP, motor_index, OPEN_LOOP) == NULL);

        const MotorAction_s *angle_feed =
            FindAction(MOTOR_ACTION_CHANGE_FEED, motor_index, ANGLE_LOOP);
        const MotorAction_s *speed_feed =
            FindAction(MOTOR_ACTION_CHANGE_FEED, motor_index, SPEED_LOOP);
        TEST_CHECK(angle_feed != NULL && angle_feed->source == OTHER_FEED);
        TEST_CHECK(speed_feed != NULL && speed_feed->source == OTHER_FEED);
    }

    const MotorAction_s *yaw_ref = FindAction(MOTOR_ACTION_SET_REF, 0u, OPEN_LOOP);
    const MotorAction_s *pitch_ref = FindAction(MOTOR_ACTION_SET_REF, 1u, OPEN_LOOP);
    TEST_CHECK(yaw_ref != NULL && fabsf(yaw_ref->reference - yaw_deg * DEGREE_2_RAD) < 1e-6f);
    TEST_CHECK(pitch_ref != NULL && fabsf(pitch_ref->reference - pitch_deg * DEGREE_2_RAD) < 1e-6f);
}

static void CheckStoppedMode(void)
{
    ResetActions();
    GimbalUpdateFeedback(); // 停止输出仍可发布有效反馈。
    GimbalTask();

    TEST_CHECK(action_count == 4u);
    for (uint8_t motor_index = 0u; motor_index < 2u; ++motor_index)
    {
        TEST_CHECK(FindAction(MOTOR_ACTION_STOP, motor_index, OPEN_LOOP) != NULL);
        const MotorAction_s *reference =
            FindAction(MOTOR_ACTION_SET_REF, motor_index, OPEN_LOOP);
        TEST_CHECK(reference != NULL && reference->reference == 0.0f);
        TEST_CHECK(FindAction(MOTOR_ACTION_ENABLE, motor_index, OPEN_LOOP) == NULL);
    }
}

static void CheckFeedbackSource(const Motor_Signal_Source_s *source,
                                float expected_value, Motor_Unit_e expected_unit)
{
    TEST_CHECK(source->read != NULL);
    TEST_CHECK(source->context != NULL);
    TEST_CHECK(source->unit == expected_unit);
    TEST_CHECK(source->reference == MOTOR_REFERENCE_EXTERNAL);
    TEST_CHECK(source->max_age_ms == 5u);

    Motor_Signal_Snapshot_s snapshot = {0};
    TEST_CHECK(source->read(source->context, &snapshot) == MOTOR_FEEDBACK_OK);
    TEST_CHECK(snapshot.valid == 1u && snapshot.sequence == ins_snapshot.sequence);
    TEST_CHECK(snapshot.source_time_ms == ins_snapshot.timestamp_ms);
    TEST_CHECK(snapshot.unit == expected_unit);
    TEST_CHECK(snapshot.reference == MOTOR_REFERENCE_EXTERNAL);
    TEST_CHECK(fabsf(snapshot.value - expected_value) < 1e-6f);
}

static void TestFeedbackConfiguration(void)
{
    for (uint8_t index = 0u; index < 2u; ++index)
    {
        TEST_CHECK(motor_configs[index].controller_setting_init_config.angle_feedback_source == OTHER_FEED);
        TEST_CHECK(motor_configs[index].controller_setting_init_config.speed_feedback_source == OTHER_FEED);
        CheckFeedbackSource(&motor_configs[index].controller_param_init_config.other_angle_feedback,
                            index == 0u ? 6.5f : -0.5f, MOTOR_UNIT_RAD);
        CheckFeedbackSource(&motor_configs[index].controller_param_init_config.other_speed_feedback,
                            index == 0u ? 3.75f : 1.25f, MOTOR_UNIT_RAD_S);
    }
}

int main(int argc, char **argv)
{
    if (argc == 2 && strncmp(argv[1], "release-", 8u) == 0)
    {
        TEST_CHECK(GimbalInit() == 1u); // 先取得两台已登记电机。
        const uint8_t fail = (uint8_t)(strcmp(argv[1], "release-failure") == 0); // 在成功初始化后注入回退失败。
        if (fail) startup_scenario = 4u;
        TEST_CHECK(GimbalReleaseStartupDevices() == (uint8_t)!fail);
        TEST_CHECK(rollback_count == (fail ? 0u : 2u)); // 成功路径必须撤销所有实例。
        TEST_CHECK(GimbalReleaseStartupDevices() == 1u); // 不得再次传递已交还的指针。
        return 0;
    }
    if (argc == 2)
    {
        startup_scenario = (unsigned)(argv[1][0] - '0'); // 独立进程选择失败场景。
        TEST_CHECK(startup_scenario >= 1u && startup_scenario <= 5u);
        TEST_CHECK(GimbalInit() == 0u); // 任何依赖失败都不能启动模块。
        if (startup_scenario == 4u)
            TEST_CHECK(GimbalInitRollbackFailed() != 0u); // 无法回退需升级为整车故障。
        else
        {
            const unsigned expected = startup_scenario == 3u ? 2u : (startup_scenario == 2u ? 1u : 0u); // 先前成功的电机都应撤销。
            TEST_CHECK(!GimbalInitRollbackFailed() && rollback_count == expected);
            for (unsigned i = 0u; i < expected; ++i) TEST_CHECK(rolled_back[i]); // 每台已注册电机均已回退。
        }
        return 0;
    }
    TEST_CHECK(GimbalInit() == 1u);
    TEST_CHECK(topics_init_count == 1u && motor_init_count == 2u);
    TEST_CHECK(motor_configs[0].controller_param_init_config.angle_PID.Kp == 3.25f &&
               motor_configs[0].controller_param_init_config.speed_PID.Kp == 4.5f);
    TEST_CHECK(motor_configs[1].controller_param_init_config.angle_PID.Kp == 6.25f &&
               motor_configs[1].controller_param_init_config.speed_PID.Kp == 7.5f);
    TestFeedbackConfiguration();

    current_time_ms = 1234u;
    yaw_source_ms = current_time_ms - 4u; // 编码器更早，但姿态先到期。
    CheckActiveMode(GIMBAL_GYRO_MODE, 90.0f, -30.0f);
    CheckActiveMode(GIMBAL_FREE_MODE, -45.0f, 12.0f);

    incoming_command = (Gimbal_Ctrl_Cmd_s){
        .yaw = 120.0f,
        .pitch = -50.0f,
        .gimbal_mode = GIMBAL_ZERO_FORCE};
    incoming_status = MESSAGE_OK;
    CheckStoppedMode();

    incoming_command = (Gimbal_Ctrl_Cmd_s){
        .yaw = 120.0f,
        .pitch = -50.0f,
        .gimbal_mode = (gimbal_mode_e)99};
    incoming_status = MESSAGE_OK;
    CheckStoppedMode();

    /* 读取失败时不得沿用上次有效的 GYRO 目标。 */
    incoming_command.gimbal_mode = GIMBAL_GYRO_MODE;
    incoming_status = MESSAGE_ERR_EXPIRED;
    CheckStoppedMode();

#if defined(ONE_BOARD)
    incoming_status = MESSAGE_OK;
    incoming_command = (Gimbal_Ctrl_Cmd_s){.yaw = 10.0f, .pitch = 5.0f,
                                           .gimbal_mode = GIMBAL_GYRO_MODE, .safety_generation = 42u};
    ResetActions();
    GimbalUpdateFeedback(); // 模拟这两个单板周期开始时的反馈刷新。
    GimbalTask();
    TEST_CHECK(observed_generation == 42u); // 电机收到的是命令的代际。
    reject_generation_reference = 1u; // 命令已读取但许可不再有效。
    ResetActions();
    GimbalUpdateFeedback(); // 许可变化不影响反馈来源的正常检查。
    GimbalTask();
    TEST_CHECK(FindAction(MOTOR_ACTION_STOP, 0u, OPEN_LOOP) != NULL);
    TEST_CHECK(FindAction(MOTOR_ACTION_STOP, 1u, OPEN_LOOP) != NULL);
    TEST_CHECK(publish_count == 7u); // 参考失败时也继续交付反馈。
#else
    TEST_CHECK(publish_count == 5u);
#endif
    TEST_CHECK(published_feedback.gimbal_imu_data.Roll == ins_snapshot.attitude.Roll);
    TEST_CHECK(published_feedback.gimbal_imu_data.Pitch == ins_snapshot.attitude.Pitch);
    TEST_CHECK(published_feedback.yaw_motor_single_round_angle == 42u);
    TEST_CHECK(published_source_ms == 1230u && published_max_age_ms == 9u); // 姿态在 1239 ms 到期。

    incoming_status = MESSAGE_ERR_EMPTY; // 后续只观察反馈，不请求运动。
    current_time_ms = 1239u; // 原样本在期限最后一毫秒仍可读。
    CheckStoppedMode();
    TEST_CHECK(published_source_ms == 1230u && published_max_age_ms == 9u); // 重发没有延长期限。
    const unsigned previous_count = publish_count;
    current_time_ms = 1240u;
    CheckStoppedMode();
    TEST_CHECK(publish_count == previous_count && invalidate_count == 1u); // 姿态过期立即撤销。
    ins_snapshot.timestamp_ms = current_time_ms;
    yaw_valid = 0u;
    CheckStoppedMode();
    TEST_CHECK(publish_count == previous_count && invalidate_count == 2u); // 编码器不可用也撤销。

    yaw_valid = 1u;
    current_time_ms = 1u; // 横跨毫秒计数回绕，编码器恰好 20 ms。
    yaw_source_ms = current_time_ms - DJI_FEEDBACK_MAX_AGE_MS;
    ins_snapshot.timestamp_ms = current_time_ms;
    CheckStoppedMode();
    TEST_CHECK(publish_count == previous_count + 1u);
    TEST_CHECK(published_source_ms == yaw_source_ms && published_max_age_ms == DJI_FEEDBACK_MAX_AGE_MS);
    ++current_time_ms;
    CheckStoppedMode();
    TEST_CHECK(publish_count == previous_count + 1u && invalidate_count == 3u); // 更新姿态也不能替过期编码器续期。
    yaw_source_ms = current_time_ms;
    ins_snapshot.valid = 0u;
    CheckStoppedMode();
    TEST_CHECK(publish_count == previous_count + 1u && invalidate_count == 4u); // 尚未超时的无效姿态仍立即撤销。

    ins_snapshot.sequence = 0u;
    Motor_Signal_Snapshot_s unchanged = {
        .value = 77.0f,
        .unit = MOTOR_UNIT_DEG,
        .reference = MOTOR_REFERENCE_ROTOR,
        .sequence = 88u};
    TEST_CHECK(motor_configs[0].controller_param_init_config.other_angle_feedback.read(
                   motor_configs[0].controller_param_init_config.other_angle_feedback.context,
                   &unchanged) == MOTOR_FEEDBACK_NOT_READY);
    TEST_CHECK(unchanged.value == 77.0f && unchanged.sequence == 88u);

    gimbal_configuration.gimbal_type = DUAL_GIMBAL; // 双云台构型仍未接入，不能登记任何电机。
    TEST_CHECK(GimbalInit() == 0u);
    TEST_CHECK(motor_init_count == 2u);

    return 0;
}
