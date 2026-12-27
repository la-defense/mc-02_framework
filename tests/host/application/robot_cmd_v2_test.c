/** @file robot_cmd_v2_test.c
 * @brief 验证V2瞄准和导航的独立期限、运行许可及撤销行为。
 * @note 使用生产RobotCMD和消息中心；外部输入由本地主机替身提供。
 */
#include "../test_check.h"
#include "main.h"
#include "robot_messages.h"
#include "robot_cmd.h"
#include "robot_safety.h"
#include "remote_control.h"
#include "message_center.h"
#include "topics/robot_topics.h"
#include "vision_protocol_v2.h"
#include "referee_snapshot.h"
#include "rm_referee.h"

#include <math.h>
#include <string.h>

UART_HandleTypeDef huart5, huart9;
CAN_HandleTypeDef hcan1;

static RC_ctrl_t remote_input;
static uint32_t test_tick = 100u;
static uint8_t remote_online = 1u;
static uint8_t pc_valid = 1u;
static uint8_t vision_online = 1u;
static uint32_t vision_send_elapsed_ms; // 模拟选好命令后、发布前经过的时间。
static Vision_Recv_s unused_wire_frame;
static RefereeChassisPower_t referee_power;
static uint8_t referee_fixed_source_times; // 单独注入上限与缓冲的来源时刻。
static uint8_t referee_recover_during_send; // 注入目标选定后出现的新恢复记录。

uint32_t HAL_GetTick(void) { return test_tick; }
const RC_ctrl_t *RemoteControlInit(PlatformUartPort_t port) { (void)port; return &remote_input; }
void RemoteControlGetSnapshot(RemoteControlSnapshot_s *snapshot)
{
    snapshot->input = remote_input;
    snapshot->remote_online = remote_online;
    snapshot->pc_valid = pc_valid;
    snapshot->radio_source_time_ms = test_tick; // 替身模拟本轮收到新的无线输入。
    snapshot->pc_source_time_ms = test_tick; // 自主档需要的 PC 状态也保持有效。
}
RemoteMouseStatus_t RemoteControlConsumeMouse(uint32_t through, RemoteMouseBatch_t *batch)
{
    (void)through; // 本场景不模拟鼠标位移。
    if (batch == NULL) return REMOTE_MOUSE_BAD_ARGUMENT;
    memset(batch, 0, sizeof(*batch));
    return REMOTE_MOUSE_EMPTY;
}
Vision_Recv_s *VisionInit(PlatformUartPort_t handle) { (void)handle; return &unused_wire_frame; }
void VisionSend(void)
{
    test_tick += vision_send_elapsed_ms; // 模拟其它处理经过的时间。
    if (referee_recover_during_send)
    {
        referee_power.recovery_recorded = 1u; // 模拟裁判接收任务先撤权、后恢复。
        referee_power.recovered_ms = test_tick; // 待发布的导航已经在此之前接收。
        ++referee_power.buffered_generation; // 恢复后的区间和旧区间不同。
    }
}
void VisionGetStatus(Vision_Status_t *status)
{
    memset(status, 0, sizeof(*status));
    status->online = vision_online;
    status->has_valid_frame = vision_online;
    status->last_rx_ms = test_tick;
}
void VisionGetSnapshot(Vision_Recv_s *frame, Vision_Status_t *status)
{
    if (frame != NULL) *frame = unused_wire_frame;
    if (status != NULL) VisionGetStatus(status);
}
RefereeStatus_t RefereeGetChassisPower(RefereeChassisPower_t *output)
{
    if (output == NULL) return REFEREE_ERROR_ARGUMENT;
    *output = referee_power; // 其余场景默认两类裁判帧每轮更新。
    if (!referee_fixed_source_times)
    {
        output->limit.source_rx_ms = test_tick;
        output->buffer.source_rx_ms = test_tick;
    }
    return REFEREE_OK;
}

static int PublishVision(MessagePublisher_t *publisher, const void *message,
                         uint32_t source_time_ms, MessageClockDomain_t clock)
{
    return MessagePublishAt(publisher, message, source_time_ms, test_tick, test_tick, clock) == MESSAGE_OK ? 0 : 1;
}

static void PrepareReferee(void)
{
    referee_power = (RefereeChassisPower_t){
        .limit = {REFEREE_DATA_FRESH, 0u, 300u}, // 普通功率上限的测试期限。
        .buffer = {REFEREE_DATA_FRESH, 0u, 300u}, // 缓冲能量的测试期限。
        .limit_w = 80u, // 只给主机测试使用的非零上限。
        .buffer_energy_j = 40u, // 保留焦耳单位。
        .chassis_power_enabled = 1u, // 初始测试允许供电。
        .buffered_generation = 1u, // 首条合成导航依赖的裁判区间。
    };
}

int main(void)
{
    remote_input.rc.switch_left = RC_SW_UP;
    RobotSafetyInit();
    RobotSafetySetRcOnline(1u);
    RobotSafetySetImuValid(1u);
    RobotSafetySetCalibValid(1u);
    RobotSafetyRequestEnable();
    RobotSafetyUpdate();
    TEST_CHECK(RobotSafetyIsReady());
    TEST_CHECK(RobotCMDInit());

    MessagePublisher_t *feedback = MessagePublisherRegister(ROBOT_TOPIC_GIMBAL_FEEDBACK,
        ROBOT_TOPIC_ENDPOINT_GIMBAL);
    MessagePublisher_t *aim_publisher = MessagePublisherRegister(ROBOT_TOPIC_VISION_AIM,
        ROBOT_TOPIC_ENDPOINT_VISION);
    MessagePublisher_t *nav_publisher = MessagePublisherRegister(ROBOT_TOPIC_VISION_NAVIGATION,
        ROBOT_TOPIC_ENDPOINT_VISION);
    MessageSubscriber_t *chassis_subscriber = MessageSubscriberRegister(ROBOT_TOPIC_CHASSIS_COMMAND,
        ROBOT_TOPIC_ENDPOINT_CHASSIS);
    MessageSubscriber_t *gimbal_subscriber = MessageSubscriberRegister(ROBOT_TOPIC_GIMBAL_COMMAND,
        ROBOT_TOPIC_ENDPOINT_GIMBAL);
    MessageSubscriber_t *shoot_subscriber = MessageSubscriberRegister(ROBOT_TOPIC_SHOOT_COMMAND,
        ROBOT_TOPIC_ENDPOINT_SHOOT);
    TEST_CHECK(feedback != NULL && aim_publisher != NULL && nav_publisher != NULL &&
        chassis_subscriber != NULL && gimbal_subscriber != NULL && shoot_subscriber != NULL);

    Gimbal_Upload_Data_s pose = {.yaw_motor_single_round_angle = 90u}; // 云台偏转时，导航速度仍沿底盘本体坐标。
    pose.gimbal_imu_data.YawTotalAngle = 10.0f;
    pose.gimbal_imu_data.Pitch = 2.0f;
    TEST_CHECK(MessagePublishNow(feedback, &pose) == MESSAGE_OK);
    PrepareReferee();

    VisionV2AimCommand_t aim = {
        .mode = 1u, .yaw_rad = 0.1f, .yaw_rate_rad_s = 0.2f,
        .yaw_accel_rad_s2 = 0.3f, .pitch_rad = 0.05f,
        .pitch_rate_rad_s = -0.1f, .pitch_accel_rad_s2 = -0.2f,
    };
    VisionV2NavigationCommand_t navigation = {
        .valid_flags = VISION_V2_NAV_TRANSLATION_VALID | VISION_V2_NAV_YAW_RATE_VALID,
        .vx_m_s = 0.5f, .vy_m_s = -0.25f, .yaw_rate_rad_s = 0.1f,
    };
    TEST_CHECK(PublishVision(aim_publisher, &aim, 77u, MESSAGE_CLOCK_REMOTE_RAW) == 0);
    TEST_CHECK(PublishVision(nav_publisher, &navigation, 77u, MESSAGE_CLOCK_REMOTE_RAW) == 0);
    RobotCMDTask();

    Chassis_Ctrl_Cmd_s chassis;
    Gimbal_Ctrl_Cmd_s gimbal;
    Shoot_Ctrl_Cmd_s shoot;
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis),
        test_tick, NULL) == MESSAGE_OK);
    TEST_CHECK(chassis.chassis_mode == CHASSIS_NO_FOLLOW && chassis.vx == 500.0f &&
        chassis.vy == 250.0f && chassis.offset_angle == 0.0f && fabsf(chassis.wz - 5.72957795f) < 0.0001f); // 本体向右 0.25 m/s 转为旧消息正 250 mm/s。
    TEST_CHECK(MessageReadSnapshot(gimbal_subscriber, &gimbal, sizeof(gimbal),
        test_tick, NULL) == MESSAGE_OK);
    TEST_CHECK(gimbal.gimbal_mode == GIMBAL_GYRO_MODE &&
        fabsf(gimbal.yaw - 5.72957795f) < 0.0001f &&
        fabsf(gimbal.yaw_vel - 11.4591559f) < 0.0001f);
    TEST_CHECK(MessageReadSnapshot(shoot_subscriber, &shoot, sizeof(shoot),
        test_tick, NULL) == MESSAGE_OK);
    TEST_CHECK(shoot.shoot_mode == SHOOT_OFF && shoot.friction_mode == FRICTION_OFF &&
        shoot.load_mode == LOAD_STOP);

    // 源年龄恰好到期边界时仍可使用，下一毫秒才失效。
    test_tick += VISION_V2_AIM_MAX_AGE_MS;
    TEST_CHECK(MessagePublishNow(feedback, &pose) == MESSAGE_OK);
    TEST_CHECK(PublishVision(nav_publisher, &navigation, 78u, MESSAGE_CLOCK_REMOTE_RAW) == 0);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(gimbal_subscriber, &gimbal, sizeof(gimbal),
        test_tick, NULL) == MESSAGE_OK && gimbal.yaw_vel != 0.0f);

    // 新导航不能延长旧瞄准；瞄准过期后云台保持当前姿态，导航仍可独立使用。
    test_tick += 1u;
    pose.gimbal_imu_data.YawTotalAngle = 12.0f;
    const uint32_t pose_source_ms = test_tick - 2u; // 本轮收到的姿态来自两毫秒前。
    TEST_CHECK(MessagePublishAtBounded(feedback, &pose, pose_source_ms, pose_source_ms,
        test_tick, MESSAGE_CLOCK_LOCAL, 5u) == MESSAGE_OK);
    TEST_CHECK(PublishVision(nav_publisher, &navigation, 79u, MESSAGE_CLOCK_REMOTE_RAW) == 0);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis),
        test_tick, NULL) == MESSAGE_OK && chassis.vx == 500.0f);
    TEST_CHECK(MessageReadSnapshot(gimbal_subscriber, &gimbal, sizeof(gimbal),
        test_tick, NULL) == MESSAGE_OK && gimbal.yaw == 12.0f &&
        gimbal.yaw_vel == 0.0f && gimbal.pitch_vel == 0.0f);
    TEST_CHECK(MessageReadSnapshot(shoot_subscriber, &shoot, sizeof(shoot),
        test_tick, NULL) == MESSAGE_OK && shoot.shoot_mode == SHOOT_OFF);
    MessageFreshness_t hold_time = {0};
    TEST_CHECK(MessageReadSnapshot(gimbal_subscriber, &gimbal, sizeof(gimbal),
        pose_source_ms + 5u, &hold_time) == MESSAGE_OK); // 原期限的最后一毫秒仍可使用。
    TEST_CHECK(hold_time.source_time_ms == pose_source_ms && hold_time.source_max_age_ms == 5u);
    TEST_CHECK(MessageReadSnapshot(gimbal_subscriber, &gimbal, sizeof(gimbal),
        pose_source_ms + 6u, NULL) == MESSAGE_ERR_EXPIRED); // 命令发布不再延长这份反馈。

    // 导航年龄恰好达到100ms时仍有效；再过1ms，旧目标必须清零。
    const uint32_t navigation_received_ms = test_tick; // 后续发布不能改写该来源时间。
    test_tick += VISION_V2_NAV_MAX_AGE_MS;
    TEST_CHECK(MessagePublishNow(feedback, &pose) == MESSAGE_OK);
    RobotCMDTask();
    MessageFreshness_t navigation_command_time = {0};
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis),
        test_tick, &navigation_command_time) == MESSAGE_OK && chassis.vx == 500.0f);
    TEST_CHECK(navigation_command_time.source_time_ms == navigation_received_ms &&
               navigation_command_time.published_time_ms == test_tick &&
               navigation_command_time.source_max_age_ms == VISION_V2_NAV_MAX_AGE_MS); // 原接收时间与本轮发布时间分别保留。
    test_tick += 1u;
    TEST_CHECK(MessagePublishNow(feedback, &pose) == MESSAGE_OK);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis),
        test_tick, NULL) == MESSAGE_OK && chassis.chassis_mode == CHASSIS_ZERO_FORCE &&
        chassis.vx == 0.0f && chassis.vy == 0.0f && chassis.wz == 0.0f);

    test_tick += 1u;
    navigation.vx_m_s = 0.25f;
    TEST_CHECK(PublishVision(nav_publisher, &navigation, 79u, MESSAGE_CLOCK_REMOTE_RAW) == 0);
    referee_power.buffer.state = REFEREE_DATA_EXPIRED;
    TEST_CHECK(MessagePublishNow(feedback, &pose) == MESSAGE_OK);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis),
        test_tick, NULL) == MESSAGE_OK && chassis.chassis_mode == CHASSIS_ZERO_FORCE &&
        chassis.vx == 0.0f && chassis.vy == 0.0f && chassis.wz == 0.0f);

    /* 遥控器未选择自主档、PC未就绪或USB链路离线时都不得沿用导航移动。 */
    referee_power.limit.state = REFEREE_DATA_FRESH;
    referee_power.buffer.state = REFEREE_DATA_FRESH;
    test_tick += 1u;
    remote_input.rc.switch_left = RC_SW_UP;
    pc_valid = 1u;
    vision_online = 1u;
    TEST_CHECK(PublishVision(nav_publisher, &navigation, 80u, MESSAGE_CLOCK_REMOTE_RAW) == 0);
    TEST_CHECK(MessagePublishNow(feedback, &pose) == MESSAGE_OK);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis),
        test_tick, NULL) == MESSAGE_OK && chassis.chassis_mode == CHASSIS_NO_FOLLOW &&
        chassis.vx == 250.0f);

    test_tick += 1u;
    remote_input.rc.switch_left = RC_SW_MID;
    TEST_CHECK(PublishVision(nav_publisher, &navigation, 81u, MESSAGE_CLOCK_REMOTE_RAW) == 0);
    TEST_CHECK(MessagePublishNow(feedback, &pose) == MESSAGE_OK);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis),
        test_tick, NULL) == MESSAGE_OK && chassis.chassis_mode == CHASSIS_ZERO_FORCE &&
        chassis.vx == 0.0f && chassis.vy == 0.0f && chassis.wz == 0.0f);

    remote_input.rc.switch_left = RC_SW_UP;
    pc_valid = 0u;
    test_tick += 1u;
    TEST_CHECK(PublishVision(nav_publisher, &navigation, 82u, MESSAGE_CLOCK_REMOTE_RAW) == 0);
    TEST_CHECK(MessagePublishNow(feedback, &pose) == MESSAGE_OK);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis),
        test_tick, NULL) == MESSAGE_OK && chassis.chassis_mode == CHASSIS_ZERO_FORCE &&
        chassis.vx == 0.0f && chassis.vy == 0.0f && chassis.wz == 0.0f);

    pc_valid = 1u;
    vision_online = 0u;
    test_tick += 1u;
    TEST_CHECK(PublishVision(nav_publisher, &navigation, 83u, MESSAGE_CLOCK_REMOTE_RAW) == 0);
    TEST_CHECK(MessagePublishNow(feedback, &pose) == MESSAGE_OK);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis),
        test_tick, NULL) == MESSAGE_OK && chassis.chassis_mode == CHASSIS_ZERO_FORCE &&
        chassis.vx == 0.0f && chassis.vy == 0.0f && chassis.wz == 0.0f);

    // USB恢复后旧命令仍须过期；首份新导航在许可齐备时即可恢复移动。
    test_tick += VISION_V2_NAV_MAX_AGE_MS + 1u;
    TEST_CHECK(MessagePublishNow(feedback, &pose) == MESSAGE_OK);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis),
        test_tick, NULL) == MESSAGE_OK && chassis.chassis_mode == CHASSIS_ZERO_FORCE &&
        chassis.vx == 0.0f && chassis.vy == 0.0f && chassis.wz == 0.0f);

    vision_online = 1u;
    TEST_CHECK(MessagePublishNow(feedback, &pose) == MESSAGE_OK);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis),
        test_tick, NULL) == MESSAGE_OK && chassis.chassis_mode == CHASSIS_ZERO_FORCE &&
        chassis.vx == 0.0f);

    navigation.vx_m_s = 0.4f;
    test_tick += 1u;
    TEST_CHECK(PublishVision(nav_publisher, &navigation, 83u, MESSAGE_CLOCK_REMOTE_RAW) == 0);
    TEST_CHECK(MessagePublishNow(feedback, &pose) == MESSAGE_OK);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis),
        test_tick, NULL) == MESSAGE_OK && chassis.chassis_mode == CHASSIS_NO_FOLLOW &&
        chassis.vx == 400.0f);
    TEST_CHECK(MessageReadSnapshot(gimbal_subscriber, &gimbal, sizeof(gimbal),
        test_tick, NULL) == MESSAGE_OK && gimbal.yaw == 12.0f && gimbal.yaw_vel == 0.0f);
    TEST_CHECK(MessageReadSnapshot(shoot_subscriber, &shoot, sizeof(shoot),
        test_tick, NULL) == MESSAGE_OK && shoot.shoot_mode == SHOOT_OFF);

    // 首份新瞄准只恢复瞄准；再次刷新瞄准也不能续期导航。
    aim.yaw_rad = 0.2f;
    test_tick += 1u;
    TEST_CHECK(PublishVision(aim_publisher, &aim, 84u, MESSAGE_CLOCK_REMOTE_RAW) == 0);
    TEST_CHECK(MessagePublishNow(feedback, &pose) == MESSAGE_OK);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(gimbal_subscriber, &gimbal, sizeof(gimbal),
        test_tick, NULL) == MESSAGE_OK && fabsf(gimbal.yaw - 11.4591559f) < 0.0001f);
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis),
        test_tick, NULL) == MESSAGE_OK && chassis.vx == 400.0f);

    test_tick += VISION_V2_NAV_MAX_AGE_MS + 1u;
    TEST_CHECK(PublishVision(aim_publisher, &aim, 85u, MESSAGE_CLOCK_REMOTE_RAW) == 0);
    TEST_CHECK(MessagePublishNow(feedback, &pose) == MESSAGE_OK);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis),
        test_tick, NULL) == MESSAGE_OK && chassis.chassis_mode == CHASSIS_ZERO_FORCE &&
        chassis.vx == 0.0f);
    TEST_CHECK(MessageReadSnapshot(gimbal_subscriber, &gimbal, sizeof(gimbal),
        test_tick, NULL) == MESSAGE_OK && fabsf(gimbal.yaw - 11.4591559f) < 0.0001f);
    TEST_CHECK(MessageReadSnapshot(shoot_subscriber, &shoot, sizeof(shoot),
        test_tick, NULL) == MESSAGE_OK && shoot.shoot_mode == SHOOT_OFF);

    test_tick += 1u;
    referee_fixed_source_times = 1u; // 不用替身查询时间代替原裁判接收时间。
    referee_power.limit.source_rx_ms = test_tick - 295u; // 上限剩余 5 ms。
    referee_power.buffer.source_rx_ms = test_tick;
    TEST_CHECK(PublishVision(nav_publisher, &navigation, 86u, MESSAGE_CLOCK_REMOTE_RAW) == 0);
    TEST_CHECK(MessagePublishNow(feedback, &pose) == MESSAGE_OK);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis), test_tick,
        &navigation_command_time) == MESSAGE_OK && chassis.chassis_mode == CHASSIS_NO_FOLLOW);
    TEST_CHECK(chassis.local_power_generation == referee_power.buffered_generation &&
        chassis.local_direction_sequence == 0u); // 本地轮组收到发布时复核的裁判来源。
    TEST_CHECK(navigation_command_time.source_time_ms == referee_power.limit.source_rx_ms &&
        navigation_command_time.source_max_age_ms == 300u); // 保留真正先到期的 0x0201 时间。
    vision_send_elapsed_ms = 6u; // 导航在选择时有效，发布前裁判数据到期。
    RobotCMDTask();
    vision_send_elapsed_ms = 0u;
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis), test_tick, NULL) == MESSAGE_ERR_EMPTY);

    referee_fixed_source_times = 0u;
    referee_power.limit_w = 0u; // 新帧仍可能明确给出零上限。
    TEST_CHECK(MessagePublishNow(feedback, &pose) == MESSAGE_OK);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis), test_tick, NULL) == MESSAGE_OK &&
        chassis.chassis_mode == CHASSIS_ZERO_FORCE);
    referee_power.limit_w = 80u;
    referee_power.chassis_power_enabled = 0u; // 非零上限也不能代替供电许可。
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis), test_tick, NULL) == MESSAGE_OK &&
        chassis.chassis_mode == CHASSIS_ZERO_FORCE);
    referee_power.chassis_power_enabled = 1u;

    const uint32_t previous_power_generation = referee_power.buffered_generation; // 保存降为 0 J 前的模拟状态。
    referee_power.buffer_energy_j = 0u; // 0x0202 依旧新鲜，裁判接口撤销缓冲区间。
    referee_power.buffered_generation = 0u;
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis), test_tick, NULL) == MESSAGE_OK &&
        chassis.chassis_mode == CHASSIS_ZERO_FORCE && chassis.vx == 0.0f && chassis.local_power_generation == 0u);
    referee_power.buffer_energy_j = 40u;
    referee_power.buffered_generation = previous_power_generation + 1u; // 模拟能量恢复后发布新区间。

    referee_power.recovery_recorded = 0u; // 单独注入普通供电的恢复记录，不能只检查两组共同恢复时间。
    referee_power.limit_recovery_recorded = 1u;
    referee_power.limit_recovered_ms = test_tick;
    TEST_CHECK(PublishVision(nav_publisher, &navigation, 90u, MESSAGE_CLOCK_REMOTE_RAW) == 0);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis), test_tick, NULL) == MESSAGE_OK &&
        chassis.chassis_mode == CHASSIS_ZERO_FORCE); // 同毫秒的导航不能跨过普通供电恢复。
    ++test_tick;
    TEST_CHECK(PublishVision(nav_publisher, &navigation, 91u, MESSAGE_CLOCK_REMOTE_RAW) == 0);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis), test_tick, NULL) == MESSAGE_OK &&
        chassis.chassis_mode == CHASSIS_NO_FOLLOW); // 恢复之后收到的新导航正常通过。

    test_tick += 1u;
    TEST_CHECK(PublishVision(nav_publisher, &navigation, 87u, MESSAGE_CLOCK_REMOTE_RAW) == 0);
    TEST_CHECK(MessagePublishNow(feedback, &pose) == MESSAGE_OK);
    referee_recover_during_send = 1u; // 选定时裁判有效，发布前完成一次短暂撤权和恢复。
    vision_send_elapsed_ms = 2u;
    RobotCMDTask();
    referee_recover_during_send = 0u;
    vision_send_elapsed_ms = 0u;
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis), test_tick, NULL) == MESSAGE_ERR_EMPTY);
    RobotCMDTask(); // 后续读取同一命令仍不得接管。
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis), test_tick, NULL) == MESSAGE_OK &&
        chassis.chassis_mode == CHASSIS_ZERO_FORCE);
    TEST_CHECK(PublishVision(nav_publisher, &navigation, 88u, MESSAGE_CLOCK_REMOTE_RAW) == 0); // 恢复同毫秒还有先后歧义。
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis), test_tick, NULL) == MESSAGE_OK &&
        chassis.chassis_mode == CHASSIS_ZERO_FORCE);
    test_tick += 1u;
    TEST_CHECK(PublishVision(nav_publisher, &navigation, 89u, MESSAGE_CLOCK_REMOTE_RAW) == 0);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis), test_tick, NULL) == MESSAGE_OK &&
        chassis.chassis_mode == CHASSIS_NO_FOLLOW); // 恢复之后接收的新导航可重新通过原有许可。

    vision_online = 0u; // 没有视觉目标，本轮只可能生成本地保持命令。
    test_tick += 1u;
    TEST_CHECK(MessagePublishAtBounded(feedback, &pose, test_tick, test_tick,
        test_tick, MESSAGE_CLOCK_LOCAL, 5u) == MESSAGE_OK);
    vision_send_elapsed_ms = 6u;
    RobotCMDTask();
    vision_send_elapsed_ms = 0u;
    TEST_CHECK(MessageReadSnapshot(gimbal_subscriber, &gimbal, sizeof(gimbal),
        test_tick, NULL) == MESSAGE_ERR_EMPTY); // 计算后发布前过期，连上次目标也须撤销。

    vision_online = 1u;
    remote_online = 0u;
    test_tick += 1u;
    TEST_CHECK(PublishVision(nav_publisher, &navigation, 84u, MESSAGE_CLOCK_REMOTE_RAW) == 0);
    TEST_CHECK(MessagePublishNow(feedback, &pose) == MESSAGE_OK);
    RobotCMDTask();
    TEST_CHECK(MessageReadSnapshot(chassis_subscriber, &chassis, sizeof(chassis),
        test_tick, NULL) == MESSAGE_OK && chassis.chassis_mode == CHASSIS_ZERO_FORCE &&
        chassis.vx == 0.0f && chassis.vy == 0.0f && chassis.wz == 0.0f);

    puts("PASS: V2 aim/navigation expire independently, require current permits, and never request firing");
    return 0;
}
