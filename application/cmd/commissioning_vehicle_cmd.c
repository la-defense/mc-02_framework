/** @file commissioning_vehicle_cmd.c
 * @brief 统一底盘与云台的遥控、使能和期限检查；两份目标使用同一安全代际。
 */
#include "commissioning_vehicle_cmd.h"
#include "commissioning_vehicle_plan.h"
#include "daemon.h"
#include "ins_task.h"
#include "message_center.h"
#include "platform_irq.h"
#include "platform_sync.h"
#include "remote_control.h"
#include "remote_safety.h"
#include "robot_can_recovery_coordinator.h"
#include "robot_control_feedback_runtime.h"
#include "robot_def.h"
#include "robot_safety.h"
#include "std_cmd_remote.h"
#include "topics/robot_topics.h"
#include <math.h>
#include <string.h>
#define VEHICLE_RAD_TO_DEG 57.29577951308232f
#define VEHICLE_FUNCTIONS (ROBOT_CONTROL_CHASSIS | ROBOT_CONTROL_GIMBAL)

static MessagePublisher_t *chassis_pub, *gimbal_pub;
static MessageSubscriber_t *pose_sub;
static const RobotManualInputConfig_s *manual;
static const Gimbal_Config_s *gimbal;
static VehicleManualConfig_s planner_config;
static VehicleManualState_s planner;
static RemoteSafetyGestures_s gestures;
static uint32_t pose_max_age_ms;
static uint32_t source_generation;
static uint8_t source_seen, lease_published;

// 撤销两份目标，不能让部分成功的发布继续留在下游。
static void ClearTargets(uint8_t revoke_source)
{
    if (revoke_source && lease_published)
        (void)RobotSafetyPublishControlInputs(NULL); // 更新安全代际，让旧电机队列同时失效。
    if (revoke_source) lease_published = 0u;
    memset(&planner, 0, sizeof(planner));
    if (chassis_pub != NULL) (void)MessagePublisherInvalidate(chassis_pub);
    if (gimbal_pub != NULL) (void)MessagePublisherInvalidate(gimbal_pub);
}

uint8_t CommissioningVehicleCmdInit(const RobotManualInputConfig_s *input)
{
    if (manual != NULL || !RobotCommissioningChassisInputIsValid(input) || !RobotCommissioningGimbalConfigValid())
        return 0u;
    const Gimbal_Config_s *configuration = GimbalConfigFeed();
    if (configuration == NULL || configuration->directions_confirmed == 0u ||
        (configuration->pitch_sign != 1 && configuration->pitch_sign != -1) ||
        (configuration->yaw_sign != 1 && configuration->yaw_sign != -1)) return 0u;
    VehicleManualConfig_s config = {
        .gimbal = *RobotCommissioningGimbalConfig(),
        .pitch_min_deg = configuration->gimbal_offset.pitch_min_angle,
        .pitch_max_deg = configuration->gimbal_offset.pitch_max_angle,
        .big_center_deg = configuration->gimbal_offset.yaw_offset,
        .big_sign = configuration->big_yaw_sign,
        .linear_accel_m_s2 = input->commissioning_linear_accel_m_s2,
        .angular_accel_rad_s2 = 3.0f, // 跟随起停提高至3rad/s²；最终轮速仍受90W与转速上限约束。
        .follow_kp = 5.0f, // 加快小偏角时的底盘跟随。
        .follow_max_dps = 90.0f, // 使用现有底盘90度每秒上限。
        .follow_deadband_deg = 3.0f, // 大于整数角反馈的跳动，正前方附近不来回追。
        .yaw_slow_deg = 40.0f, // 偏角变大时逐渐减小继续向外瞄准的速度。
        .yaw_stop_deg = 70.0f, // 底盘未跟上时暂停继续向外积累世界目标。
    };
    if (input->max_dt_ms < config.gimbal.max_dt_ms) config.gimbal.max_dt_ms = input->max_dt_ms;
    if (!VehicleManualConfigValid(&config)) return 0u;
    MessageTopicDescriptor_t descriptor;
    if (MessageTopicGetDescriptor(ROBOT_TOPIC_GIMBAL_FEEDBACK, &descriptor) != MESSAGE_OK ||
        descriptor.source_clock != MESSAGE_CLOCK_LOCAL || descriptor.max_age_ms == 0u) return 0u;
    MessagePublisher_t *cp = MessagePublisherRegister(ROBOT_TOPIC_CHASSIS_COMMAND, ROBOT_TOPIC_ENDPOINT_COMMAND);
    MessagePublisher_t *gp = MessagePublisherRegister(ROBOT_TOPIC_GIMBAL_COMMAND, ROBOT_TOPIC_ENDPOINT_COMMAND);
    MessageSubscriber_t *ps = MessageSubscriberRegister(ROBOT_TOPIC_GIMBAL_FEEDBACK, ROBOT_TOPIC_ENDPOINT_COMMAND);
    if (cp == NULL || gp == NULL || ps == NULL) return 0u;
    chassis_pub = cp;
    gimbal_pub = gp;
    pose_sub = ps;
    manual = input;
    gimbal = configuration;
    planner_config = config;
    pose_max_age_ms = descriptor.max_age_ms;
    RemoteSafetyGesturesInit(&gestures);
    return 1u;
}

void RobotStopCommissioningVehicleCommand(void)
{
    const PlatformIrqState_t saved = PlatformIrqSaveAndDisable();
    RobotSafetyRequestDisable(); // 保护性停止直接撤销使能，不经过人工加速度平滑。
    ClearTargets(1u);
    PlatformIrqRestore(saved);
}

// 方向与遥控共同决定目标有效期；重复计算不延长任何一方原始期限。
static uint8_t CommonLease(const StdCmdManualIntent_t *intent, const MessageFreshness_t *pose,
    uint32_t now, uint32_t *source, uint32_t *max_age)
{
    const uint32_t radio_age = now - intent->source_time_ms;
    const uint32_t pose_age = now - pose->source_time_ms;
    const uint32_t pose_limit = pose->source_max_age_ms != 0u ? pose->source_max_age_ms : pose_max_age_ms;
    const uint32_t publication_age = now - pose->published_time_ms;
    if (radio_age > intent->max_age_ms || pose_age > pose_limit || publication_age > pose_max_age_ms) return 0u;
    uint32_t remaining = intent->max_age_ms - radio_age;
    const uint32_t pose_remaining = pose_limit - pose_age;
    if (pose_remaining < remaining) remaining = pose_remaining;
    const uint32_t publication_remaining = pose_max_age_ms - publication_age;
    if (publication_remaining < remaining) remaining = publication_remaining;
    const uint32_t oldest_age = radio_age >= pose_age ? radio_age : pose_age;
    *source = radio_age >= pose_age ? intent->source_time_ms : pose->source_time_ms;
    *max_age = oldest_age + remaining; // 从较早来源起算，截止时间仍是两者中较早的一个。
    return *max_age != 0u;
}

void CommissioningVehicleCmdTask(void)
{
    if (manual == NULL) return;
    (void)DaemonProcessTaskEvents(DAEMON_CONSUMER_ROBOT_TASK, DAEMON_EVENT_MAX_DEPTH, NULL);
    RemoteControlSnapshot_s remote = {0};
    RemoteControlGetSnapshot(&remote);
    const uint32_t now = PlatformTimeNowMs();
    const uint8_t radio_fresh = remote.remote_online && remote.radio_sequence != 0u &&
        (uint32_t)(now - remote.radio_source_time_ms) <= REMOTE_RADIO_LEASE_MS;
    RobotSafetySetRcOnline(radio_fresh);
    RemoteSafetyGesturesUpdate(&gestures, &remote.input, radio_fresh, now, 1u, remote.gesture_switch_generation);
    const uint8_t switched = source_seen && remote.source_selection_generation != source_generation;
    source_generation = remote.source_selection_generation;
    source_seen = 1u;
    StdCmdManualIntent_t intent;
    INS_Control_Snapshot_s ins = {0};
    Gimbal_Upload_Data_s feedback = {0};
    MessageFreshness_t pose = {0};
    const uint8_t pose_ok = MessageReadSnapshot(pose_sub, &feedback, sizeof(feedback), now, &pose) == MESSAGE_OK;
    (void)RobotControlFeedbackPoll(&pose); // 轮组及云台反馈由统一采集者按实际来源检查。
    if (!radio_fresh || switched || StdCmdAdaptRemote(manual->map, &remote, now, &intent) != STD_CMD_OK ||
        intent.source != STD_CMD_REMOTE || intent.frame != STD_CMD_FRAME_CHASSIS ||
        !pose_ok || !INSGetControlSnapshot(&ins) || !ins.valid || ins.sequence == 0u ||
        (uint32_t)(now - ins.timestamp_ms) > pose_max_age_ms)
    {
        ClearTargets(1u);
        RobotSafetyUpdate();
        remote.remote_online = 0u;
        (void)RobotCanRecoveryPoll(&remote, 1u, NULL);
        return;
    }
    const RobotSafetyControlInputs_t inputs = {.mode = ROBOT_CONTROL_MANUAL,
        .manual = {intent.source_time_ms, intent.max_age_ms, 1u}};
    if (!RobotSafetyPublishControlInputs(&inputs))
    {
        ClearTargets(1u); // 新来源发布失败时也撤销此前已发布的来源。
        RobotSafetyUpdate();
        return;
    }
    lease_published = 1u;
    RobotSafetyUpdate();
    if (RobotCanRecoveryPoll(&remote, 1u, NULL))
    {
        ClearTargets(1u);
        RobotSafetyUpdate();
        return;
    }
    RobotSafetySnapshot_t safety;
    RobotControlPermits_t permits;
    uint8_t active = 0u;
    if (!lease_published || !RobotSafetyGetSnapshot(&safety) ||
        !RobotSafetyGetOutputPermitsForGeneration(now, safety.control_generation, &permits, &active) ||
        !active || permits.functions != VEHICLE_FUNCTIONS || permits.fire_allowed ||
        permits.chassis_source != ROBOT_CONTROL_SOURCE_MANUAL || permits.gimbal_source != ROBOT_CONTROL_SOURCE_MANUAL)
    {
        ClearTargets(0u); // 任一功能未许可时，两组命令都不交付。
        return;
    }
    VehicleManualState_s pending = planner; // 发布全部成功后才保留本轮积分状态。
    VehicleManualOutput_s target;
    const VehicleManualInput_s input = {
        .vx_m_s = intent.axis[STD_CMD_VX], .vy_m_s = intent.axis[STD_CMD_VY],
        .yaw_stick = -remote.input.rc.rocker_l_, .pitch_stick = remote.input.rc.rocker_l1,
        .yaw_deg = gimbal->yaw_sign * ins.yaw_total_rad * VEHICLE_RAD_TO_DEG,
        .pitch_deg = gimbal->pitch_sign * ins.pitch_rad * VEHICLE_RAD_TO_DEG,
        .big_raw_deg = (float)feedback.yaw_motor_single_round_angle,
        .now_ms = now, .generation = safety.control_generation,
        .hold_pitch_at_center = (uint8_t)!feedback.startup_complete};
    if (!VehicleManualPlanStep(&pending, &planner_config, &input, &target))
    {
        ClearTargets(1u);
        RobotSafetyUpdate();
        return;
    }
    const PlatformIrqState_t saved = PlatformIrqSaveAndDisable();
    const uint32_t publish_ms = PlatformTimeNowMs(); // 最终复查与成对发布期间不处理新的接收帧。
    uint32_t source = 0u, max_age = 0u;
    uint8_t allowed = RemoteControlRecoveryStillValid(&remote, publish_ms) &&
        MessageSnapshotSourceIsCurrent(ROBOT_TOPIC_GIMBAL_FEEDBACK, pose.sequence, publish_ms) &&
        CommonLease(&intent, &pose, publish_ms, &source, &max_age) &&
        RobotSafetyGetOutputPermitsForGeneration(publish_ms, safety.control_generation, &permits, &active) &&
        active && permits.functions == VEHICLE_FUNCTIONS && !permits.fire_allowed &&
        permits.chassis_source == ROBOT_CONTROL_SOURCE_MANUAL && permits.gimbal_source == ROBOT_CONTROL_SOURCE_MANUAL;
    if (allowed)
    {
        const Chassis_Ctrl_Cmd_s chassis = {.vx = target.vx_m_s * 1000.0f, .vy = -target.vy_m_s * 1000.0f,
            .wz = target.wz_rad_s * VEHICLE_RAD_TO_DEG, .chassis_mode = CHASSIS_NO_FOLLOW,
            .safety_generation = safety.control_generation}; // 跟随转速已算好，本体平移不再重复转坐标。
        const Gimbal_Ctrl_Cmd_s aim = {.yaw = target.yaw_deg, .pitch = gimbal->pitch_sign * target.pitch_deg,
            .gimbal_mode = GIMBAL_GYRO_MODE, .safety_generation = safety.control_generation};
        allowed = MessagePublishAtBounded(chassis_pub, &chassis, source, source, publish_ms,
                    MESSAGE_CLOCK_LOCAL, max_age) == MESSAGE_OK &&
            MessagePublishAtBounded(gimbal_pub, &aim, source, source, publish_ms,
                    MESSAGE_CLOCK_LOCAL, max_age) == MESSAGE_OK;
    }
    if (allowed) planner = pending;
    else ClearTargets(1u); // 任一发布失败立即撤销两者，不能交付一半动作。
    PlatformIrqRestore(saved);
    if (!allowed) RobotSafetyUpdate();
}
