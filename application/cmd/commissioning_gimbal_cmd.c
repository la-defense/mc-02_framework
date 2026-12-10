/** @file commissioning_gimbal_cmd.c
 * @brief 左摇杆水平积分总瞄准角、竖直积分 pitch 物理角，经安全许可后发布云台命令。
 */
#include "commissioning_gimbal_cmd.h"

#include "commissioning_gimbal_config.h"
#include "config.h"
#include "gimbal_pitch.h"
#include "general_def.h"
#include "ins_task.h"
#include "message_center.h"
#include "platform_sync.h"
#include "remote_control.h"
#include "remote_safety.h"
#include "robot_def.h"
#include "robot_control_feedback_runtime.h"
#include "robot_safety.h"
#include "topics/robot_topics.h"

#include <math.h>
#include <string.h>

static MessagePublisher_t *gimbal_cmd_pub;
static MessageSubscriber_t *gimbal_feedback_sub;
static RemoteSafetyGestures_s gestures;
static const RobotManualInputConfig_s *manual_input;
static const Gimbal_Config_s *gimbal_parameters;
static Gimbal_Ctrl_Cmd_s last_command;
static uint32_t last_generation;
static uint8_t last_command_valid;
volatile uint32_t cmd_dbg_permitted;
volatile uint32_t cmd_dbg_functions;
volatile uint32_t cmd_dbg_policy;
volatile uint32_t cmd_dbg_state;
volatile uint32_t cmd_dbg_poll;
volatile uint32_t cmd_dbg_pose;
volatile uint32_t cmd_dbg_stop_count;
volatile uint32_t cmd_dbg_task_count;

static void ClearCommand(void)
{
    last_command_valid = 0u;
    if (gimbal_cmd_pub == NULL)
        return;
    Gimbal_Ctrl_Cmd_s stop = {.gimbal_mode = GIMBAL_ZERO_FORCE};
    const uint32_t now = PlatformTimeNowMs();
    (void)MessagePublishAtBounded(gimbal_cmd_pub, &stop, now, now, now, MESSAGE_CLOCK_LOCAL,
                                  manual_input != NULL ? manual_input->max_dt_ms : 50u);
}

/* 把积分状态本身限制在允许范围，反向推杆时即可改变目标。 */
static float ClampPitchTarget(float target_deg)
{
    if (target_deg < gimbal_parameters->gimbal_offset.pitch_min_angle)
        return gimbal_parameters->gimbal_offset.pitch_min_angle;
    if (target_deg > gimbal_parameters->gimbal_offset.pitch_max_angle)
        return gimbal_parameters->gimbal_offset.pitch_max_angle;
    return target_deg;
}

uint8_t CommissioningGimbalCmdInit(const RobotManualInputConfig_s *input)
{
    if (input == NULL || gimbal_cmd_pub != NULL || !RobotCommissioningGimbalConfigValid())
        return 0u;
    const Gimbal_Config_s *parameters = GimbalConfigFeed(); // 与云台业务读取同一份车型限位。
    if (parameters == NULL || !isfinite(parameters->gimbal_offset.pitch_min_angle) ||
        !isfinite(parameters->gimbal_offset.pitch_max_angle) ||
        parameters->gimbal_offset.pitch_min_angle >= parameters->gimbal_offset.pitch_max_angle ||
        (parameters->pitch_sign != 1 && parameters->pitch_sign != -1))
        return 0u; // 缺少合法限位或方向时不创建调试命令入口。
    MessagePublisher_t *publisher = MessagePublisherRegister(ROBOT_TOPIC_GIMBAL_COMMAND,
                                                              ROBOT_TOPIC_ENDPOINT_COMMAND);
    MessageSubscriber_t *feedback = MessageSubscriberRegister(ROBOT_TOPIC_GIMBAL_FEEDBACK,
                                                               ROBOT_TOPIC_ENDPOINT_COMMAND);
    if (publisher == NULL || feedback == NULL)
        return 0u;
    manual_input = input;
    gimbal_parameters = parameters;
    gimbal_cmd_pub = publisher;
    gimbal_feedback_sub = feedback;
    RemoteSafetyGesturesInit(&gestures);
    return 1u;
}

void CommissioningGimbalCmdTask(void)
{
    ++cmd_dbg_task_count;
    if (gimbal_cmd_pub == NULL || manual_input == NULL)
        return;

    RemoteControlSnapshot_s remote = {0};
    RemoteControlGetSnapshot(&remote);
    const uint32_t now_ms = PlatformTimeNowMs();
    const uint8_t radio_fresh = (uint8_t)(remote.remote_online && remote.radio_sequence != 0u &&
        (uint32_t)(now_ms - remote.radio_source_time_ms) <= REMOTE_RADIO_LEASE_MS);
    RobotSafetySetRcOnline(radio_fresh);
    RemoteSafetyGesturesUpdate(&gestures, &remote.input, radio_fresh, now_ms, 1u,
                               remote.gesture_switch_generation);

    INS_Control_Snapshot_s ins = {0};
    if (!radio_fresh || !INSGetControlSnapshot(&ins) || ins.sequence == 0u || !ins.valid ||
        (uint32_t)(now_ms - ins.timestamp_ms) > 5u)
    {
        ClearCommand();
        RobotSafetyUpdate();
        return;
    }

    const RobotSafetyControlInputs_t inputs = {
        .mode = ROBOT_CONTROL_MANUAL,
        .manual = {remote.radio_source_time_ms, REMOTE_RADIO_LEASE_MS, 1u},
    };
    (void)RobotSafetyPublishControlInputs(&inputs);
    MessageFreshness_t pose = {
        .valid = 1u,
        .sequence = ins.sequence, // 非零序号供消息期限检查；受限路径不拿它和话题序号比较。
        .source_time_ms = ins.timestamp_ms,
        .received_time_ms = ins.timestamp_ms,
        .published_time_ms = now_ms,
        .source_clock = MESSAGE_CLOCK_LOCAL,
        .source_max_age_ms = 0u, // 姿态年龄已在上方按 5 ms 检查，反馈期限沿用话题默认值。
    };
    cmd_dbg_pose = (uint32_t)pose.valid;
    cmd_dbg_poll = (uint32_t)RobotControlFeedbackPoll(&pose); // 把云台电机和姿态反馈交给统一安全管理。
    RobotSafetyUpdate();

    RobotSafetySnapshot_t safety = {0};
    RobotControlPermits_t permits = {0};
    uint8_t policy_active = 0u;
    const uint8_t permitted = (uint8_t)(RobotSafetyGetSnapshot(&safety) &&
        RobotSafetyGetOutputPermitsForGeneration(now_ms, safety.control_generation, &permits,
                                                 &policy_active) &&
        policy_active && permits.functions == ROBOT_CONTROL_GIMBAL &&
        permits.gimbal_source == ROBOT_CONTROL_SOURCE_MANUAL && permits.fire_allowed == 0u);
    cmd_dbg_permitted = (uint32_t)permitted;
    cmd_dbg_functions = permits.functions;
    cmd_dbg_policy = (uint32_t)policy_active;
    cmd_dbg_state = (uint32_t)safety.state;
    if (!permitted)
    {
        ClearCommand();
        return;
    }

    static float yaw_target_deg;
    static float pitch_target_deg; // 物理抬头为正。
    static uint32_t last_ms;
    static uint8_t have_target;
    if (!have_target || safety.control_generation != last_generation)
    {
        yaw_target_deg = ins.yaw_total_rad * RAD_2_DEGREE;
        pitch_target_deg = ClampPitchTarget(gimbal_parameters->pitch_sign * ins.pitch_rad * RAD_2_DEGREE);
        last_ms = now_ms;
        have_target = 1u;
        last_generation = safety.control_generation;
    }
    uint32_t dt_ms = (uint32_t)(now_ms - last_ms);
    last_ms = now_ms;
    const RobotCommissioningGimbalConfig_s *config = RobotCommissioningGimbalConfig();
    if (dt_ms == 0u || dt_ms > config->max_dt_ms)
        return; // 间隔异常时保持上一轮目标，不积分。

    const int16_t yaw_stick = remote.input.rc.rocker_l_;  // 左摇杆水平。
    const int16_t pitch_stick = remote.input.rc.rocker_l1; // 左摇杆竖直。
    const int16_t yaw_dead = yaw_stick > -config->stick_deadband && yaw_stick < config->stick_deadband
        ? 0 : yaw_stick;
    const int16_t pitch_dead = pitch_stick > -config->stick_deadband && pitch_stick < config->stick_deadband
        ? 0 : pitch_stick;
    const float dt_s = (float)dt_ms * 0.001f;
    yaw_target_deg -= ((float)yaw_dead / 660.0f) * config->yaw_rate_dps * dt_s; // 右推减小总 yaw，左推增大。
    pitch_target_deg += ((float)pitch_dead / 660.0f) * config->pitch_rate_dps * dt_s; // 上推原始值为正，物理抬头角增大。
    pitch_target_deg = ClampPitchTarget(pitch_target_deg); // 到边界后不继续累积看不见的角度。

    Gimbal_Ctrl_Cmd_s command = {
        .yaw = yaw_target_deg,
        .pitch = pitch_target_deg, // 受限云台直接使用物理抬头角，驱动层不再换系。
        .gimbal_mode = GIMBAL_GYRO_MODE,
        .safety_generation = safety.control_generation,
    };
    const uint8_t published = (uint8_t)(MessagePublishAtBounded(gimbal_cmd_pub, &command,
        remote.radio_source_time_ms, remote.radio_source_time_ms, now_ms, MESSAGE_CLOCK_LOCAL,
        manual_input->max_dt_ms) == MESSAGE_OK);
    if (!published)
    {
        ClearCommand();
        return;
    }
    last_command = command;
    last_command_valid = 1u;
}

void RobotStopCommissioningGimbalCommand(void)
{
    ++cmd_dbg_stop_count;
    (void)RobotSafetyPublishControlInputs(NULL);
    ClearCommand();
    last_command_valid = 0u;
    (void)last_command;
}
