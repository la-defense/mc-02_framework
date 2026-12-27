/** @file commissioning_gimbal_cmd.c
 * @brief 左摇杆水平积分总瞄准角、竖直积分 pitch 物理角，经安全许可后发布云台命令。
 */
#include "commissioning_gimbal_cmd.h"

#include "commissioning_gimbal_config.h"
#include "config.h"
#include "gimbal_pitch.h"
#include "gimbal_follow.h"
#include "general_def.h"
#include "ins_task.h"
#include "message_center.h"
#include "platform_sync.h"
#include "remote_control.h"
#include "remote_safety.h"
#include "robot_messages.h"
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
static float pitch_rate_dps; // 当前pitch目标速度，停止或许可变化后重新从0建立。

static void ClearCommand(void)
{
    last_command_valid = 0u;
    pitch_rate_dps = 0.0f;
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
    if (!radio_fresh || !INSGetControlSnapshot(&ins) || ins.sequence == 0u || !ins.valid)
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
    Gimbal_Upload_Data_s feedback = {0};
    MessageFreshness_t pose = {0};
    if (MessageReadSnapshot(gimbal_feedback_sub, &feedback, sizeof(feedback), now_ms, &pose) != MESSAGE_OK)
        pose = (MessageFreshness_t){0};
    (void)RobotControlFeedbackPoll(&pose); // 把云台电机和姿态反馈交给统一安全管理。
    RobotSafetyUpdate();

    RobotSafetySnapshot_t safety = {0};
    RobotControlPermits_t permits = {0};
    uint8_t policy_active = 0u;
    const uint8_t permitted = (uint8_t)(RobotSafetyGetSnapshot(&safety) &&
        RobotSafetyGetOutputPermitsForGeneration(now_ms, safety.control_generation, &permits,
                                                 &policy_active) &&
        policy_active && permits.functions == ROBOT_CONTROL_GIMBAL &&
        permits.gimbal_source == ROBOT_CONTROL_SOURCE_MANUAL && permits.fire_allowed == 0u);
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
        pitch_rate_dps = 0.0f;
    }
    uint32_t dt_ms = (uint32_t)(now_ms - last_ms);
    last_ms = now_ms;
    const RobotCommissioningGimbalConfig_s *config = RobotCommissioningGimbalConfig();
    if (dt_ms == 0u)
        return; // 同一毫秒内不重复积分。
    if (dt_ms > config->max_dt_ms)
    {
        pitch_rate_dps = 0.0f;
        return; // 长间隔后重新从0建立速度，不继承停顿前的移动趋势。
    }

    const int16_t yaw_stick = remote.input.rc.rocker_l_;  // 左摇杆水平。
    const int16_t pitch_stick = remote.input.rc.rocker_l1; // 左摇杆竖直。
    const int16_t yaw_dead = yaw_stick > -config->stick_deadband && yaw_stick < config->stick_deadband
        ? 0 : yaw_stick;
    const int16_t pitch_dead = pitch_stick > -config->stick_deadband && pitch_stick < config->stick_deadband
        ? 0 : pitch_stick;
    const float dt_s = (float)dt_ms * 0.001f;
    pitch_rate_dps = GimbalManualRateStep(pitch_rate_dps, (float)pitch_dead / 660.0f * config->pitch_rate_dps,
        config->pitch_accel_dps2, dt_s); // 上下起停与换向使用相同的加速度上限。
    yaw_target_deg += ((float)yaw_dead / 660.0f) * config->yaw_rate_dps * dt_s;
    const float next_pitch_deg = pitch_target_deg + pitch_rate_dps * dt_s;
    pitch_target_deg = ClampPitchTarget(next_pitch_deg);
    if (pitch_target_deg != next_pitch_deg)
        pitch_rate_dps = 0.0f; // 到界后不保留朝外的移动速度，反向推杆能立即离开边界。

    Gimbal_Ctrl_Cmd_s command = {
        .yaw = yaw_target_deg,
        .pitch = -pitch_target_deg, // 回到 IMU 系；pitch_sign=-1。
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
    (void)RobotSafetyPublishControlInputs(NULL);
    ClearCommand();
    last_command_valid = 0u;
    (void)last_command;
}
