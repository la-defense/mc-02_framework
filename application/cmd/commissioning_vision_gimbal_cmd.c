/** @file commissioning_vision_gimbal_cmd.c
 * @brief USB/SP 视觉只控制三轴云台；mode 0 可握手，mode 2 和失效数据绝不带来运动。
 */
#include "commissioning_vision_gimbal_cmd.h"

#include "general_def.h"
#include "gimbal_pitch.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "platform_sync.h"
#include "remote_control.h"
#include "remote_safety.h"
#include "robot_control_feedback_runtime.h"
#include "robot_safety.h"
#include "topics/robot_topics.h"
#include "vision_control.h"

#include <math.h>
#include <string.h>

#define VISION_GIMBAL_MAX_STEP_MS 20u
#define VISION_GIMBAL_YAW_RATE_DPS 120.0f
#define VISION_GIMBAL_PITCH_RATE_DPS 75.0f

static MessagePublisher_t *command_publisher;
static MessageSubscriber_t *feedback_subscriber;
static RemoteSafetyGestures_s gestures;
static VisionControlLimits_s vision_limits;
static const RobotManualInputConfig_s *manual_input;
static uint32_t target_generation;
static uint32_t target_time_ms;
static float yaw_target_deg;
static float pitch_target_deg;
static uint8_t target_valid;
static uint32_t resume_after_rx_count; // 停止后必须收到下一帧，不能重新使用失能前的 mode 1。
static uint8_t motion_selected_previous;
static uint8_t stop_selected_previous;

// 每次失效都清掉旧目标；下一次有效视觉帧须从真实姿态重新建立控制目标。
static void StopCommand(void)
{
    target_valid = 0u;
    Vision_Status_t vision = {0};
    VisionGetStatus(&vision);
    resume_after_rx_count = vision.rx_count;
    if (command_publisher == NULL) return;
    const uint32_t now_ms = PlatformTimeNowMs();
    const Gimbal_Ctrl_Cmd_s stop = {.gimbal_mode = GIMBAL_ZERO_FORCE};
    (void)MessagePublishAtBounded(command_publisher, &stop, now_ms, now_ms, now_ms,
        MESSAGE_CLOCK_LOCAL, VISION_CONTROL_MAX_AGE_MS);
}

// 只向目标靠近至本拍最大角度，不让单帧跳变直接进入云台控制环。
static float StepToward(float current, float target, float max_step)
{
    const float error = target - current;
    if (error > max_step) return current + max_step;
    if (error < -max_step) return current - max_step;
    return target;
}

uint8_t CommissioningVisionGimbalCmdInit(const RobotManualInputConfig_s *input)
{
    if (input == NULL || input->max_dt_ms == 0u || command_publisher != NULL) return 0u;
    const Gimbal_Config_s *gimbal = GimbalConfigFeed();
    if (gimbal == NULL || !gimbal->directions_confirmed ||
        (gimbal->pitch_sign != 1 && gimbal->pitch_sign != -1) ||
        !isfinite(gimbal->gimbal_offset.pitch_min_angle) ||
        !isfinite(gimbal->gimbal_offset.pitch_max_angle) ||
        gimbal->gimbal_offset.pitch_min_angle >= gimbal->gimbal_offset.pitch_max_angle)
        return 0u; // 没有已确认的实际 pitch 行程时不建立视觉控制入口。

    // SP pitch 使用 IMU 坐标；机械抬头方向相反时把两个端点一起变换。
    const float low = gimbal->pitch_sign * gimbal->gimbal_offset.pitch_min_angle;
    const float high = gimbal->pitch_sign * gimbal->gimbal_offset.pitch_max_angle;
    vision_limits = (VisionControlLimits_s){
        .configured = 1u,
        .yaw_constraint = VISION_YAW_BOUNDED,
        .yaw_min_deg = -180.0f,
        .yaw_max_deg = 180.0f,
        .pitch_min_deg = fminf(low, high),
        .pitch_max_deg = fmaxf(low, high),
        .pitch_zero_offset_deg = 0.0f,
    };
    MessagePublisher_t *publisher = MessagePublisherRegister(ROBOT_TOPIC_GIMBAL_COMMAND,
        ROBOT_TOPIC_ENDPOINT_COMMAND);
    MessageSubscriber_t *feedback = MessageSubscriberRegister(ROBOT_TOPIC_GIMBAL_FEEDBACK,
        ROBOT_TOPIC_ENDPOINT_COMMAND);
    if (publisher == NULL || feedback == NULL) return 0u;
    manual_input = input;
    command_publisher = publisher;
    feedback_subscriber = feedback;
    RemoteSafetyGesturesInit(&gestures);
    return 1u;
}

void CommissioningVisionGimbalCmdTask(void)
{
    if (command_publisher == NULL || manual_input == NULL) return;
    const uint32_t now_ms = PlatformTimeNowMs();
    RemoteControlSnapshot_s remote = {0};
    RemoteControlGetSnapshot(&remote);
    const uint8_t radio_fresh = (uint8_t)(remote.remote_online && remote.radio_sequence != 0u &&
        (uint32_t)(now_ms - remote.radio_source_time_ms) <= REMOTE_RADIO_LEASE_MS);
    RobotSafetySetRcOnline(radio_fresh);
    RemoteSafetyGesturesUpdate(&gestures, &remote.input, radio_fresh, now_ms, 1u,
        remote.gesture_switch_generation);
    // 左下／右中不仅卸力，还撤销双下手势的使能请求；再运动必须重新双下保持一秒。
    const uint8_t stop_selected = (uint8_t)(remote.input.rc.switch_left == RC_SW_DOWN &&
        remote.input.rc.switch_right == RC_SW_MID);
    if (stop_selected && !stop_selected_previous)
        RobotSafetyRequestDisable(); // 只在入档边沿撤销，避免每毫秒反复推进安全代次。
    stop_selected_previous = stop_selected;
    // 双下只用于准备；左中／右中才允许视觉云台运动。
    const uint8_t motion_selected = (uint8_t)(radio_fresh &&
        remote.input.rc.switch_left == RC_SW_MID &&
        remote.input.rc.switch_right == RC_SW_MID);

    INS_Control_Snapshot_s ins = {0};
    const uint8_t pose_ok = (uint8_t)(INSGetControlSnapshot(&ins) && ins.sequence != 0u && ins.valid &&
        (uint32_t)(now_ms - ins.timestamp_ms) <= 5u &&
        isfinite(ins.yaw_total_rad) && isfinite(ins.pitch_rad));
    Vision_Recv_s frame = {0};
    Vision_Status_t vision = {0};
    VisionGetSnapshot(&frame, &vision); // 帧和接收期限来自同一临界区，不借串口活动续期。
    if (motion_selected && !motion_selected_previous)
        resume_after_rx_count = vision.rx_count; // 首个运动拍先舍弃离档时收到的帧。
    motion_selected_previous = motion_selected;
    const VisionControlInput_s visual_input = {
        .online = (uint8_t)(vision.online && vision.has_valid_frame && frame.mode == 1u),
        .mode = frame.mode,
        .last_rx_ms = vision.last_rx_ms,
        .now_ms = now_ms,
        .max_age_ms = VISION_CONTROL_MAX_AGE_MS,
        .yaw = frame.yaw, .yaw_vel = frame.yaw_vel, .yaw_acc = frame.yaw_acc,
        .pitch = frame.pitch, .pitch_vel = frame.pitch_vel, .pitch_acc = frame.pitch_acc,
        .limits = &vision_limits,
    };
    VisionControlGimbalCommand_s visual_command = {0};
    const uint8_t aim_ok = (uint8_t)(motion_selected && pose_ok &&
        vision.rx_count != resume_after_rx_count &&
        VisionControlBuildGimbalCommand(&visual_input, &visual_command));
    // mode 2 虽是合法 SP 帧，也不交付 aim；诊断固件从不编入发射模块。
    const RobotSafetyControlInputs_t inputs = {
        .mode = ROBOT_CONTROL_ASSIST,
        .manual = {remote.radio_source_time_ms, REMOTE_RADIO_LEASE_MS, radio_fresh},
        .aim = {vision.last_rx_ms, VISION_CONTROL_MAX_AGE_MS, aim_ok},
    };
    (void)RobotSafetyPublishControlInputs(&inputs);
    Gimbal_Upload_Data_s feedback = {0};
    MessageFreshness_t feedback_time = {0};
    if (MessageReadSnapshot(feedback_subscriber, &feedback, sizeof(feedback), now_ms,
            &feedback_time) != MESSAGE_OK)
        feedback_time = (MessageFreshness_t){0};
    (void)RobotControlFeedbackPoll(feedback_time.sequence != 0u ? &feedback_time : NULL);
    RobotSafetyUpdate();

    RobotSafetySnapshot_t safety = {0};
    RobotControlPermits_t permits = {0};
    uint8_t policy_active = 0u;
    if (!radio_fresh || !aim_ok || !RobotSafetyGetSnapshot(&safety) ||
        !RobotSafetyGetOutputPermitsForGeneration(now_ms, safety.control_generation,
            &permits, &policy_active) || !policy_active ||
        permits.functions != ROBOT_CONTROL_GIMBAL ||
        permits.gimbal_source != ROBOT_CONTROL_SOURCE_VISION || permits.fire_allowed)
    {
        StopCommand();
        return; // 人工、视觉、姿态和安全许可任一失败都不保留上拍目标。
    }

    if (!target_valid || target_generation != safety.control_generation)
    {
        yaw_target_deg = ins.yaw_total_rad * RAD_2_DEGREE;
        pitch_target_deg = ins.pitch_rad * RAD_2_DEGREE;
        target_time_ms = now_ms;
        target_generation = safety.control_generation;
        target_valid = 1u;
    }
    const uint32_t dt_ms = now_ms - target_time_ms;
    target_time_ms = now_ms;
    if (dt_ms > VISION_GIMBAL_MAX_STEP_MS || dt_ms > manual_input->max_dt_ms)
    {
        StopCommand();
        return; // 长间隔后要求重取真实姿态，避免突然追赶积压目标。
    }
    // 上位机给单圈 yaw；选择离当前枪口最近的等价圈，再限制每拍变化量。
    const float visual_yaw = yaw_target_deg + remainderf(visual_command.yaw - yaw_target_deg, 360.0f);
    const float dt_s = (float)dt_ms * 0.001f;
    yaw_target_deg = StepToward(yaw_target_deg, visual_yaw, VISION_GIMBAL_YAW_RATE_DPS * dt_s);
    pitch_target_deg = StepToward(pitch_target_deg, visual_command.pitch,
        VISION_GIMBAL_PITCH_RATE_DPS * dt_s);
    const Gimbal_Ctrl_Cmd_s command = {
        .yaw = yaw_target_deg,
        .pitch = pitch_target_deg,
        .gimbal_mode = GIMBAL_GYRO_MODE,
        .safety_generation = safety.control_generation,
    };
    if (MessagePublishAtBounded(command_publisher, &command, vision.last_rx_ms,
            vision.last_rx_ms, now_ms, MESSAGE_CLOCK_LOCAL,
            VISION_CONTROL_MAX_AGE_MS) != MESSAGE_OK)
        StopCommand(); // 发布失败也不让上次有效参考留在话题中。
}

void RobotStopCommissioningVisionGimbalCommand(void)
{
    RobotSafetyRequestDisable(); // 任务拍点故障也撤销准备状态，恢复后仍须重新双下保持一秒。
    (void)RobotSafetyPublishControlInputs(NULL);
    StopCommand();
}
