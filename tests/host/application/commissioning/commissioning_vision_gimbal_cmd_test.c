/** @file commissioning_vision_gimbal_cmd_test.c
 * @brief 用真实视觉换算和专用命令入口检查模式、遥控档位、来源期限与停止后的新帧要求。
 */
#include "commissioning_vision_gimbal_cmd.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "remote_control.h"
#include "remote_safety.h"
#include "robot_control_feedback_runtime.h"
#include "robot_safety.h"
#include "topics/robot_topics.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d: %s\n", __LINE__, #x); exit(1); } } while (0)

static uint32_t now_ms = 1000u, generation = 7u;
static RemoteControlSnapshot_s radio;
static INS_Control_Snapshot_s pose;
static Vision_Recv_s vision_frame;
static Vision_Status_t vision_link;
static RobotSafetyControlInputs_t last_inputs;
static RobotManualInputConfig_s manual = {.max_dt_ms = 50u};
static Gimbal_Config_s gimbal;
static Gimbal_Ctrl_Cmd_s last_command;
static uint8_t feedback_valid = 1u, permit_enabled, reject_publish;
static unsigned publish_count, feedback_null_count, enable_count, disable_count;
static int publisher_storage, subscriber_storage;

#define PUB ((MessagePublisher_t *)&publisher_storage)
#define SUB ((MessageSubscriber_t *)&subscriber_storage)

uint32_t PlatformTimeNowMs(void) { return now_ms; }
const Gimbal_Config_s *GimbalConfigFeed(void) { return &gimbal; }
void RemoteControlGetSnapshot(RemoteControlSnapshot_s *output) { *output = radio; }
void RobotSafetyRequestEnable(void) { permit_enabled = 1u; ++enable_count; }
void RobotSafetyRequestDisable(void) { permit_enabled = 0u; ++disable_count; }
uint8_t EstopIsLatched(void) { return 0u; }
void EstopRequest(Estop_Reason_e reason) { (void)reason; permit_enabled = 0u; }
uint8_t EstopClearAfterDialRelease(uint32_t hold_ms) { (void)hold_ms; return 0u; }
uint8_t INSGetControlSnapshot(INS_Control_Snapshot_s *output) { *output = pose; return 1u; }
void VisionGetSnapshot(Vision_Recv_s *frame, Vision_Status_t *link)
{ *frame = vision_frame; *link = vision_link; }
void VisionGetStatus(Vision_Status_t *link) { *link = vision_link; }
void RobotSafetySetRcOnline(uint8_t online) { (void)online; }
uint8_t RobotSafetyPublishControlInputs(const RobotSafetyControlInputs_t *inputs)
{
    if (inputs == NULL) { memset(&last_inputs, 0, sizeof(last_inputs)); return 1u; }
    last_inputs = *inputs;
    CHECK(inputs->mode == ROBOT_CONTROL_ASSIST);
    CHECK(!inputs->manual_fire_requested && !inputs->vision_fire_requested);
    return 1u;
}
void RobotSafetyUpdate(void) {}
uint8_t RobotSafetyGetSnapshot(RobotSafetySnapshot_t *output)
{ memset(output, 0, sizeof(*output)); output->control_generation = generation; return 1u; }
uint8_t RobotSafetyGetOutputPermitsForGeneration(uint32_t now, uint32_t expected_generation,
    RobotControlPermits_t *output, uint8_t *active)
{
    CHECK(now == now_ms && expected_generation == generation);
    *active = 1u;
    *output = (RobotControlPermits_t){0};
    if (permit_enabled && feedback_valid && last_inputs.manual.valid && last_inputs.aim.valid) {
        output->functions = ROBOT_CONTROL_GIMBAL;
        output->gimbal_source = ROBOT_CONTROL_SOURCE_VISION;
    }
    return 1u;
}
uint8_t RobotControlFeedbackPoll(const MessageFreshness_t *feedback)
{ if (feedback == NULL) ++feedback_null_count; return feedback != NULL; }
MessagePublisher_t *MessagePublisherRegister(MessageTopicId_t topic, MessageEndpointId_t endpoint)
{ CHECK(topic == ROBOT_TOPIC_GIMBAL_COMMAND && endpoint == ROBOT_TOPIC_ENDPOINT_COMMAND); return PUB; }
MessageSubscriber_t *MessageSubscriberRegister(MessageTopicId_t topic, MessageEndpointId_t endpoint)
{ CHECK(topic == ROBOT_TOPIC_GIMBAL_FEEDBACK && endpoint == ROBOT_TOPIC_ENDPOINT_COMMAND); return SUB; }
MessageStatus_t MessageReadSnapshot(MessageSubscriber_t *subscriber, void *output, size_t size,
    uint32_t now, MessageFreshness_t *freshness)
{
    CHECK(subscriber == SUB && size == sizeof(Gimbal_Upload_Data_s) && now == now_ms);
    memset(output, 0, size);
    if (!feedback_valid) return MESSAGE_ERR_EMPTY;
    *freshness = (MessageFreshness_t){.sequence = 1u, .received_time_ms = now_ms};
    return MESSAGE_OK;
}
MessageStatus_t MessagePublishAtBounded(MessagePublisher_t *publisher, const void *data,
    uint32_t source_ms, uint32_t received_ms, uint32_t published_ms,
    MessageClockDomain_t clock, uint32_t max_age_ms)
{
    CHECK(publisher == PUB && published_ms == now_ms && clock == MESSAGE_CLOCK_LOCAL);
    CHECK(source_ms == received_ms && max_age_ms == 50u);
    if (reject_publish && ((const Gimbal_Ctrl_Cmd_s *)data)->gimbal_mode != GIMBAL_ZERO_FORCE)
        return MESSAGE_ERR_CAPACITY;
    last_command = *(const Gimbal_Ctrl_Cmd_s *)data;
    ++publish_count;
    return MESSAGE_OK;
}

static void NewFrame(uint8_t mode, float yaw_rad, float pitch_rad)
{
    vision_frame = (Vision_Recv_s){.mode = mode, .yaw = yaw_rad, .pitch = pitch_rad};
    vision_link.online = 1u;
    vision_link.has_valid_frame = 1u;
    vision_link.last_rx_ms = now_ms;
    ++vision_link.rx_count;
}

static void Run(uint16_t left, uint16_t right)
{
    if (radio.input.rc.switch_left != left || radio.input.rc.switch_right != right)
        ++radio.gesture_switch_generation; // 真实接收端切档会推进计数，不能借上个档位的保持时间。
    radio.input.rc.switch_left = left;
    radio.input.rc.switch_right = right;
    radio.radio_source_time_ms = now_ms;
    pose.timestamp_ms = now_ms;
    CommissioningVisionGimbalCmdTask();
}

int main(void)
{
    gimbal.directions_confirmed = 1u;
    gimbal.pitch_sign = -1;
    gimbal.gimbal_offset.pitch_min_angle = -25.0f;
    gimbal.gimbal_offset.pitch_max_angle = 10.0f;
    CHECK(CommissioningVisionGimbalCmdInit(&manual));
    radio.remote_online = 1u; radio.radio_sequence = 1u;
    pose.valid = 1u; pose.sequence = 1u;

    // 双下保持一秒才准备；mode 0 和 mode 2 也不能借视觉有效帧取得运动许可。
    NewFrame(1u, 0.10f, -0.04f);
    Run(RC_SW_DOWN, RC_SW_DOWN);
    CHECK(last_command.gimbal_mode == GIMBAL_ZERO_FORCE && !last_inputs.aim.valid && !permit_enabled);
    now_ms += 999u;
    Run(RC_SW_DOWN, RC_SW_DOWN);
    CHECK(!permit_enabled && enable_count == 0u);
    now_ms += 1u;
    Run(RC_SW_DOWN, RC_SW_DOWN);
    CHECK(permit_enabled && enable_count == 1u && last_command.gimbal_mode == GIMBAL_ZERO_FORCE);
    NewFrame(0u, 0.10f, -0.04f);
    Run(RC_SW_MID, RC_SW_MID);
    CHECK(last_command.gimbal_mode == GIMBAL_ZERO_FORCE && !last_inputs.aim.valid);
    NewFrame(2u, 0.10f, -0.04f);
    Run(RC_SW_MID, RC_SW_MID);
    CHECK(last_command.gimbal_mode == GIMBAL_ZERO_FORCE && !last_inputs.aim.valid);
    NewFrame(1u, NAN, -0.04f);
    Run(RC_SW_MID, RC_SW_MID);
    CHECK(last_command.gimbal_mode == GIMBAL_ZERO_FORCE && !last_inputs.aim.valid);
    NewFrame(1u, 4.0f, -0.04f);
    Run(RC_SW_MID, RC_SW_MID);
    CHECK(last_command.gimbal_mode == GIMBAL_ZERO_FORCE && !last_inputs.aim.valid);
    NewFrame(1u, 0.10f, -0.7f);
    Run(RC_SW_MID, RC_SW_MID);
    CHECK(last_command.gimbal_mode == GIMBAL_ZERO_FORCE && !last_inputs.aim.valid);

    // 新 mode 1 帧从真实姿态接续，目标每拍最多增加 120 deg/s * dt。
    NewFrame(1u, 0.10f, -0.04f);
    Run(RC_SW_MID, RC_SW_MID);
    CHECK(last_command.gimbal_mode == GIMBAL_GYRO_MODE && fabsf(last_command.yaw) < 0.001f);
    now_ms += 2u;
    NewFrame(1u, 0.10f, -0.04f);
    Run(RC_SW_MID, RC_SW_MID);
    CHECK(last_command.gimbal_mode == GIMBAL_GYRO_MODE);
    CHECK(last_command.yaw > 0.23f && last_command.yaw < 0.25f);
    CHECK(last_command.pitch < -0.14f && last_command.pitch > -0.16f);

    // 安全代次更换后从新姿态重建参考，不继承上一代的积分目标。
    ++generation;
    now_ms += 1u;
    NewFrame(1u, 0.10f, -0.04f);
    Run(RC_SW_MID, RC_SW_MID);
    CHECK(last_command.gimbal_mode == GIMBAL_GYRO_MODE && fabsf(last_command.yaw) < 0.001f);

    // 失能立即撤销使能；直接返回运动档即使收到新 mode 1 也必须保持零力矩。
    now_ms += 1u;
    Run(RC_SW_DOWN, RC_SW_MID);
    CHECK(last_command.gimbal_mode == GIMBAL_ZERO_FORCE && !permit_enabled && disable_count == 1u);
    now_ms += 1u;
    Run(RC_SW_DOWN, RC_SW_MID);
    CHECK(disable_count == 1u); // 停止档保持期间只撤销一次，不每拍推进安全代次。
    Run(RC_SW_MID, RC_SW_MID);
    CHECK(last_command.gimbal_mode == GIMBAL_ZERO_FORCE);
    NewFrame(1u, 0.10f, -0.04f);
    Run(RC_SW_MID, RC_SW_MID);
    CHECK(last_command.gimbal_mode == GIMBAL_ZERO_FORCE && !permit_enabled);

    // 再次双下保持一秒后才可取得使能；切运动档后仍需一帧新视觉数据。
    Run(RC_SW_DOWN, RC_SW_DOWN);
    CHECK(!permit_enabled && last_command.gimbal_mode == GIMBAL_ZERO_FORCE);
    now_ms += 999u;
    Run(RC_SW_DOWN, RC_SW_DOWN);
    CHECK(!permit_enabled);
    now_ms += 1u;
    Run(RC_SW_DOWN, RC_SW_DOWN);
    CHECK(permit_enabled && enable_count == 2u);
    Run(RC_SW_MID, RC_SW_MID);
    CHECK(last_command.gimbal_mode == GIMBAL_ZERO_FORCE);
    NewFrame(1u, 0.10f, -0.04f);
    Run(RC_SW_MID, RC_SW_MID);
    CHECK(last_command.gimbal_mode == GIMBAL_GYRO_MODE);

    // 视觉接收时刻到期、反馈失效或发布失败均清除旧命令。
    now_ms += 51u;
    Run(RC_SW_MID, RC_SW_MID);
    CHECK(last_command.gimbal_mode == GIMBAL_ZERO_FORCE);
    NewFrame(1u, 0.10f, -0.04f);
    vision_link.online = 0u;
    Run(RC_SW_MID, RC_SW_MID);
    CHECK(last_command.gimbal_mode == GIMBAL_ZERO_FORCE && !last_inputs.aim.valid);
    NewFrame(1u, 0.10f, -0.04f);
    feedback_valid = 0u;
    Run(RC_SW_MID, RC_SW_MID);
    CHECK(last_command.gimbal_mode == GIMBAL_ZERO_FORCE && feedback_null_count != 0u);
    feedback_valid = 1u;
    NewFrame(1u, 0.10f, -0.04f);
    reject_publish = 1u;
    Run(RC_SW_MID, RC_SW_MID);
    CHECK(last_command.gimbal_mode == GIMBAL_ZERO_FORCE);
    reject_publish = 0u;
    // 周期故障的保护性停止也撤销使能，下一帧视觉不能自行恢复运动。
    RobotStopCommissioningVisionGimbalCommand();
    CHECK(!permit_enabled && last_command.gimbal_mode == GIMBAL_ZERO_FORCE);
    NewFrame(1u, 0.10f, -0.04f);
    Run(RC_SW_MID, RC_SW_MID);
    CHECK(last_command.gimbal_mode == GIMBAL_ZERO_FORCE);
    CHECK(publish_count > 0u);
    return 0;
}
