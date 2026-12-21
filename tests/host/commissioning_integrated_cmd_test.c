/** @file commissioning_integrated_cmd_test.c
 * @brief 用实际整车命令与来源适配，检查人工和视觉切源、联合许可及部分发布失败回收。
 */
#include "commissioning_integrated_cmd.h"
#if !defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
#include "commissioning_friction.h"
#endif
#include "commissioning_gimbal_config.h"
#include "daemon.h"
#include "ins_task.h"
#include "message_center.h"
#include "platform_irq.h"
#include "platform_sync.h"
#include "remote_safety.h"
#include "robot_can_recovery_coordinator.h"
#include "robot_control_feedback_runtime.h"
#include "robot_safety.h"
#include "std_cmd_remote.h"
#include "topics/robot_topics.h"
#if defined(MC02_HOST_SENTINEL_PITCH)
#include "sentinel_config.h"
#include "gimbal_pitch.h"
#endif
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
#include "master_process.h"
#include "sentry_pitch_record.h"
extern volatile uint8_t integrated_vision_mode_diag,integrated_vision_selected_diag;
#endif
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define REQUIRE(x) do {if(!(x)){fprintf(stderr,"line %d: %s\n",__LINE__,#x);exit(1);}} while(0)
static uint32_t tick=1000u, irq, generation=7u,selected_functions;
static uint8_t requested_enable,latched,shooter_running,shooter_on;
static unsigned enables,shooter_steps;
static RemoteControlSnapshot_s radio;
static INS_Control_Snapshot_s ins;
static Gimbal_Config_s gimbal;
static StdCmdRemoteMap_t map;
static RobotManualInputConfig_s manual;
static MessageFreshness_t pose;
static uint32_t permitted=ROBOT_CONTROL_ALL;
static uint8_t final_remote=1u, fail_second, reject_lease, unexpected_fire;
static unsigned pubs, invalidations[2], revokes, enables_stopped, gestures_calls;
static uint8_t queued[2];
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
static Vision_Recv_s vision_frame;
static Vision_Status_t vision_status;
// 替代传输层，只保存生产组帧入口收到的字段。实际字节和 CRC 另由 vision_auto_send_test 检查。
static Vision_Send_s uplink;
static unsigned sent, prepared;
void VisionUpdateTx(uint8_t mode, float w, float x, float y, float z,
    float yaw, float yaw_vel, float pitch, float pitch_vel, float speed, uint16_t count)
{
    ++prepared;
    uplink = (Vision_Send_s){.mode=mode, .q={w,x,y,z}, .yaw=yaw, .yaw_vel=yaw_vel,
        .pitch=pitch, .pitch_vel=pitch_vel, .bullet_speed=speed, .bullet_count=count};
}
void VisionSend(void)
{
    REQUIRE(!irq && prepared == sent + 1u); // 一次组帧只发一次，不用旧内容，也不占着中断发送。
    ++sent;
}

static RobotControlMode_t selected_mode;
static uint8_t fire_request;
static uint8_t inject_mode0_on_irq_save, inject_mode1_on_irq_save;
static unsigned unexpected_permit, permit_reads; // 在取许可或最终提交时注入不该有的输出许可。
void VisionGetSnapshot(Vision_Recv_s *frame,Vision_Status_t *status)
{if(frame)*frame=vision_frame;if(status)*status=vision_status;}
void VisionGetStatus(Vision_Status_t *status){VisionGetSnapshot(NULL,status);}
#endif
static uint32_t last_source,last_age;
static uint16_t big_angle=88u;
static Chassis_Ctrl_Cmd_s last_chassis;
static Gimbal_Ctrl_Cmd_s last_aim;
static int cp_storage,gp_storage,ps_storage;
#define CP ((MessagePublisher_t*)&cp_storage)
#define GP ((MessagePublisher_t*)&gp_storage)
#define PS ((MessageSubscriber_t*)&ps_storage)
uint32_t PlatformTimeNowMs(void){return tick;}
PlatformIrqState_t PlatformIrqSaveAndDisable(void)
{
    uint32_t old=irq;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    if (inject_mode0_on_irq_save || inject_mode1_on_irq_save)
    {
        vision_frame.mode = inject_mode1_on_irq_save ? 1u : 0u; // 模拟在提交前收到另一种模式。
        vision_status.online = vision_status.has_valid_frame = 1u;
        vision_status.last_rx_ms = tick;
        ++vision_status.rx_count;
        vision_status.request_count += inject_mode1_on_irq_save;
        inject_mode0_on_irq_save = inject_mode1_on_irq_save = 0u;
    }
#endif
    irq=1u;return old;
}
void PlatformIrqRestore(PlatformIrqState_t old){REQUIRE(irq==1u);irq=old;}
const Gimbal_Config_s *GimbalConfigFeed(void){return &gimbal;}
uint8_t RobotCommissioningChassisInputIsValid(const RobotManualInputConfig_s *p){return p==&manual;}
void RemoteControlGetSnapshot(RemoteControlSnapshot_s *p){*p=radio;}
uint8_t RemoteControlRecoveryStillValid(const RemoteControlSnapshot_s *p,uint32_t now)
{(void)p;(void)now;return final_remote;}
void RemoteSafetyGesturesInit(RemoteSafetyGestures_s *p){memset(p,0,sizeof(*p));}
void RemoteSafetyGesturesUpdate(RemoteSafetyGestures_s *p,const RC_ctrl_t *r,uint8_t online,uint32_t now,uint8_t allow,uint32_t version)
{(void)p;(void)r;(void)online;(void)now;(void)allow;(void)version;++gestures_calls;}
uint8_t INSGetControlSnapshot(INS_Control_Snapshot_s *p){*p=ins;return 1u;}
DaemonStatus_t DaemonProcessTaskEvents(uint8_t who,uint8_t budget,uint8_t *count)
{(void)who;(void)budget;(void)count;return DAEMON_OK;}
uint8_t RobotControlFeedbackPoll(const MessageFreshness_t *p){(void)p;return 1u;}
uint8_t RobotCanRecoveryPoll(const RemoteControlSnapshot_s *r,uint8_t allow,const MessageFreshness_t *p)
{(void)r;(void)allow;REQUIRE(p==NULL);return 0u;}
void RobotSafetySetRcOnline(uint8_t online){(void)online;}
void RobotSafetyUpdate(void){REQUIRE(irq==0u);}
void RobotSafetyRequestDisable(void){++enables_stopped;requested_enable=0u;}
void RobotSafetyRequestEnable(void){++enables;requested_enable=1u;}
uint8_t EstopIsLatched(void){return latched;}
void EstopRequest(Estop_Reason_e reason){REQUIRE(reason==ESTOP_REASON_RC_OFFLINE);latched=1u;requested_enable=0u;}
uint8_t EstopClearAfterDialRelease(uint32_t ms){REQUIRE(ms==0u);latched=0u;return 1u;}
#if !defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
// 不给跟踪版提供发射替身。若命令层重新引用该驱动，链接就应失败。
void CommissioningFrictionExternalSuspend(void){}
void RobotStopCommissioningFriction(void){shooter_running=shooter_on=0u;}
uint8_t CommissioningFrictionExternalNeedsPermit(uint8_t on){return on||shooter_running;}
uint8_t CommissioningFrictionExternalStep(const RemoteControlSnapshot_s *p,uint8_t on,uint32_t gen)
{REQUIRE(p==&radio || p->radio_sequence==radio.radio_sequence);REQUIRE(gen==generation && requested_enable && (selected_functions&ROBOT_CONTROL_SHOOTER));shooter_on=on;shooter_running=on;++shooter_steps;return 1u;}
#endif
uint8_t RobotSafetyPublishControlInputs(const RobotSafetyControlInputs_t *p)
{if(p==NULL){++revokes;return 1u;}
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
 REQUIRE((p->mode==ROBOT_CONTROL_MANUAL || (p->mode==ROBOT_CONTROL_ASSIST && p->aim.valid)) && p->manual.valid);
 selected_mode=p->mode;
 fire_request=p->vision_fire_requested;
 REQUIRE(!fire_request && !p->manual_fire_requested);
 REQUIRE(p->blocked_functions & ROBOT_CONTROL_SHOOTER);
#else
 REQUIRE(p->mode==ROBOT_CONTROL_MANUAL && p->manual.valid);
#endif
 selected_functions=ROBOT_CONTROL_ALL&~p->blocked_functions;return !reject_lease;}
uint8_t RobotSafetyGetSnapshot(RobotSafetySnapshot_t *p){memset(p,0,sizeof(*p));p->control_generation=generation;return 1u;}
uint8_t RobotSafetyGetOutputPermitsForGeneration(uint32_t now,uint32_t gen,RobotControlPermits_t *p,uint8_t *active)
{(void)now;if(gen!=generation)return 0u;*active=1u;*p=(RobotControlPermits_t){.functions=requested_enable ? permitted&selected_functions : 0u,
 .chassis_source=ROBOT_CONTROL_SOURCE_MANUAL,
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
 .gimbal_source=selected_mode==ROBOT_CONTROL_ASSIST ? ROBOT_CONTROL_SOURCE_VISION : ROBOT_CONTROL_SOURCE_MANUAL,
#else
 .gimbal_source=ROBOT_CONTROL_SOURCE_MANUAL,
#endif
 .fire_allowed=unexpected_fire};
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
 if (unexpected_permit && ++permit_reads == unexpected_permit)
     p->friction_test_only = 1u; // 测试许可也属于旧策略，不能只检查 fire_allowed。
#endif
 return 1u;}
MessageStatus_t MessageTopicGetDescriptor(MessageTopicId_t topic,MessageTopicDescriptor_t *d)
{REQUIRE(topic==ROBOT_TOPIC_GIMBAL_FEEDBACK);memset(d,0,sizeof(*d));d->max_age_ms=5u;d->source_clock=MESSAGE_CLOCK_LOCAL;return MESSAGE_OK;}
MessagePublisher_t *MessagePublisherRegister(MessageTopicId_t topic,MessageEndpointId_t e)
{REQUIRE(e==ROBOT_TOPIC_ENDPOINT_COMMAND);return topic==ROBOT_TOPIC_CHASSIS_COMMAND?CP:GP;}
MessageSubscriber_t *MessageSubscriberRegister(MessageTopicId_t topic,MessageEndpointId_t e)
{REQUIRE(topic==ROBOT_TOPIC_GIMBAL_FEEDBACK && e==ROBOT_TOPIC_ENDPOINT_COMMAND);return PS;}
MessageStatus_t MessageReadSnapshot(MessageSubscriber_t *p,void *data,size_t size,uint32_t now,MessageFreshness_t *f)
{(void)now;REQUIRE(p==PS && size==sizeof(Gimbal_Upload_Data_s));memset(data,0,size);
 ((Gimbal_Upload_Data_s*)data)->yaw_motor_single_round_angle=big_angle;((Gimbal_Upload_Data_s*)data)->heading_relative_deg=90.0f;((Gimbal_Upload_Data_s*)data)->heading_relative_valid=1u;*f=pose;return MESSAGE_OK;}
uint8_t MessageSnapshotSourceIsCurrent(MessageTopicId_t t,uint32_t seq,uint32_t now)
{(void)now;REQUIRE(t==ROBOT_TOPIC_GIMBAL_FEEDBACK);return seq==pose.sequence;}
MessageStatus_t MessagePublisherInvalidate(MessagePublisher_t *p)
{unsigned i=p==CP?0u:1u;queued[i]=0u;++invalidations[i];return MESSAGE_OK;}
MessageStatus_t MessagePublishAtBounded(MessagePublisher_t *p,const void *data,uint32_t source,uint32_t received,
 uint32_t published,MessageClockDomain_t clock,uint32_t max_age)
{REQUIRE(irq==1u && source==received && published==tick && clock==MESSAGE_CLOCK_LOCAL);
 ++pubs;last_source=source;last_age=max_age;unsigned i=p==CP?0u:1u;
 if(i==1u && fail_second)return MESSAGE_ERR_TYPE;
 queued[i]=1u;if(i==0u)last_chassis=*(const Chassis_Ctrl_Cmd_s*)data;else last_aim=*(const Gimbal_Ctrl_Cmd_s*)data;return MESSAGE_OK;}
// 单独推进控制周期，可以模拟任务连续读到同一份无线输入。
static void RunWithCurrentRadio(uint32_t now,uint32_t pose_time)
{
 tick=now;
 ins.timestamp_ms=now;pose=(MessageFreshness_t){.valid=1u,.sequence=9u,.source_time_ms=pose_time,
 .published_time_ms=pose_time,.received_time_ms=pose_time,.source_clock=MESSAGE_CLOCK_LOCAL,.source_max_age_ms=5u};
 pubs=0u;CommissioningIntegratedCmdTask();REQUIRE(irq==0u);
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
 REQUIRE(!(sentry_pitch_stage.flags & (SP_FRICTION | SP_RC_SHOOT)) && sentry_pitch_stage.loader_ref == 0.0f);
 // 此测试没有实际云台任务。结束这一拍，防止下次主动制造“缺半拍”告警。
 SentryPitchFinish();
#endif
}
static void Cycle(uint32_t now,uint32_t pose_time)
{
 radio.radio_source_time_ms=now;radio.radio_sequence++;
 RunWithCurrentRadio(now,pose_time);
}
static void Switch(uint8_t left,uint8_t right)
{radio.input.rc.switch_left=left;radio.input.rc.switch_right=right;++radio.gesture_switch_generation;++radio.source_selection_generation;}
static void Ready(void)
{Switch(2u,2u);for(unsigned i=0u;i<=101u;++i)Cycle(tick+10u,tick+10u);REQUIRE(requested_enable && !selected_functions && !queued[0] && !queued[1] && !shooter_running);}
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
static void VisualFrame(uint8_t mode)
{
 vision_frame.mode=mode;vision_frame.yaw=0.5f;vision_frame.pitch=0.1f;
 vision_status.online=vision_status.has_valid_frame=1u;
 vision_status.last_rx_ms=tick+10u;++vision_status.rx_count;
 if (mode != 0u) ++vision_status.request_count; // 释放帧不抹掉同一拍内先到的请求。
 if (mode == 2u) ++vision_status.mode2_count;
}
// 保留底盘与云台话题，同时核对功能申请和两条发射路径，不单凭视觉模式判断。
static void RequireTrackingOnly(void)
{
    REQUIRE(selected_mode == ROBOT_CONTROL_ASSIST && integrated_vision_selected_diag);
    REQUIRE(vision_frame.mode == 1u || vision_frame.mode == 2u);
    REQUIRE(integrated_vision_mode_diag == vision_frame.mode && last_aim.pitch_sampled);
    REQUIRE(selected_functions == (ROBOT_CONTROL_CHASSIS | ROBOT_CONTROL_GIMBAL));
    REQUIRE(queued[0] && queued[1] && pubs == 2u);
    REQUIRE(!fire_request && !shooter_running && !shooter_on);
}
// 从指定的欧拉角及其变化率反算三轴陀螺输入，覆盖复合转动和 ±π 跳变。
static void MakeAttitude(float psi, float theta, float phi)
{
    const float w = cosf(psi/2), x = sinf(psi/2);
    const float y = cosf(theta/2), z = sinf(theta/2);
    const float a = cosf(phi/2), b = sinf(phi/2);
    ins.q[0] = w*y*a + x*z*b; // Z-Y-X 顺序组合，w、x、y、z 四个分量均不做安装换轴。
    ins.q[1] = w*y*b - x*z*a;
    ins.q[2] = w*z*a + x*y*b;
    ins.q[3] = x*y*a - w*z*b;
    ins.yaw_rad = psi;
    ins.yaw_total_rad = psi + 6.283185307f; // 发送单圈角，不能把多圈值误填进去。
#if MC02_IMU_BACKEND_FUSION
    ins.pitch_rad = theta;
#else
    ins.pitch_rad = phi;
#endif
    ins.gyro_rad_s[X] = 0.35f - 0.6f * sinf(theta); // φ′=0.35，θ′=−0.4，ψ′=0.6 rad/s。
    ins.gyro_rad_s[Y] = -0.4f * cosf(phi) + 0.6f * cosf(theta) * sinf(phi);
    ins.gyro_rad_s[Z] =  0.4f * sinf(phi) + 0.6f * cosf(theta) * cosf(phi);
    ins.timestamp_ms = tick;
}

static void ExpectUplink(uint8_t expected)
{
    const unsigned before = sent;
    CommissioningIntegratedVisionSend();
    REQUIRE(sent == before + 1u && uplink.mode == expected);
    REQUIRE(memcmp(ins.q, uplink.q, sizeof(ins.q)) == 0);
    REQUIRE(uplink.yaw == ins.yaw_rad && uplink.pitch == ins.pitch_rad);
    REQUIRE(fabsf(uplink.yaw_vel - 0.6f) < 1e-5f);
#if MC02_IMU_BACKEND_FUSION
    REQUIRE(fabsf(uplink.pitch_vel + 0.4f) < 1e-5f);
#else
    REQUIRE(fabsf(uplink.pitch_vel - 0.35f) < 1e-5f);
#endif
    REQUIRE(uplink.bullet_speed == 30.0f && uplink.bullet_count == 0u);
}

// 上行 1 表示可以接管。等收到下行才报 1 会让两边同时等待。
static void UplinkTest(void)
{
    for (int i = -6; i <= 6; ++i)
    for (int j = -5; j <= 5; ++j)
    {
        MakeAttitude((float)i * 0.49f, (float)i * 0.20f, (float)j * 0.12f);
        ExpectUplink(0u); // 分开改变三个角度，不让单轴测试掩盖投影误差。
        for (unsigned k = 0; k < 4u; ++k) ins.q[k] = -ins.q[k];
        ExpectUplink(0u); // q 和 −q 表示同一姿态，仍须原样回传。
    }
    MakeAttitude(3.14f, 0.2f, 0.4f);
    ExpectUplink(0u);
    Ready();
    ExpectUplink(0u); // 双下完成准备也没有运动许可。
    Switch(2u, 3u);
    Cycle(tick + 2u, tick + 2u);
    ExpectUplink(0u); // 仅手动云台。
    Switch(3u, 2u);
    Cycle(tick + 2u, tick + 2u);
    ExpectUplink(0u); // 仅底盘。
    Switch(3u, 3u);
    Cycle(tick + 2u, tick + 2u);
    REQUIRE(!vision_status.rx_count && selected_mode == ROBOT_CONTROL_MANUAL);
    ExpectUplink(1u); // 首个合法请求到来之前也要上报。
    permitted &= ~ROBOT_CONTROL_GIMBAL;
    ExpectUplink(0u); // 发送前许可被撤销，不能沿用上次组帧的模式。
    permitted = ROBOT_CONTROL_ALL;
    ++generation;
    ExpectUplink(0u); // 即使此刻仍有许可，旧代际也不能被当成新的工作档。
    MakeAttitude(-3.14f, 0.2f, 0.4f);
    Switch(1u, 3u);
    Cycle(tick + 2u, tick + 2u);
    ExpectUplink(1u); // 切进旋转档，偏航角跨圈也不应生成速度尖峰。
    VisualFrame(1u);
    Cycle(tick + 10u, tick + 10u);
    RequireTrackingOnly();
    ExpectUplink(1u);
    tick += 6u;
    ins.timestamp_ms = tick;
    ExpectUplink(0u); // IMU 仍新鲜，但运动发布已经过期。
    const unsigned before = sent;
    ins.valid = 0u;
    CommissioningIntegratedVisionSend();
    ins.valid = 1u;
    ins.timestamp_ms = tick - 6u;
    CommissioningIntegratedVisionSend();
    MakeAttitude(0.0f, 1.57079632679f, 0.0f); // 中间轴在奇异位置，偏航变化率没有唯一解。
    CommissioningIntegratedVisionSend();
    MakeAttitude(0.0f, 0.0f, 0.0f);
    ins.q[0] = 0.0f;
    CommissioningIntegratedVisionSend();
    ins.q[0] = 1.0f;
    ins.gyro_rad_s[Y] = NAN;
    CommissioningIntegratedVisionSend();
    REQUIRE(sent == before && prepared == before); // 既不发零四元数，也不重发旧帧。
    MakeAttitude(0.0f, 0.0f, 0.0f);
    RobotStopCommissioningIntegratedCommand();
    ExpectUplink(0u);
}

// 两种非零模式都走实际云台话题。切回手动时，不能把旧参考速度留给遥控。
static void TrajectoryCommandTest(uint8_t tracking_mode)
{
    const float d = 57.295779513f; // 线协议是弧度，话题是度。
    tick = UINT32_MAX - 1040u; // 首个跟踪帧在毫秒回绕前收到，20 ms 检查在回绕后执行。
    Ready();
    Switch(3u, 3u);
    Cycle(tick + 2u, tick + 2u);
    VisualFrame(tracking_mode);
    vision_frame.yaw = 0.001f;
    vision_frame.pitch = -0.001f;
    vision_frame.yaw_vel = 0.2f;
    vision_frame.yaw_acc = -2.5f;
    vision_frame.pitch_vel = -0.3f;
    vision_frame.pitch_acc = 1.7f;
    Cycle(tick + 10u, tick + 10u);
    RequireTrackingOnly();
    REQUIRE(last_aim.trajectory_axes == 0u);
    REQUIRE(last_aim.yaw_vel == 0.0f && last_aim.pitch_acc == 0.0f); // 切源先以实测姿态建起点。
    Cycle(tick + 2u, tick + 2u);
    RequireTrackingOnly();
    REQUIRE(last_aim.trajectory_axes == (GIMBAL_TRAJECTORY_YAW | GIMBAL_TRAJECTORY_PITCH));
    REQUIRE(fabsf(last_aim.yaw_vel - 0.2f * d) < 0.0001f);
    REQUIRE(fabsf(last_aim.yaw_acc + 2.5f * d) < 0.0001f);
    REQUIRE(fabsf(last_aim.pitch_vel + 0.3f * d) < 0.0001f);
    REQUIRE(fabsf(last_aim.pitch_acc - 1.7f * d) < 0.0001f); // 这里仍沿 IMU 正向，后级才换轴。
    Cycle(tick + 18u, tick + 18u);
    REQUIRE(last_aim.pitch_acc != 0.0f && last_source == tick - 20u);
    Cycle(tick + 1u, tick + 1u);
    RequireTrackingOnly(); // 21 ms 仍可用角度，不能把最后一帧的速度一直用到 50 ms。
    REQUIRE(!last_aim.trajectory_axes);
    REQUIRE(last_aim.yaw_vel == 0.0f && last_aim.pitch_vel == 0.0f);
    REQUIRE(last_aim.yaw_acc == 0.0f && last_aim.pitch_acc == 0.0f);
    VisualFrame(tracking_mode);
    vision_frame.pitch = -0.001f;
    Cycle(tick + 10u, tick + 10u);
    REQUIRE(last_aim.trajectory_axes == GIMBAL_TRAJECTORY_PITCH);
    REQUIRE(last_aim.yaw_vel == 0.0f && last_aim.pitch_vel < 0.0f); // 只有 yaw 的目标被限速。
    VisualFrame(tracking_mode);
    vision_frame.yaw = last_aim.yaw / d;
    Cycle(tick + 10u, tick + 10u);
    REQUIRE(last_aim.trajectory_axes == GIMBAL_TRAJECTORY_YAW);
    REQUIRE(last_aim.yaw_acc < 0.0f && last_aim.pitch_acc == 0.0f); // 只有 pitch 的目标被限速。
    VisualFrame(tracking_mode);
    vision_frame.yaw = last_aim.yaw / d;
    vision_frame.pitch = last_aim.pitch / d;
    vision_frame.yaw_vel = vision_frame.yaw_acc = 0.0f;
    vision_frame.pitch_vel = vision_frame.pitch_acc = 0.0f;
    Cycle(tick + 10u, tick + 10u);
    REQUIRE(last_aim.trajectory_axes == (GIMBAL_TRAJECTORY_YAW | GIMBAL_TRAJECTORY_PITCH)); // 静止的零导数仍然有效。
    ins.pitch_rad = -26.0f / d;
    VisualFrame(tracking_mode);
    vision_frame.pitch_vel = 0.4f;
    Cycle(tick + 10u, tick + 10u);
    RequireTrackingOnly();
    REQUIRE(last_aim.trajectory_axes == 0u && last_aim.pitch_vel == 0.0f); // 上限外只允许角度回程。
    ins.pitch_rad = 0.0f;
    VisualFrame(0u);
    Cycle(tick + 10u, tick + 10u);
    REQUIRE(selected_mode == ROBOT_CONTROL_MANUAL && !last_aim.pitch_sampled && !last_aim.trajectory_axes);
    REQUIRE(last_aim.yaw_vel == 0.0f && last_aim.pitch_vel == 0.0f);
    REQUIRE(last_aim.yaw_acc == 0.0f && last_aim.pitch_acc == 0.0f);

    // 继续刷新遥控，视觉只来一帧，单独验证两种期限。
    VisualFrame(tracking_mode);
    vision_frame.yaw = vision_frame.pitch = 0.0f;
    vision_frame.pitch_acc = 1.0f;
    Cycle(tick + 10u, tick + 10u);
    for (unsigned n = 1u; n <= 5u; ++n)
    {
        Cycle(tick + 10u, tick + 10u);
        RequireTrackingOnly();
        REQUIRE((last_aim.pitch_acc != 0.0f) == (n <= 2u)); // 20 ms 仍有效，50 ms 仅保留角度。
    }
    Cycle(tick + 1u, tick + 1u);
    REQUIRE(selected_mode == ROBOT_CONTROL_MANUAL && !last_aim.pitch_sampled && !last_aim.trajectory_axes);
    VisualFrame(tracking_mode);
    vision_frame.pitch_acc = NAN; // 已解码的缓存异常也要整帧拒绝，不能重新使用上一帧。
    Cycle(tick + 10u, tick + 10u);
    REQUIRE(selected_mode == ROBOT_CONTROL_MANUAL && !last_aim.trajectory_axes && last_aim.pitch_acc == 0.0f);
}

// 只在两个主机测试间传递内部云台话题，不拼 SP 串口帧。两种模式只换编号，不换角度。
static void ExportTrackingTopic(void)
{
    Ready();
    Switch(3u, 3u);
    Cycle(tick + 2u, tick + 2u);
    for (unsigned sample = 0u; sample < 5u; ++sample) // 零输入对照，然后每次只改变一个导数。
    for (uint8_t mode = 1u; mode <= 2u; ++mode)
    {
        VisualFrame(mode);
        vision_status.last_rx_ms = tick + 2u;
        vision_frame.yaw = vision_frame.pitch = 0.0f;
        vision_frame.yaw_vel = sample == 1u ? 0.05f : 0.0f; // IMU 方向，rad/s。
        vision_frame.yaw_acc = sample == 2u ? 1.0f : 0.0f; // rad/s²。
        vision_frame.pitch_vel = sample == 3u ? 0.05f : 0.0f;
        vision_frame.pitch_acc = sample == 4u ? 1.0f : 0.0f;
        Cycle(tick + 2u, tick + 2u);
        RequireTrackingOnly();
        if (sample == 0u && mode == 1u)
        {
            REQUIRE(!last_aim.trajectory_axes); // 只有初次切入视觉才需要建立起点。
            Cycle(tick + 2u, tick + 2u);
            RequireTrackingOnly();
        }
        REQUIRE(last_aim.trajectory_axes == (GIMBAL_TRAJECTORY_YAW | GIMBAL_TRAJECTORY_PITCH));
        REQUIRE(last_aim.gimbal_mode == GIMBAL_GYRO_MODE && last_aim.pitch_sampled == 1u);
        REQUIRE(last_source == vision_status.last_rx_ms && last_aim.safety_generation == generation);
        // 九位有效数字可让单精度话题值在接收端往返还原，避免依赖两个测试的结构体填充。
        printf("%u %u %u %u %u %.9g %.9g %.9g %.9g %.9g %.9g\n",
               sample, (unsigned)mode, (unsigned)(tick - last_source),
               (unsigned)last_aim.safety_generation, (unsigned)last_aim.trajectory_axes,
               last_aim.yaw, last_aim.pitch, last_aim.yaw_vel, last_aim.yaw_acc,
               last_aim.pitch_vel, last_aim.pitch_acc);
    }
}

// 右上持续不动时，切回人工只能恢复运动，不能把旧拨杆位置当作新发射请求。
static void ManualReleaseTest(void)
{
    const uint8_t left[] = {3u, 1u}; // 跟随、小陀螺都保留原来的遥控运动档。
    for (unsigned i = 0u; i < 2u; ++i)
    for (uint8_t mode = 1u; mode <= 2u; ++mode) // 只改输入替身，不生成串口帧。
    for (unsigned cause = 0u; cause < 4u; ++cause)
    {
        Ready();
        Switch(left[i], 1u);
        Cycle(tick + 10u, tick + 10u);
        REQUIRE(queued[0] && queued[1] && !shooter_on && !shooter_running); // 右上仍可运动，不靠总失能通过。
        VisualFrame(mode);
        Cycle(tick + 10u, tick + 10u);
        REQUIRE(selected_mode == ROBOT_CONTROL_ASSIST && queued[0] && queued[1]);
        RequireTrackingOnly();
        const unsigned before = shooter_steps;
        switch (cause)
        {
        case 0u: VisualFrame(0u); break; // 显式交回。
        case 1u: vision_status.online = 0u; break; // 断线。
        case 2u: vision_status.last_rx_ms = tick - 41u; break; // 下一拍已经过去 51 ms。
        default: VisualFrame(mode); vision_frame.pitch = 1.0f; break; // 有限但越过行程的角度被拒绝。
        }
        for (unsigned n = 0u; n < 8u; ++n) // 持续右上，等过视觉的 50 ms 期限。
        {
            Cycle(tick + 10u, tick + 10u);
            REQUIRE(selected_mode == ROBOT_CONTROL_MANUAL && !last_aim.pitch_sampled);
            REQUIRE(queued[0] && queued[1] && selected_functions == (ROBOT_CONTROL_CHASSIS | ROBOT_CONTROL_GIMBAL));
            REQUIRE(!fire_request && !shooter_on && !shooter_running && shooter_steps == before);
        }
        Switch(left[i], 3u);
        Cycle(tick + 10u, tick + 10u);
        REQUIRE(!shooter_running && !shooter_on); // 非发射档本身不能申请驱动。
        Switch(left[i], 1u);
        Cycle(tick + 10u, tick + 10u);
        REQUIRE(!shooter_on && !shooter_running && shooter_steps == before); // 重新拨到右上也不会发射。
    }
    Switch(2u, 2u);
    Cycle(tick + 10u, tick + 10u);
    REQUIRE(!selected_functions && !shooter_running && !queued[0] && !queued[1]);
}
// 跟踪请求可以先于运动档生效；发射禁止不能依赖这拍是否已发布云台目标。
static void TrackingGuardEdges(void)
{
    Ready();
    Switch(3u, 1u);
    VisualFrame(1u);
    Cycle(tick + 10u, tick + 10u);
    REQUIRE(!integrated_vision_selected_diag && !shooter_running); // 切入联动档，等下一帧才采用角度。
    REQUIRE(selected_functions == (ROBOT_CONTROL_CHASSIS | ROBOT_CONTROL_GIMBAL));
    Switch(3u, 3u);
    VisualFrame(1u);
    Cycle(tick + 10u, tick + 10u);
    RequireTrackingOnly();
    VisualFrame(0u);
    vision_status.last_rx_ms = tick + 2u;
    RunWithCurrentRadio(tick + 2u, tick + 2u); // 在同一个遥控数据期限内完成视觉释放。
    Switch(3u, 1u);
    Cycle(tick + 10u, tick + 10u);
    REQUIRE(!shooter_running && !(selected_functions & ROBOT_CONTROL_SHOOTER));
    Switch(2u, 1u);
    VisualFrame(1u);
    Cycle(tick + 10u, tick + 10u);
    REQUIRE(!selected_functions && !shooter_running); // 左下右上在跟踪版不输出。
    Switch(3u, 3u);
    VisualFrame(0u);
    Cycle(tick + 10u, tick + 10u);
    Switch(3u, 1u);
    const unsigned before = shooter_steps;
    VisualFrame(1u);
    VisualFrame(0u); // 同一轮 USB 派发含跟踪和释放，缓存只剩释放帧。
    Cycle(tick + 10u, tick + 10u);
    REQUIRE(!integrated_vision_selected_diag && shooter_steps == before && !shooter_running);
    // 同一批里最后一份有效请求是 2，两次读缓存都只能得到跟踪。
    for (uint8_t stop = 0; stop <= 1u; ++stop)
    {
        VisualFrame(2u);
        Cycle(tick + 10u, tick + 10u);
        RequireTrackingOnly();
        VisualFrame(stop);
        VisualFrame(2u);
        for (unsigned n = 0; n < 2u; ++n)
        {
            Cycle(tick + 10u, tick + 10u);
            REQUIRE(queued[0] && queued[1] && integrated_vision_selected_diag);
            REQUIRE(!shooter_running && !fire_request && !(selected_functions & ROBOT_CONTROL_SHOOTER));
        }
    }
    Switch(3u, 3u);
    Cycle(tick + 10u, tick + 10u);
    Switch(3u, 1u);
    VisualFrame(2u);
    inject_mode1_on_irq_save = 1u;
    Cycle(tick + 10u, tick + 10u); // 即使 2 和 1 同义，提交前换帧也必须丢掉旧计算。
    REQUIRE(!inject_mode1_on_irq_save && !shooter_running && shooter_steps == before);
    REQUIRE((sentry_pitch_stage.flags & SP_REVOKED) && !pubs);
    VisualFrame(0u);
    Cycle(tick + 10u, tick + 10u);
    REQUIRE(!shooter_on && !(selected_functions & ROBOT_CONTROL_SHOOTER)); // 被撤销的那拍也不能留下右上请求。
    Switch(2u, 2u);
    Cycle(tick + 10u, tick + 10u);
    REQUIRE(!selected_functions && !shooter_running);
}
// 从九档逐一切向另外九档，全程都有新跟踪帧。按开关表给出预期运动，发射一律不参与。
static void TrackingSwitchTest(uint8_t tracking_mode)
{
    const uint32_t both = ROBOT_CONTROL_CHASSIS | ROBOT_CONTROL_GIMBAL;
    const uint32_t expected[3][3] = {
        {both, both, both},                 // 左上：小陀螺。
        {0u, 0u, ROBOT_CONTROL_GIMBAL},     // 左下：仅发射档被禁止，双下卸力，右中手动云台。
        {both, ROBOT_CONTROL_CHASSIS, both} // 左中：跟随或手动底盘。
    };
    Ready();
    const unsigned calls = shooter_steps;
    permitted = both; // 模拟发射机构无反馈，跟踪不应依赖它。
    for (unsigned pair = 0; pair < 81u; ++pair)
    {
        for (unsigned n = 0; n < 2u; ++n)
        {
            const unsigned slot = n == 0u ? pair / 9u : pair % 9u;
            const unsigned left = slot / 3u, right = slot % 3u; // 表下标从 0 开始，开关值从 1 开始。
            Switch(left + 1u, right + 1u);
            for (unsigned k = 0; k < 2u; ++k)
            {
                VisualFrame(tracking_mode);
                Cycle(tick + 10u, tick + 10u);
                REQUIRE(selected_functions == expected[left][right]);
                REQUIRE(queued[0] == !!(selected_functions & ROBOT_CONTROL_CHASSIS));
                REQUIRE(queued[1] == !!(selected_functions & ROBOT_CONTROL_GIMBAL));
                REQUIRE(!shooter_running && !fire_request && shooter_steps == calls);
                if (k == 1u) // 运动档改变时第一帧只用于分隔旧目标，第二帧才要求接管。
                    REQUIRE(!!integrated_vision_selected_diag == (expected[left][right] == both));
            }
        }
    }
    permitted = ROBOT_CONTROL_ALL;
    Switch(2u, 2u);
    VisualFrame(0u);
    Cycle(tick + 10u, tick + 10u);
    REQUIRE(!selected_functions && !shooter_running);
}
// 人工和视觉共用同一组运动功能。即使误取旧版许可，也不能继续发布本拍目标。
static void RejectOldPermitTest(void)
{
    for (unsigned when = 1u; when <= 2u; ++when)
    {
        Ready();
        Switch(3u, 1u);
        Cycle(tick + 10u, tick + 10u);
        VisualFrame(2u);
        Cycle(tick + 10u, tick + 10u);
        RequireTrackingOnly();
        permit_reads = 0u;
        unexpected_permit = when;
        Cycle(tick + 2u, tick + 2u);
        REQUIRE(permit_reads == when && !requested_enable && !queued[0] && !queued[1]);
        REQUIRE(!pubs && !shooter_running);
        unexpected_permit = 0u;
    }
}

static void VisualTakeoverTest(void)
{
 Ready();Switch(3u,3u);Cycle(tick+10u,tick+10u); // 入工作档先丢弃旧帧。
#if defined(MC02_HOST_SENTINEL_PITCH)
 // 视觉和手动共用车型的 pitch 软件行程；用物理角换算成 IMU 方向。
 const float rad_per_deg = 0.01745329252f;
 REQUIRE(shooter_steps == 0u);
 VisualFrame(1u);
 vision_frame.pitch = -11.0f * rad_per_deg; // 原视觉上界之外，接入后应能接管。
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(selected_mode == ROBOT_CONTROL_ASSIST && integrated_vision_selected_diag);
 VisualFrame(1u);
 vision_frame.pitch = 26.0f * rad_per_deg; // 原视觉下界之外，接入后同样能接管。
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(selected_mode == ROBOT_CONTROL_ASSIST && integrated_vision_selected_diag);
 VisualFrame(1u);
 vision_frame.pitch = -25.0f * rad_per_deg; // 新软件行程的上端点仍然允许。
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(selected_mode == ROBOT_CONTROL_ASSIST);
 VisualFrame(1u);
 vision_frame.pitch = -25.01f * rad_per_deg; // 越过端点后整帧拒绝，回到遥控来源。
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(selected_mode == ROBOT_CONTROL_MANUAL && !integrated_vision_selected_diag && !shooter_running);
 VisualFrame(1u);
 vision_frame.pitch = 35.0f * rad_per_deg; // 下端点同样允许。
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(selected_mode == ROBOT_CONTROL_ASSIST);
 VisualFrame(1u);
 vision_frame.pitch = 35.01f * rad_per_deg;
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(selected_mode == ROBOT_CONTROL_MANUAL && !integrated_vision_selected_diag && !shooter_running);
 // 每次循环只构造内存数据，姿态和请求分别越界，不能把两种情况混为一谈。
 const unsigned steps_before_return = shooter_steps;
 ins.pitch_rad = -26.7f * rad_per_deg;
 VisualFrame(1u);
 vision_frame.pitch = -19.37f * rad_per_deg;
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(selected_mode == ROBOT_CONTROL_ASSIST && integrated_vision_selected_diag && queued[1]);
 REQUIRE(fabsf(last_aim.pitch + 25.0f) < 0.001f); // 首拍只限制实测起点，绝不发布 +26.7°。
 const uint32_t return_flags = SP_ABOVE | SP_INHIBIT | SP_LEGAL | SP_SELECTED | SP_PUBLISHED;
 REQUIRE((sentry_pitch_stage.flags & return_flags) == return_flags);
 REQUIRE(fabsf(sentry_pitch_stage.request_deg - 19.37f) < 0.001f);
 REQUIRE(fabsf(sentry_pitch_stage.decision_deg - 26.7f) < 0.001f);
 REQUIRE(fabsf(sentry_pitch_stage.published_deg - 25.0f) < 0.001f);
 REQUIRE(sentry_pitch_stage.rx_count == vision_status.rx_count);
 REQUIRE(sentry_pitch_stage.generation == last_aim.safety_generation);
 REQUIRE((sentry_pitch_stage.flags & (SP_TOPIC | SP_AFTER_GATE)) == (SP_TOPIC | SP_AFTER_GATE));
 REQUIRE(!(selected_functions & ROBOT_CONTROL_SHOOTER) && !shooter_running && !fire_request);
 const float held_yaw = last_aim.yaw;
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(fabsf(last_aim.pitch + 24.25f) < 0.001f && last_aim.yaw == held_yaw);
 VisualFrame(1u);
 vision_frame.pitch = -19.37f * rad_per_deg;
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(fabsf(last_aim.pitch + 23.50f) < 0.001f); // 有新帧也不能反复从上限起步。
 VisualFrame(1u);
 vision_frame.pitch = -24.8f * rad_per_deg;
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(fabsf(last_aim.pitch + 23.50f) < 0.001f); // 仍越界时，目标不能朝上再走。
 ins.pitch_rad = -24.5f * rad_per_deg;
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(integrated_vision_selected_diag && !(selected_functions & ROBOT_CONTROL_SHOOTER));
 REQUIRE(shooter_steps == steps_before_return && !shooter_running && !fire_request);
 VisualFrame(0u);
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(!integrated_vision_selected_diag && !shooter_running);
 ins.pitch_rad = -26.0f * rad_per_deg;
 Switch(3u, 1u);
 VisualFrame(1u);
 vision_frame.pitch = -26.1f * rad_per_deg;
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(!integrated_vision_selected_diag && !shooter_running && !fire_request);
 REQUIRE(!(selected_functions & ROBOT_CONTROL_SHOOTER) && (sentry_pitch_stage.flags & SP_INHIBIT));
 Switch(3u, 3u);
 VisualFrame(1u);
 vision_status.last_rx_ms -= 51u;
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(!integrated_vision_selected_diag && !shooter_running); // 已过期的向内指令同样不能用。
 VisualFrame(1u);
 vision_frame.pitch = NAN;
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(!integrated_vision_selected_diag && !shooter_running);
 VisualFrame(1u);
 vision_frame.pitch = -25.01f * rad_per_deg;
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(!integrated_vision_selected_diag && !shooter_running); // 越界请求不能截断后冒充合法输入。
 VisualFrame(1u);
 vision_frame.pitch = -25.0f * rad_per_deg;
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(!integrated_vision_selected_diag && !shooter_running); // 端点本身不是指向行程内部。
 ins.pitch_rad = 0.0f;
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(!integrated_vision_selected_diag); // 已拒绝的帧不会因为姿态变化复活。
 VisualFrame(0u);
 Cycle(tick + 10u, tick + 10u);
 ins.pitch_rad = 36.0f * rad_per_deg;
 VisualFrame(1u);
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(!integrated_vision_selected_diag && !shooter_running); // 不顺带修改下端策略。
 ins.pitch_rad = 0.0f;
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(selected_mode == ROBOT_CONTROL_MANUAL && !shooter_running);
 VisualFrame(1u);
 Cycle(tick + 10u, tick + 10u);
 REQUIRE(selected_mode == ROBOT_CONTROL_ASSIST && integrated_vision_selected_diag);
#endif
 VisualFrame(1u);Cycle(tick+10u,tick+10u);
 RequireTrackingOnly();
 REQUIRE(!fire_request);
 VisualFrame(1u);inject_mode0_on_irq_save=1u;const unsigned old_revokes=revokes;
 Cycle(tick+10u,tick+10u);
 REQUIRE(!inject_mode0_on_irq_save && revokes>old_revokes && !pubs && !queued[0] && !queued[1] && !shooter_running);
 REQUIRE((sentry_pitch_stage.flags & SP_REVOKED) && !(sentry_pitch_stage.flags & SP_PUBLISHED));
 VisualFrame(1u);Cycle(tick+10u,tick+10u);REQUIRE(selected_mode==ROBOT_CONTROL_ASSIST);
 VisualFrame(2u);Cycle(tick+10u,tick+10u);
 RequireTrackingOnly();
 VisualFrame(1u);Cycle(tick+10u,tick+10u);
 RequireTrackingOnly();
 VisualFrame(0u);Cycle(tick+10u,tick+10u);
 REQUIRE(selected_mode==ROBOT_CONTROL_MANUAL && integrated_vision_selected_diag==0u && !shooter_running);
 REQUIRE(queued[1] && !last_aim.pitch_sampled); // 释放当拍回到人工，不从已缓存的角度判断来源。
 VisualFrame(1u);Cycle(tick+10u,tick+10u);REQUIRE(integrated_vision_selected_diag==1u);
 vision_status.online=0u;Cycle(tick+10u,tick+10u);
 REQUIRE(selected_mode==ROBOT_CONTROL_MANUAL && !shooter_running); // 断线回人工，不保留视觉导数。
 REQUIRE(queued[1] && !last_aim.pitch_sampled);
 Switch(3u,1u);Cycle(tick+10u,tick+10u); // 跟踪版的右上档不叠加发射。
 VisualFrame(1u);Cycle(tick+10u,tick+10u);
 RequireTrackingOnly(); // 右开关仍在上，手动请求也不得旁路。
 VisualFrame(0u);Cycle(tick+10u,tick+10u);
 REQUIRE(selected_mode == ROBOT_CONTROL_MANUAL && !integrated_vision_selected_diag);
 REQUIRE(!shooter_on && !shooter_running && !(selected_functions & ROBOT_CONTROL_SHOOTER));
 VisualFrame(1u);Switch(2u,3u);Cycle(tick+10u,tick+10u);
 REQUIRE(!integrated_vision_selected_diag && !queued[0] && queued[1] && !shooter_running);
 // 切档后新收到的帧也不能在调试档抢走控制，或恢复上个档位的摩擦轮请求。
 const unsigned old_steps = shooter_steps;
 for (uint8_t mode = 0u; mode <= 2u; ++mode)
 {
     VisualFrame(mode); // 只改主机测试桩内存，不连接串口。
     Cycle(tick+10u,tick+10u);
     REQUIRE(selected_mode == ROBOT_CONTROL_MANUAL && !integrated_vision_selected_diag);
     REQUIRE(selected_functions == ROBOT_CONTROL_GIMBAL && pubs == 1u && !queued[0] && queued[1]);
     REQUIRE(!fire_request && !shooter_running && shooter_steps == old_steps);
     REQUIRE(!last_aim.pitch_sampled); // 仅云台档即使接收缓存里有角度，来源仍是人工。
 }
 Switch(3u,3u);
 Cycle(tick+10u,tick+10u);
 REQUIRE(!integrated_vision_selected_diag && !shooter_running); // 离开调试档也不复用旧帧。
 Switch(2u,2u);
 Cycle(tick+10u,tick+10u);
 REQUIRE(!selected_functions && !queued[0] && !queued[1] && !shooter_running);
}
#endif
#if defined(MC02_HOST_SENTINEL_PITCH)
// 从同一份哨兵配置建立控制器，避免人工、离散目标和限位测试悄悄使用不同配平。
static GimbalPitchConfig_s HostPitchConfig(void)
{
    const Gimbal_Pitch_Control_s *p = &gimbal.pitch_control;
    return (GimbalPitchConfig_s){
        .min_deg = gimbal.gimbal_offset.pitch_min_angle, // 真实车型的物理行程下限。
        .max_deg = gimbal.gimbal_offset.pitch_max_angle, // 物理抬头为正。
        .torque_limit = p->torque_limit, // 加配平后仍受这个总上限限制。
        .gravity_gain = p->gravity_gain,
        .gravity_offset = p->gravity_offset,
        .angle_pid = p->angle_pid,
        .speed_pid = p->speed_pid,
        .feedback_max_age_ms = p->feedback_max_age_ms,
        .smc_enabled = p->smc_enabled,
    };
}

// 只给主机控制器固定角度，不模拟机械运动。每个工况从失能开始，避免继承上一段滑模输出。
static float StaticPitchTorque(float goal_deg, float actual_deg)
{
    const float angle_rad = actual_deg * 0.01745329252f; // 反馈用弧度，目标接口用度。
    GimbalPitchSetTargetDeg(goal_deg);
    GimbalPitchSetEnabled(1u);
    uint32_t now = 1000u;
    REQUIRE(GimbalPitchUpdate(angle_rad, 0.0f, now, now) == 0.0f); // 首拍只建时间基准。
    float output = 0.0f;
    for (unsigned i = 0; i < 100u; ++i) // 以 2 ms 一拍运行 200 ms，让输出走完变化率限制。
    {
        now += 2u;
        output = GimbalPitchUpdate(angle_rad, 0.0f, now, now);
        REQUIRE(isfinite(output) && fabsf(output) <= 3.6f);
    }
    GimbalPitchSetEnabled(0u);
    REQUIRE(GimbalPitchUpdate(angle_rad, 0.0f, now, now) == 0.0f); // 失能当拍也要撤销配平。
    return output;
}

// 保持水平反馈，观察遥控上推后可持续提供的力矩；不把它当作真实机械运动。
static void ManualPitchTest(void)
{
    const Gimbal_Pitch_Control_s *p = &gimbal.pitch_control;
    const GimbalPitchConfig_s pitch = HostPitchConfig();
    REQUIRE(p->torque_limit == 3.6f && p->gravity_offset == 1.2f && p->gravity_gain == 0.0f);
    REQUIRE(gimbal.gimbal_offset.pitch_min_angle == -35.0f && gimbal.gimbal_offset.pitch_max_angle == 25.0f);
    REQUIRE(gimbal.pitch_sign == -1 && p->smc_enabled && GimbalPitchInit(&pitch));
    Ready();
    Switch(3u, 3u); // 跟随档，无视觉帧，右开关保持中位。
    Cycle(tick + 2u, tick + 2u);
    REQUIRE(queued[1] && last_aim.pitch == 0.0f && !last_aim.pitch_sampled);
    GimbalPitchSetTargetDeg(0.0f);
    GimbalPitchSetEnabled(1u);
    REQUIRE(GimbalPitchUpdate(0.0f, 0.0f, tick, tick) == 0.0f); // 使能首拍不出力。
    Cycle(tick + 2u, tick + 2u);
    const float hold = GimbalPitchUpdate(0.0f, 0.0f, tick, tick);
    radio.input.rc.rocker_l1 = 330; // 半幅上推一秒，足以越过旧版的 +10° 限制。
    float torque = 0.0f;
    for (unsigned i = 0; i < 500u; ++i)
    {
        Cycle(tick + 2u, tick + 2u);
        REQUIRE(queued[1] && selected_mode == ROBOT_CONTROL_MANUAL && !shooter_running);
        const float target = gimbal.pitch_sign * last_aim.pitch; // 话题为 IMU 方向，转回物理方向。
        REQUIRE(target >= 0.0f && target <= 25.0f);
        GimbalPitchSetTargetDeg(target);
        torque = GimbalPitchUpdate(0.0f, 0.0f, tick, tick);
        REQUIRE(isfinite(torque) && fabsf(torque) <= 3.6f);
    }
    printf("level hold=%.4f, upward target=%.3f deg, torque=%.4f\n",
           hold, gimbal.pitch_sign * last_aim.pitch, torque);
    REQUIRE(fabsf(hold - 1.2f) < 1e-5f); // 水平且无误差时只剩常值配平。
    REQUIRE(fabsf(torque - 3.4f) < 0.01f); // 目标 +25°、反馈固定 0° 时仍有向上力矩，且未触及上限。
    REQUIRE(fabsf(last_aim.pitch + 25.0f) < 1e-5f);
    Cycle(tick + 2u, tick + 2u);
    REQUIRE(GimbalPitchUpdate(0.0f, 0.0f, tick - 21u, tick) == 0.0f); // 只有反馈过期，计算间隔仍为 2 ms。
    REQUIRE(GimbalPitchUpdate(0.0f, 0.0f, tick, tick) == 0.0f); // 过期后不得重放支撑力矩。
    radio.input.rc.rocker_l1 = -660;
    Cycle(tick + 2u, tick + 2u);
    REQUIRE(last_aim.pitch > -25.0f); // 到界清掉向外速度，反向第一拍就离开上限。
    for (unsigned i = 0; i < 550u; ++i)
        Cycle(tick + 2u, tick + 2u);
    REQUIRE(queued[1] && fabsf(last_aim.pitch - 35.0f) < 1e-5f);
    Switch(2u, 2u); // 双下撤销所有输出，不能再用云台调试档验证停机。
    Cycle(tick + 2u, tick + 2u);
    REQUIRE(!queued[1] && !shooter_running);

    // 第三轮停留时的实测角。把目标设成同一角度，查出是否误加了随角度变化的前馈。
    const float holds_deg[] = {4.46f, -10.38f, 7.49f};
    for (unsigned i = 0; i < sizeof(holds_deg) / sizeof(holds_deg[0]); ++i)
        REQUIRE(fabsf(StaticPitchTorque(holds_deg[i], holds_deg[i]) - 1.2f) < 1e-5f);
    // 两端交叉输入只在主机上做。滑模先限制到 ±3.6，叠加配平后再限制总输出。
    REQUIRE(fabsf(StaticPitchTorque(25.0f, -35.0f) - 3.6f) < 1e-5f);
    REQUIRE(fabsf(StaticPitchTorque(-35.0f, 25.0f) + 2.4f) < 1e-5f);
}

// 只用主机里的命令发布和俯仰计算函数。固定反馈，检查每五拍才变化一次的目标。
static unsigned SampledPitchRamp(float direction, unsigned period_ms)
{
    const Gimbal_Pitch_Control_s *p = &gimbal.pitch_control;
    const GimbalPitchConfig_s pitch = HostPitchConfig();
    const float origin_deg = 0.938f;
    const float rad_per_deg = 0.01745329252f;
    REQUIRE(GimbalPitchInit(&pitch) && p->smc_enabled && gimbal.pitch_sign == -1);
    ins.pitch_rad = gimbal.pitch_sign * origin_deg * rad_per_deg;
    Ready();
    Switch(3u, 3u);
    Cycle(tick + 2u, tick + 2u); // 进入工作档，不能沿用旧来源的帧。
    float previous = 0.0f;
    float sum = 0.0f;
    unsigned opposite = 0u;
    for (unsigned ms = 2u; ms <= 1500u; ms += 2u)
    {
        // 前 200 ms 静止；匀速走 1 秒，然后保持同一个终点。
        const unsigned moving = ms <= 200u ? 0u : (ms < 1200u ? ms - 200u : 1000u);
        const unsigned sample = moving - moving % period_ms; // 保持最近一次已到的目标，不提前使用下一个点。
        const float desired = origin_deg + direction * 1.5f * (float)sample * 0.001f;
        if (ms == 2u || ms % period_ms == 0u)
        {
            VisualFrame(1u); // 仅用于内存替身选源，不能把这个模式当成实车禁火命令。
            vision_status.last_rx_ms = tick + 2u;
            vision_frame.pitch = gimbal.pitch_sign * desired * rad_per_deg;
        }
        Cycle(tick + 2u, tick + 2u);
        REQUIRE(queued[1] && selected_mode == ROBOT_CONTROL_ASSIST && !fire_request);
        const float goal = gimbal.pitch_sign * last_aim.pitch;
        REQUIRE(fabsf(goal - desired) < 0.0001f); // 排除先由上游改变目标造成的假改善。
        REQUIRE(last_aim.pitch_sampled == 1u);
        REQUIRE(GimbalPitchSetReferenceDeg(goal, last_aim.pitch_sampled));
        GimbalPitchSetEnabled(1u);
        const float value = GimbalPitchUpdate(origin_deg * rad_per_deg, 0.0f, tick, tick);
        REQUIRE(isfinite(value) && fabsf(value) <= p->torque_limit);
        if (ms == 2u)
            REQUIRE(value == 0.0f); // 建立时基，配平从下一拍开始。
        if (ms > 4u)
            REQUIRE(fabsf(value - previous) <= 0.06001f); // 原 30 单位每秒上限不变。
        previous = value;
        if (ms > 400u && ms <= 1200u)
        {
            const float correction = value - p->gravity_offset; // 只看额外校正，低头时总参考仍可能为正。
            sum += correction;
            if (direction * correction < 0.0f)
                ++opposite;
        }
    }
    REQUIRE(direction * (previous - p->gravity_offset) > 0.0f);
    REQUIRE(direction * sum / 400.0f > 0.1f); // 不允许把校正清零来绕开方向检查。
    printf("period=%u sign=%.0f opposite=%u/400 mean=%.7f\n", period_ms, direction, opposite, sum / 400.0f);
    GimbalPitchStop();
    REQUIRE(GimbalPitchUpdate(0.0f, 0.0f, tick, tick) == 0.0f);
    return opposite;
}

static void SampledPitchTest(void)
{
    unsigned wrong = SampledPitchRamp(-1.0f, 2u);
    wrong += SampledPitchRamp(1.0f, 2u);
    wrong += SampledPitchRamp(-1.0f, 10u);
    wrong += SampledPitchRamp(1.0f, 10u);
    REQUIRE(wrong == 0u); // 只对固定反馈、单向匀速的例子要求同向，实际运动时可能需要制动。
}

// 用视觉接管后的话题目标调用共享 pitch 控制器，确认配平和限幅不是另一套参数。
static void VisionPitchControllerTest(void)
{
    const GimbalPitchConfig_s pitch = HostPitchConfig();
    REQUIRE(GimbalPitchInit(&pitch));
    Ready();
    Switch(3u, 3u);
    Cycle(tick + 10u, tick + 10u);
    ins.pitch_rad = 0.0f;
    const float rad_per_deg = 0.01745329252f;
    for (unsigned i = 0; i < 40u; ++i) // 400 ms、75°/s 的视觉斜坡足以到物理抬头 20°。
    {
        VisualFrame(1u);
        vision_frame.pitch = -20.0f * rad_per_deg; // 物理抬头 20°，在旧视觉范围之外。
        Cycle(tick + 10u, tick + 10u);
    }
    REQUIRE(selected_mode == ROBOT_CONTROL_ASSIST);
    const float target_deg = gimbal.pitch_sign * last_aim.pitch; // 话题用 IMU 方向，换回物理抬头。
    REQUIRE(fabsf(target_deg - 20.0f) < 0.01f);
    // 区分“从高位下放”和“低到水平以下”。持续使用同一个控制来源，不允许每帧重新起步。
    ins.pitch_rad = -target_deg * rad_per_deg;
    float previous_deg = target_deg;
    for (unsigned i = 0; i < 32u; ++i)
    {
        VisualFrame(1u);
        vision_frame.pitch = 2.0f * rad_per_deg; // IMU +2° 对应物理 −2°。
        Cycle(tick + 10u, tick + 10u);
        const float current_deg = gimbal.pitch_sign * last_aim.pitch;
        REQUIRE(integrated_vision_selected_diag && queued[1]);
        REQUIRE(current_deg <= previous_deg && previous_deg - current_deg <= 0.751f);
        previous_deg = current_deg;
    }
    REQUIRE(fabsf(previous_deg + 2.0f) < 0.001f);
    REQUIRE(fabsf(StaticPitchTorque(target_deg, target_deg) - 1.2f) < 1e-5f); // 同一个 1.2 常值配平。
    REQUIRE(fabsf(StaticPitchTorque(25.0f, -35.0f) - 3.6f) < 1e-5f); // 总力矩上限仍是 3.6。

    // 控制器记录实际使用的限幅目标，区分首次建基准、重新计算和同一毫秒保持。
    GimbalPitchStop();
    GimbalPitchSetEnabled(1u);
    GimbalPitchSetTargetDeg(26.0f);
    SentryPitchBegin(100u);
    REQUIRE(GimbalPitchUpdate(0.0f, 0.0f, 100u, 100u) == 0.0f);
    REQUIRE(sentry_pitch_stage.flags == SP_INITIAL && fabsf(sentry_pitch_stage.goal_deg - 25.0f) < 1e-4f);
    SentryPitchFinish();
    SentryPitchBegin(102u);
    const float updated = GimbalPitchUpdate(0.0f, 0.0f, 102u, 102u);
    REQUIRE(sentry_pitch_stage.flags == SP_UPDATED && updated > 0.0f);
    SentryPitchFinish();
    SentryPitchBegin(102u);
    REQUIRE(GimbalPitchUpdate(0.0f, 0.0f, 102u, 102u) == updated);
    REQUIRE(sentry_pitch_stage.flags == SP_HELD);
    SentryPitchFinish();
}
#endif
// 从左下右上的旧请求直接切入调试档，只允许云台话题，不能保留底盘或发射驱动。
static void GimbalOnlyTest(void)
{
    const unsigned steps = shooter_steps;
    ins.yaw_total_rad = 0.2f;
    ins.pitch_rad = -0.1f;
    big_angle = 88u;
    radio.input.rc.rocker_r1 = 660; // 给足平移输入，验证不会顺带发布底盘命令。
    radio.input.rc.rocker_l_ = -330;
    radio.input.rc.rocker_l1 = 330;
    Switch(2u, 3u);
    Cycle(tick+10u,tick+10u);
    REQUIRE(requested_enable && selected_functions == ROBOT_CONTROL_GIMBAL);
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    REQUIRE(sentry_pitch_stage.flags & SP_GIMBAL_ONLY);
    REQUIRE(((sentry_pitch_stage.wire >> 22) & 3u) == 0u); // 旧两位不能把档号 4 存成新的许可。
    REQUIRE(((sentry_pitch_stage.wire >> 24) & 7u) == ROBOT_CONTROL_GIMBAL);
#endif
    REQUIRE(!shooter_running && !shooter_on && shooter_steps == steps);
    REQUIRE(pubs == 1u && !queued[0] && queued[1]);
    REQUIRE(fabsf(last_aim.yaw - gimbal.yaw_sign * 0.2f * 57.29578f) < 0.001f);
    REQUIRE(fabsf(last_aim.pitch + 0.1f * 57.29578f) < 0.001f); // 入档从实测角开始。
    const Gimbal_Ctrl_Cmd_s first = last_aim;
    Cycle(tick+10u,tick+10u);
    REQUIRE(last_aim.yaw > first.yaw && last_aim.pitch < first.pitch);
    REQUIRE(pubs == 1u && !queued[0] && queued[1] && !shooter_running);
    // 只授予云台时仍可工作；若恰好只有底盘许可，不得借用。
    permitted = ROBOT_CONTROL_GIMBAL;
    Cycle(tick+10u,tick+10u);
    REQUIRE(pubs == 1u && !queued[0] && queued[1]);
    permitted = ROBOT_CONTROL_CHASSIS;
    Cycle(tick+10u,tick+10u);
    REQUIRE(!pubs && !queued[0] && !queued[1]);
    permitted = ROBOT_CONTROL_ALL;
    Cycle(tick+10u,tick+10u);
    REQUIRE(queued[1] && fabsf(last_aim.pitch - first.pitch) < 0.001f);
    ins.valid = 0u;
    Cycle(tick+10u,tick+10u);
    REQUIRE(!pubs && !queued[0] && !queued[1]); // 姿态失效不能保留上拍目标。
    ins.valid = 1u;
    Cycle(tick+10u,tick+10u);
    REQUIRE(queued[1]);
    Switch(2u, 2u);
    Cycle(tick+10u,tick+10u);
    REQUIRE(!pubs && !selected_functions && !queued[0] && !queued[1] && !shooter_running);
    ins.yaw_total_rad = ins.pitch_rad = 0.0f;
    radio.input.rc.rocker_l_ = radio.input.rc.rocker_l1 = radio.input.rc.rocker_r1 = 0;
    Switch(2u, 3u);
    Cycle(tick+10u,tick+10u);
    REQUIRE(!queued[0] && queued[1]); // 下一拍模拟正在调试时断线。
}

// 只在主机内存中遍历九档之间的 81 种切换，逐拍检查发布者和留在队列里的目标。
static void ManualTransitionsTest(void)
{
    Ready();
    for (unsigned from = 0; from < 9; ++from)
    {
        for (unsigned to = 0; to < 9; ++to)
        {
            // 先回双下清除前一用例的驱动和制动请求，再建立本次起始档。
            Switch(2u, 2u);
            Cycle(tick+10u,tick+10u);
            REQUIRE(!selected_functions && !pubs && !queued[0] && !queued[1] && !shooter_running);
            Switch(1u + from / 3u, 1u + from % 3u);
            Cycle(tick+10u,tick+10u);
            const unsigned left = 1u + to / 3u;
            const unsigned right = 1u + to % 3u;
            Switch(left, right);
            Cycle(tick+10u,tick+10u);
            const unsigned base_on = left != 2u;
            const unsigned aim_on = left == 1u || (left == 2u ? right == 3u : right != 2u);
            REQUIRE(queued[0] == base_on && queued[1] == aim_on && pubs == base_on + aim_on);
            REQUIRE(!!(selected_functions & ROBOT_CONTROL_CHASSIS) == base_on);
            REQUIRE(!!(selected_functions & ROBOT_CONTROL_GIMBAL) == aim_on);
            if (left == 2u && right != 1u) // 双下和仅云台都禁止延续上一档发射驱动，包括制动。
                REQUIRE(!(selected_functions & ROBOT_CONTROL_SHOOTER) && !shooter_running);
        }
    }
    Switch(2u, 2u);
    Cycle(tick+10u,tick+10u);
    REQUIRE(!selected_functions && !queued[0] && !queued[1]);
}

int main(int argc, char **argv)
{
 for(unsigned i=0u;i<STD_CMD_AXIS_COUNT;++i){map.remote_map.axis[i].input_limit=660.0f;map.keyboard_map.axis[i].input_limit=1.0f;}
 map.remote_map.axis[STD_CMD_VX]=(StdCmdAxisMap_t){660.0f,1.0f/660.0f,1.0f};
 map.remote_map.axis[STD_CMD_VY]=(StdCmdAxisMap_t){660.0f,-1.0f/660.0f,1.0f};
 map.remote_map.axis[STD_CMD_WZ]=(StdCmdAxisMap_t){660.0f,-1.57f/660.0f,1.57f};
 map.remote_axis[STD_CMD_VX]=STD_CMD_RC_RIGHT_Y;map.remote_axis[STD_CMD_VY]=STD_CMD_RC_RIGHT_X;map.remote_axis[STD_CMD_WZ]=STD_CMD_RC_LEFT_X;
 map.remote_map.max_age_ms=100u;map.keyboard_map.max_age_ms=100u;
 map.remote_map.allowed_frames=1u<<STD_CMD_FRAME_CHASSIS;map.keyboard_map.allowed_frames=1u<<STD_CMD_FRAME_CHASSIS;
 map.remote_frame=STD_CMD_FRAME_CHASSIS;map.keyboard_frame=STD_CMD_FRAME_CHASSIS;
 manual=(RobotManualInputConfig_s){.map=&map,.max_dt_ms=20u,.commissioning_linear_accel_m_s2=1.5f,.commissioning_angular_accel_rad_s2=1.57f};
#if defined(MC02_HOST_SENTINEL_PITCH)
 gimbal=SentinelConfigInit()->gimbal_param; // 不用测试中手填的行程掩盖综合固件的配置错误。
#else
 (void)argc;(void)argv;
 gimbal.gimbal_offset.pitch_min_angle=-35.0f;gimbal.gimbal_offset.pitch_max_angle=25.0f;gimbal.gimbal_offset.yaw_offset=88.24f;
 gimbal.pitch_sign=-1;gimbal.yaw_sign=1;gimbal.big_yaw_sign=1;gimbal.directions_confirmed=1u;
#endif
 radio.remote_online=1u;ins.valid=1u;ins.sequence=1u;REQUIRE(CommissioningIntegratedCmdInit(&manual));
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
 if(argc==2 && strcmp(argv[1],"trajectory")==0){TrajectoryCommandTest(1u);return 0;}
 if(argc==2 && strcmp(argv[1],"tracking-two")==0){TrajectoryCommandTest(2u);return 0;}
 if(argc==2 && strcmp(argv[1],"tracking-topic")==0){ExportTrackingTopic();return 0;}
 if(argc==2 && strcmp(argv[1],"no-fire")==0){RejectOldPermitTest();return 0;}
 if(argc==2 && strcmp(argv[1],"uplink")==0){UplinkTest();return 0;}
#endif
#if defined(MC02_HOST_SENTINEL_PITCH)
 if(argc==2 && strcmp(argv[1],"pitch")==0){ManualPitchTest();return 0;}
 if(argc==2 && strcmp(argv[1],"sampled-pitch")==0){SampledPitchTest();return 0;}
#endif
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
 const uint8_t manual_fire = 0u;
#else
 const uint8_t manual_fire = 1u; // 对照原人工整车版，不能把两个构建的开关表混为一谈。
#endif
 Switch(1u,1u);Cycle(tick+10u,tick+10u);REQUIRE(!requested_enable && !shooter_running && !pubs && !enables);
 Ready();REQUIRE(enables==1u && !gestures_calls);
 Switch(3u,2u);radio.input.rc.rocker_l_=-330;radio.input.rc.rocker_r1=330;
 Cycle(tick+10u,tick+10u);Cycle(tick+10u,tick+10u); // 第一拍建目标，下一拍必须采用车型给出的角加速度。
 REQUIRE(fabsf(last_chassis.wz-manual.commissioning_angular_accel_rad_s2*0.01f*57.2957795f)<0.001f);
 for(unsigned i=0u;i<100u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(queued[0] && !queued[1] && last_chassis.wz>40.0f && !shooter_on); // 底盘模式只发布底盘，左水平手动自转。
 Switch(3u,3u);radio.input.rc.rocker_l_=0;radio.input.rc.rocker_l1=330;big_angle=118u;
 for(unsigned i=0u;i<100u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(queued[0] && queued[1] && last_chassis.wz>80.0f && last_aim.pitch<0.0f && !shooter_on);
 Switch(3u,1u);Cycle(tick+10u,tick+10u);REQUIRE(queued[0] && queued[1] && shooter_on == manual_fire);
 Switch(1u,1u);radio.input.rc.rocker_l1=0;
 for(unsigned i=0u;i<200u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(last_chassis.wz>179.0f && fabsf(last_chassis.vx)<0.01f && last_chassis.vy< -490.0f && shooter_on == manual_fire); // 枪口正90度时前推变成底盘左移。
 Switch(2u,1u);Cycle(tick+10u,tick+10u);REQUIRE(!queued[0] && !queued[1] && shooter_on == manual_fire);
 GimbalOnlyTest();
 radio.remote_online=0u;Cycle(tick+10u,tick+10u);REQUIRE(latched && !requested_enable && !shooter_running);
 REQUIRE(!queued[0] && !queued[1]);
 radio.remote_online=1u;Switch(2u,3u);Cycle(tick+10u,tick+10u);REQUIRE(!latched && !requested_enable);
 for(unsigned i=0u;i<120u;++i){Cycle(tick+10u,tick+10u);}
 REQUIRE(!requested_enable && !shooter_on); // 重连工作档保持不能自启。
 Ready();Switch(2u,3u);Cycle(tick+10u,tick+10u);fail_second=1u;
 Cycle(tick+10u,tick+10u);
 REQUIRE(!queued[0] && !queued[1] && !requested_enable);fail_second=0u;
 Ready();Switch(3u,3u);Cycle(tick+10u,tick+10u);fail_second=1u;Cycle(tick+10u,tick+10u);
 REQUIRE(!queued[0] && !queued[1] && !requested_enable);fail_second=0u;
 Ready();Switch(1u,1u);final_remote=0u;Cycle(tick+10u,tick+10u);REQUIRE(!requested_enable && !shooter_on);
 final_remote=1u;
 ManualTransitionsTest();
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
 VisualTakeoverTest();
 ManualReleaseTest();
 TrackingGuardEdges();
 TrackingSwitchTest(1u);
 TrackingSwitchTest(2u);
#if defined(MC02_HOST_SENTINEL_PITCH)
 VisionPitchControllerTest();
#endif
#endif
 REQUIRE((shooter_steps > 0u) == manual_fire && !gestures_calls);return 0;
}
