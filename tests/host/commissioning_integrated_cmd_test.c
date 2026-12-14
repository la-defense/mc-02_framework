/** @file commissioning_vehicle_cmd_test.c
 * @brief 用实际整车命令与来源适配，检查联合许可、共同期限和部分发布失败回收。
 */
#include "commissioning_integrated_cmd.h"
#include "commissioning_friction.h"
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
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
#include "master_process.h"
#include "vision_control.h"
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
static uint32_t last_source,last_age;
static uint16_t big_angle=88u;
static uint8_t gimbal_centered=1u;
static Chassis_Ctrl_Cmd_s last_chassis;
static Gimbal_Ctrl_Cmd_s last_aim;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
static Vision_Recv_s wire;
static Vision_Status_t link;
static uint8_t vision_live,auto_feed;
static unsigned vision_sends;
void VisionGetSnapshot(Vision_Recv_s *frame,Vision_Status_t *status)
{if(frame)*frame=wire;if(status)*status=link;}
void VisionSend(void){++vision_sends;}
uint8_t CommissioningFrictionExternalAimStep(const RemoteControlSnapshot_s *p,uint8_t on,uint8_t feed,uint32_t gen)
{REQUIRE(p->radio_sequence==radio.radio_sequence && gen==generation && requested_enable);
 shooter_on=on;shooter_running=on;auto_feed=feed;++shooter_steps;return 1u;}
#endif
static int cp_storage,gp_storage,ps_storage;
#define CP ((MessagePublisher_t*)&cp_storage)
#define GP ((MessagePublisher_t*)&gp_storage)
#define PS ((MessageSubscriber_t*)&ps_storage)
uint32_t PlatformTimeNowMs(void){return tick;}
PlatformIrqState_t PlatformIrqSaveAndDisable(void){uint32_t old=irq;irq=1u;return old;}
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
void CommissioningFrictionExternalSuspend(void){}
void RobotStopCommissioningFriction(void){shooter_running=shooter_on=0u;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
 auto_feed=0u;
#endif
}
uint8_t CommissioningFrictionExternalNeedsPermit(uint8_t on){return on||shooter_running;}
uint8_t CommissioningFrictionExternalStep(const RemoteControlSnapshot_s *p,uint8_t on,uint32_t gen)
{REQUIRE(p==&radio || p->radio_sequence==radio.radio_sequence);REQUIRE(gen==generation && requested_enable && (selected_functions&ROBOT_CONTROL_SHOOTER));shooter_on=on;shooter_running=on;++shooter_steps;return 1u;}
uint8_t RobotSafetyPublishControlInputs(const RobotSafetyControlInputs_t *p)
{if(p==NULL){++revokes;return 1u;} REQUIRE(p->mode==ROBOT_CONTROL_MANUAL && p->manual.valid);selected_functions=ROBOT_CONTROL_ALL&~p->blocked_functions;return !reject_lease;}
uint8_t RobotSafetyGetSnapshot(RobotSafetySnapshot_t *p){memset(p,0,sizeof(*p));p->control_generation=generation;return 1u;}
uint8_t RobotSafetyGetOutputPermitsForGeneration(uint32_t now,uint32_t gen,RobotControlPermits_t *p,uint8_t *active)
{(void)now;REQUIRE(gen==generation);*active=1u;*p=(RobotControlPermits_t){.functions=requested_enable ? permitted&selected_functions : 0u,
 .chassis_source=ROBOT_CONTROL_SOURCE_MANUAL,.gimbal_source=ROBOT_CONTROL_SOURCE_MANUAL,.fire_allowed=unexpected_fire};return 1u;}
MessageStatus_t MessageTopicGetDescriptor(MessageTopicId_t topic,MessageTopicDescriptor_t *d)
{REQUIRE(topic==ROBOT_TOPIC_GIMBAL_FEEDBACK);memset(d,0,sizeof(*d));d->max_age_ms=5u;d->source_clock=MESSAGE_CLOCK_LOCAL;return MESSAGE_OK;}
MessagePublisher_t *MessagePublisherRegister(MessageTopicId_t topic,MessageEndpointId_t e)
{REQUIRE(e==ROBOT_TOPIC_ENDPOINT_COMMAND);return topic==ROBOT_TOPIC_CHASSIS_COMMAND?CP:GP;}
MessageSubscriber_t *MessageSubscriberRegister(MessageTopicId_t topic,MessageEndpointId_t e)
{REQUIRE(topic==ROBOT_TOPIC_GIMBAL_FEEDBACK && e==ROBOT_TOPIC_ENDPOINT_COMMAND);return PS;}
MessageStatus_t MessageReadSnapshot(MessageSubscriber_t *p,void *data,size_t size,uint32_t now,MessageFreshness_t *f)
{(void)now;REQUIRE(p==PS && size==sizeof(Gimbal_Upload_Data_s));memset(data,0,size);
 ((Gimbal_Upload_Data_s*)data)->yaw_motor_single_round_angle=big_angle;((Gimbal_Upload_Data_s*)data)->heading_relative_deg=90.0f;((Gimbal_Upload_Data_s*)data)->heading_relative_valid=1u;((Gimbal_Upload_Data_s*)data)->startup_complete=gimbal_centered;*f=pose;return MESSAGE_OK;}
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
static void Cycle(uint32_t now,uint32_t pose_time)
{
 tick=now;radio.radio_source_time_ms=now;radio.radio_sequence++;
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
 if(vision_live){link.online=link.has_valid_frame=1u;link.mode=wire.mode;link.last_rx_ms=now;++link.rx_count;}
 else if(now-link.last_rx_ms>300u)
     link.online=link.has_valid_frame=0u; // 生产接收器到 300 ms 才清标记；整车自瞄目标单独限 120 ms。
#endif
 ins.timestamp_ms=now;pose=(MessageFreshness_t){.valid=1u,.sequence=9u,.source_time_ms=pose_time,
 .published_time_ms=pose_time,.received_time_ms=pose_time,.source_clock=MESSAGE_CLOCK_LOCAL,.source_max_age_ms=5u};
 pubs=0u;CommissioningIntegratedCmdTask();REQUIRE(irq==0u);
}
static void Switch(uint8_t left,uint8_t right)
{radio.input.rc.switch_left=left;radio.input.rc.switch_right=right;++radio.gesture_switch_generation;++radio.source_selection_generation;}
#if !defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
static void Ready(void)
{Switch(2u,2u);for(unsigned i=0u;i<=101u;++i)Cycle(tick+10u,tick+10u);REQUIRE(requested_enable && !selected_functions && !queued[0] && !queued[1] && !shooter_running);}
#endif
int main(void)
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
 gimbal.gimbal_offset.pitch_min_angle=-35.0f;gimbal.gimbal_offset.pitch_max_angle=25.0f;gimbal.gimbal_offset.yaw_offset=88.24f;
 gimbal.pitch_sign=-1;gimbal.yaw_sign=1;gimbal.big_yaw_sign=1;gimbal.directions_confirmed=1u;
 radio.remote_online=1u;ins.valid=1u;ins.sequence=1u;REQUIRE(CommissioningIntegratedCmdInit(&manual));
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
 // ROI 无装甲板时发送全零 mode0；不能把它误当成绝对 yaw=0 的目标。
 Switch(2u,2u);wire=(Vision_Recv_s){.mode=0u};vision_live=1u;ins.yaw_total_rad=3.0f;
 Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && !shooter_on && integrated_vision_mode_diag==1u &&
   fabsf(last_aim.yaw-3.0f*57.2957795f)<0.01f && fabsf(last_aim.pitch)<0.01f);
 const float idle_yaw=last_aim.yaw;
 ins.yaw_total_rad=3.1f;Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && fabsf(last_aim.yaw-idle_yaw)<0.01f && !last_aim.vision_tracking); // 无目标持续发送时不启用追中加速。
 vision_live=0u;for(unsigned i=0u;i<13u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && integrated_vision_gap_hold_diag && !shooter_on &&
   fabsf(last_aim.yaw-idle_yaw)<0.01f && fabsf(last_aim.pitch)<0.01f); // 短暂断帧也不重新取 yaw。
 vision_live=1u;Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && fabsf(last_aim.yaw-idle_yaw)<0.01f); // 新的全零帧接续原空目标。
 // 低位目标短暂丢失时，全零 mode 0 只维持当前角度，不能把 pitch 重新送到 0°。
 ins.pitch_rad=0.20f;wire=(Vision_Recv_s){.mode=1u,.yaw=0.25f,.pitch=0.20f};
 Cycle(tick+10u,tick+10u);
 wire=(Vision_Recv_s){.mode=0u};Cycle(tick+10u,tick+10u);
 const float idle_pitch=last_aim.pitch;
 REQUIRE(queued[1] && !shooter_on && fabsf(idle_pitch-0.20f*57.2957795f)<0.01f);
 ins.pitch_rad=0.25f;Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && fabsf(last_aim.pitch-idle_pitch)<0.01f); // 受到外力后仍保持接管时的目标。
 vision_live=0u;for(unsigned i=0u;i<13u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && integrated_vision_gap_hold_diag &&
   fabsf(last_aim.pitch-idle_pitch)<0.01f); // 全零帧之后短暂断流，也不能重新抬头。
 vision_live=1u;
 wire=(Vision_Recv_s){.mode=1u,.pitch=0.20f};Cycle(tick+10u,tick+10u);
 gimbal_centered=0u;ins.pitch_rad=0.68f;wire=(Vision_Recv_s){.mode=0u};Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && fabsf(last_aim.pitch)<0.01f); // 尚未回中时，全零帧仍允许先抬到 0°。
 gimbal_centered=1u;
 ins.pitch_rad=0.0f;
 wire.mode=0u;wire.yaw=0.25f;Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && fabsf(last_aim.yaw-0.25f*57.2957795f)<0.01f && last_aim.vision_tracking); // 非全零 mode0 跟踪时提前分配大yaw。
 wire=(Vision_Recv_s){.mode=0u,.yaw_vel=0.01f};Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && fabsf(last_aim.yaw)<0.01f &&
   fabsf(last_aim.yaw_vel-0.01f*57.2957795f)<0.01f); // 任一非零字段都不当作空目标。
 wire=(Vision_Recv_s){.mode=0u};Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && fabsf(last_aim.yaw-3.1f*57.2957795f)<0.01f); // 目标消失后从当时姿态重新锁定。
 wire=(Vision_Recv_s){.mode=1u};Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && shooter_on && fabsf(last_aim.yaw)<0.01f); // mode1 即使六字段全零也是真实目标档。
 ins.yaw_total_rad=0.0f;
 wire=(Vision_Recv_s){.mode=1u,.yaw=0.25f,.pitch=-0.1f,.yaw_vel=0.2f};
 Cycle(tick+10u,tick+10u);REQUIRE(requested_enable && queued[1] && !queued[0] &&
   shooter_on && !auto_feed && integrated_vision_mode_diag==2u && vision_sends>0u);
 REQUIRE(fabsf(last_aim.yaw-0.25f*57.2957795f)<0.01f &&
   fabsf(last_aim.pitch)<2.0f && last_aim.vision_tracking); // 视觉 pitch 突变不能在一拍内原样交给电机。
 const float jitter_pitch_rad[]={0.30f,-0.25f,0.35f,-0.20f};
 for (unsigned i=0u;i<4u;++i) {
   const float previous=last_aim.pitch;
   wire.pitch=jitter_pitch_rad[i];Cycle(tick+10u,tick+10u);
   REQUIRE(queued[1] && fabsf(last_aim.pitch-previous)<=1.21f &&
     last_aim.pitch_vel==0.0f && last_aim.pitch_acc==0.0f); // 实际命令出口不能传递连续跳角和原始速度尖峰。
 }
 wire.mode=2u;Cycle(tick+10u,tick+10u);REQUIRE(queued[1] && shooter_on && auto_feed && integrated_vision_mode_diag==3u);
 wire.mode=1u;Cycle(tick+10u,tick+10u);REQUIRE(shooter_on && !auto_feed); // 2→1保持发射许可；送料锁存由真实发射模块核对。
 wire.mode=0u;Cycle(tick+10u,tick+10u);REQUIRE(queued[1] && !shooter_on && requested_enable && (selected_functions&ROBOT_CONTROL_GIMBAL)); // mode0保持跟踪，只关闭发射。
 // 实测上位机有超过 100 ms 的帧间隔：120 ms 内继续跟踪，之后只保持云台姿态。
 vision_live=0u;for(unsigned i=0u;i<10u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && integrated_vision_mode_diag==1u && !integrated_vision_gap_hold_diag);
 for(unsigned i=0u;i<3u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && requested_enable && (selected_functions&ROBOT_CONTROL_GIMBAL) &&
   !shooter_on && integrated_vision_mode_diag==0u && integrated_vision_gap_hold_diag==1u);
 REQUIRE(fabsf(last_aim.yaw-ins.yaw_total_rad*57.2957795f)<0.01f &&
   fabsf(last_aim.pitch-ins.pitch_rad*57.2957795f)<0.01f); // 只保持实测姿态，不沿用视觉旧目标。
 const float held_yaw=last_aim.yaw,held_pitch=last_aim.pitch;
 ins.yaw_total_rad+=0.05f;ins.pitch_rad+=0.03f; // 模拟保持期间受到外力，目标不能跟着实测姿态漂移。
 for(unsigned i=0u;i<15u;++i){Cycle(tick+10u,tick+10u);
   REQUIRE(queued[1] && (selected_functions&ROBOT_CONTROL_GIMBAL) && !shooter_on &&
     fabsf(last_aim.yaw-held_yaw)<0.01f && fabsf(last_aim.pitch-held_pitch)<0.01f);}
 ins.yaw_total_rad=ins.pitch_rad=0.0f;
 vision_live=1u;Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && (selected_functions&ROBOT_CONTROL_GIMBAL)); // 下一份合法帧接续跟踪。
 wire.mode=2u;Cycle(tick+10u,tick+10u);REQUIRE(shooter_on && auto_feed);
 vision_live=0u;for(unsigned i=0u;i<13u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && shooter_on && !auto_feed && (selected_functions&ROBOT_CONTROL_GIMBAL)); // 目标 120 ms 到期只让云台保持，发射保留到 300 ms。
 for(unsigned i=0u;i<25u;++i)Cycle(tick+10u,tick+10u); // 无线持续更新，单独考察视觉长间隙。
 REQUIRE(!queued[1] && !shooter_on && !(selected_functions&ROBOT_CONTROL_GIMBAL)); // 超过300ms后发射与云台保持都停止。
 REQUIRE(integrated_vision_gap_hold_diag==0u);
 vision_live=1u;wire.mode=0u;Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && !shooter_on); // 长间隙后也只有新帧可重新接管。
 final_remote=0u;Cycle(tick+10u,tick+10u);
 REQUIRE(requested_enable && integrated_ready_diag && !queued[0] && !queued[1] && !shooter_on &&
   selected_functions==0u && integrated_commit_park_count_diag==1u &&
   integrated_commit_last_failure_diag==1u); // 最终无线复核失败时撤销全部电机目标，但不丢 READY 资格。
 final_remote=1u;Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && requested_enable && integrated_ready_diag && (selected_functions&ROBOT_CONTROL_GIMBAL)); // 新帧可恢复 mode0 云台许可。
 permitted=0u;Cycle(tick+10u,tick+10u);
 REQUIRE(!queued[1] && integrated_precommit_functions_diag==0u &&
   integrated_commit_last_failure_diag==9u && integrated_commit_park_count_diag==1u &&
   (selected_functions&ROBOT_CONTROL_GIMBAL)); // 已无许可时只撤目标，不重复提交全禁止来延后恢复起点。
 permitted=ROBOT_CONTROL_ALL;Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && requested_enable && integrated_ready_diag); // 许可恢复后继续接收 mode0。
 wire.mode=1u;permitted=ROBOT_CONTROL_SHOOTER;Cycle(tick+10u,tick+10u);
 REQUIRE(!queued[1] && !shooter_on && integrated_precommit_functions_diag==ROBOT_CONTROL_SHOOTER &&
   integrated_commit_last_failure_diag==9u && integrated_commit_park_count_diag==1u); // mode1仅发射许可时也不持续刷新云台恢复起点。
 wire.mode=0u;permitted=ROBOT_CONTROL_ALL;Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && !shooter_on); // 新云台许可恢复后 mode0 仍只跟踪。
 wire.pitch=38.0f/57.2957795f;Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && !shooter_on && integrated_vision_mode_diag==1u); // 下止点附近的姿态不能阻止抬升接管。
 wire=(Vision_Recv_s){.mode=1u,.yaw=0.5f,.pitch=-1.0f};Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && shooter_on && !integrated_vision_gap_hold_diag &&
   fabsf(last_aim.yaw-0.5f*57.2957795f)<0.01f); // pitch 超过可达范围时仍跟随这一帧的 yaw。
 for(unsigned i=0u;i<50u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && shooter_on && last_aim.pitch>=-25.01f && last_aim.pitch<=-23.0f);
 // 非有限数值仍不能作为电机目标；保持计时只从上次可用目标开始。
 wire.pitch=NAN;Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && !shooter_on && integrated_vision_gap_hold_diag &&
   (selected_functions&ROBOT_CONTROL_GIMBAL));
 for(unsigned i=0u;i<28u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && !shooter_on && integrated_vision_gap_hold_diag); // 无效新帧不能延长 300 ms 保持。
 Cycle(tick+20u,tick+20u);
 REQUIRE(!queued[1] && !shooter_on && !integrated_vision_gap_hold_diag); // 距上一份可用目标超过 300 ms 才撤销云台。
 wire.pitch=-0.1f;wire.mode=0u;Switch(3u,2u);Cycle(tick+10u,tick+10u);
 const unsigned chassis_vision_gimbal_revokes=invalidations[1];
 for(unsigned i=0u;i<2u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(queued[0] && queued[1] && (selected_functions&ROBOT_CONTROL_GIMBAL)); // 左中右下有新视觉帧时仍优先自瞄。
 REQUIRE(invalidations[1]==chassis_vision_gimbal_revokes); // 同一视觉来源连续工作，不应每拍先撤云台再重发。
 vision_live=0u;for(unsigned i=0u;i<13u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(queued[0] && queued[1] && integrated_vision_gap_hold_diag &&
   (selected_functions&ROBOT_CONTROL_GIMBAL)); // 该档位也须跨过 120～300 ms 视觉间隙，不反复撤云台。
 vision_live=1u;Cycle(tick+10u,tick+10u);
 vision_live=0u;Switch(3u,3u);for(unsigned i=0u;i<13u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(queued[0] && queued[1] && !shooter_on && integrated_vision_mode_diag==0u &&
   integrated_vision_gap_hold_diag); // 其他遥控档位也不因一次超过 120 ms 的断帧撤云台。
 for(unsigned i=0u;i<25u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(queued[0] && queued[1] && !integrated_vision_gap_hold_diag); // 超过300 ms才回到底盘跟随的人工云台。
 Switch(2u,3u);Cycle(tick+10u,tick+10u);
 REQUIRE(!queued[0] && queued[1] && !shooter_on &&
   selected_functions==ROBOT_CONTROL_GIMBAL); // 左下右中仅使能人工云台，不给底盘或发射许可。
 const float aim_start=last_aim.yaw;
 big_angle=188u;radio.input.rc.rocker_l_=-660;radio.input.rc.rocker_l1=-158;
 for(unsigned i=0u;i<10u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(!queued[0] && queued[1] && last_aim.yaw>aim_start+10.0f &&
   fabsf(last_aim.pitch)<0.1f); // 无底盘追随时仍可双向转过旧门限；水平杆串扰不拖走pitch。
 radio.input.rc.rocker_l_=radio.input.rc.rocker_l1=0;big_angle=88u;
 radio.remote_online=0u;Cycle(tick+10u,tick+10u);REQUIRE(latched && !requested_enable && !shooter_running);
 radio.remote_online=1u;Cycle(tick+10u,tick+10u);REQUIRE(!latched && !requested_enable);
 vision_live=1u;wire.mode=1u;Cycle(tick+10u,tick+10u);REQUIRE(requested_enable && queued[1]); // 重连后新帧重新接管。
 Switch(2u,2u);wire.mode=0u;Cycle(tick+10u,tick+10u);REQUIRE(queued[1]);
 vision_live=0u;for(unsigned i=0u;i<13u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && integrated_vision_gap_hold_diag);
 final_remote=0u;Cycle(tick+10u,tick+10u);REQUIRE(!queued[1]); // 提交复核失败先撤目标。
 final_remote=1u;Cycle(tick+10u,tick+10u);
 REQUIRE(!queued[1] && !integrated_vision_gap_hold_diag); // 没有新帧时不能把旧间隙保持重新打开。
 vision_live=1u;Cycle(tick+10u,tick+10u);REQUIRE(queued[1]); // 新合法帧后才重新接管。
 vision_live=0u;for(unsigned i=0u;i<13u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(queued[1] && integrated_vision_gap_hold_diag);
 radio.remote_online=0u;Cycle(tick+10u,tick+10u);
 REQUIRE(latched && !requested_enable && !queued[1] && !shooter_on); // 遥控掉线优先于短暂保持。
 return 0;
#else
 Switch(1u,1u);Cycle(tick+10u,tick+10u);REQUIRE(!requested_enable && !shooter_running && !pubs && !enables);
 Ready();REQUIRE(enables==1u && !gestures_calls);
 Switch(2u,3u);ins.pitch_rad=40.0f/57.2957795f;radio.input.rc.rocker_l1=0;gimbal_centered=0u;
 Cycle(tick+10u,tick+10u);
 REQUIRE(!queued[0] && queued[1] && selected_functions==ROBOT_CONTROL_GIMBAL &&
   fabsf(last_aim.pitch)<0.01f); // 从下止点使能人工云台，发布中位而非旧的 -35° 目标。
 ins.pitch_rad=0.0f;gimbal_centered=1u;
 const float manual_start=last_aim.yaw;
 big_angle=188u;radio.input.rc.rocker_l_=-660;radio.input.rc.rocker_l1=-158;
 for(unsigned i=0u;i<10u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(!queued[0] && queued[1] && last_aim.yaw>manual_start+10.0f &&
   fabsf(last_aim.pitch)<0.1f); // 左下右中不继承底盘跟随的外转限速，pitch不受水平杆串扰。
 radio.input.rc.rocker_l_=radio.input.rc.rocker_l1=0;big_angle=88u;
 Switch(3u,2u);radio.input.rc.rocker_l_=-330;radio.input.rc.rocker_r1=330;
 Cycle(tick+10u,tick+10u);Cycle(tick+10u,tick+10u); // 第一拍建目标，下一拍必须采用车型给出的角加速度。
 REQUIRE(fabsf(last_chassis.wz-manual.commissioning_angular_accel_rad_s2*0.01f*57.2957795f)<0.001f);
 for(unsigned i=0u;i<100u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(queued[0] && !queued[1] && last_chassis.wz>40.0f && !shooter_on); // 底盘模式只发布底盘，左水平手动自转。
 Switch(3u,3u);radio.input.rc.rocker_l_=0;radio.input.rc.rocker_l1=330;big_angle=118u;
 for(unsigned i=0u;i<100u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(queued[0] && queued[1] && last_chassis.wz>80.0f && last_aim.pitch<0.0f && !shooter_on);
 Switch(3u,1u);Cycle(tick+10u,tick+10u);REQUIRE(queued[0] && queued[1] && shooter_on);
 Switch(1u,1u);radio.input.rc.rocker_l1=0;
 for(unsigned i=0u;i<200u;++i)Cycle(tick+10u,tick+10u);
 REQUIRE(last_chassis.wz>179.0f && fabsf(last_chassis.vx)<0.01f && last_chassis.vy< -490.0f && shooter_on); // 枪口正90度时前推变成底盘左移。
 Switch(2u,1u);Cycle(tick+10u,tick+10u);REQUIRE(!queued[0] && !queued[1] && shooter_on);
  Switch(2u,3u);Cycle(tick+10u,tick+10u);REQUIRE(requested_enable && !shooter_on && !queued[0] && queued[1]); // 新增独立云台档仍不能使能底盘。
 radio.remote_online=0u;Cycle(tick+10u,tick+10u);REQUIRE(latched && !requested_enable && !shooter_running);
 radio.remote_online=1u;Switch(1u,1u);Cycle(tick+10u,tick+10u);REQUIRE(!latched && !requested_enable);
 for(unsigned i=0u;i<120u;++i){Cycle(tick+10u,tick+10u);}
 REQUIRE(!requested_enable && !shooter_on); // 重连工作档保持不能自启。
 Ready();Switch(3u,3u);Cycle(tick+10u,tick+10u);fail_second=1u;Cycle(tick+10u,tick+10u);
 REQUIRE(!queued[0] && !queued[1] && !requested_enable);fail_second=0u;
 Ready();Switch(1u,1u);final_remote=0u;Cycle(tick+10u,tick+10u);REQUIRE(!requested_enable && !shooter_on);
 REQUIRE(shooter_steps>0u && !gestures_calls);return 0;
#endif
}
