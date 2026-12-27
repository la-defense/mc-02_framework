/** @file commissioning_vehicle_cmd_test.c
 * @brief 用实际整车命令与来源适配，检查联合许可、共同期限和部分发布失败回收。
 */
#include "commissioning_vehicle_cmd.h"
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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static uint32_t tick=1000u, irq, generation=7u;
#if defined(MC02_PROFILE_COMMISSIONING_NAVIGATION)
#include "usb_transport.h"
#include "sentry_navigation.h"
#include <math.h>
static USBTransportConfig_t usb;
static uint32_t connection = 1u, usb_sequence, nav_ms;
USBStatus_t USBTransportInit(const USBTransportConfig_t *config) {usb = *config;return USB_OK;}
uint8_t USBTransportGenerationIsCurrent(uint32_t id) {return id == connection;}
void USBTransportReportValidCommand(uint32_t id, uint32_t ms) {(void)id;nav_ms = ms;}
USBStatus_t USBTransportSubmit(const uint8_t *data, size_t n, uint32_t *id)
{(void)data;(void)n;(void)id;return USB_BUSY;}
// 使用上位机 buildFrame 实际生成的 0.3、0.4、-0.5 指令，云台回填角为 1.2 和 -1 rad。
static void Feed(uint32_t ms)
{
    static const uint8_t bytes[49] = {
        0x5a,0x2b,0x01,0x7f,0x78,0x56,0x34,0x12,0x9a,0x99,0x99,0x3e,0xcd,0xcc,0xcc,0x3e,
        0,0,0,0xbf, [36]=0x9a,0x99,0x99,0x3f,0,0,0x80,0xbf,0,0,0,0x63,0x02};
    tick = ms;
    USBRxBlock_t block = {bytes, sizeof(bytes), ms, ++usb_sequence, connection};
    usb.receive(NULL, &block);
}
#endif
#define REQUIRE(x) do {if(!(x)){fprintf(stderr,"line %d: %s\n",__LINE__,#x);exit(1);}} while(0)
static RemoteControlSnapshot_s radio;
static INS_Control_Snapshot_s ins;
static Gimbal_Config_s gimbal;
static StdCmdRemoteMap_t map;
static RobotManualInputConfig_s manual;
static MessageFreshness_t pose;
static uint32_t permitted=ROBOT_CONTROL_CHASSIS|ROBOT_CONTROL_GIMBAL;
static uint8_t final_remote=1u, fail_second, reject_lease, unexpected_fire;
static unsigned pubs, invalidations[2], revokes, enables_stopped, gestures_calls;
static uint8_t queued[2];
static uint32_t last_source,last_age;
static uint16_t big_angle=88u;
static Chassis_Ctrl_Cmd_s last_chassis;
static Gimbal_Ctrl_Cmd_s last_aim;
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
uint8_t RobotControlFeedbackPoll(const MessageFreshness_t *p){REQUIRE(p!=NULL);return 1u;}
uint8_t RobotCanRecoveryPoll(const RemoteControlSnapshot_s *r,uint8_t allow,const MessageFreshness_t *p)
{(void)r;(void)allow;REQUIRE(p==NULL);return 0u;}
void RobotSafetySetRcOnline(uint8_t online){(void)online;}
void RobotSafetyUpdate(void){REQUIRE(irq==0u);}
void RobotSafetyRequestDisable(void){++enables_stopped;}
uint8_t RobotSafetyPublishControlInputs(const RobotSafetyControlInputs_t *p)
{
 if(p==NULL){++revokes;return 1u;}
#if defined(MC02_PROFILE_COMMISSIONING_NAVIGATION)
 REQUIRE(p->mode==ROBOT_CONTROL_ASSIST && p->navigation.valid && p->navigation.source_time_ms==nav_ms);
 REQUIRE(p->navigation.max_age_ms==NAVIGATION_MAX_AGE_MS);
#else
 REQUIRE(p->mode==ROBOT_CONTROL_MANUAL);
#endif
 REQUIRE(p->manual.valid);return !reject_lease;
}
uint8_t RobotSafetyGetSnapshot(RobotSafetySnapshot_t *p){memset(p,0,sizeof(*p));p->control_generation=generation;return 1u;}
uint8_t RobotSafetyGetOutputPermitsForGeneration(uint32_t now,uint32_t gen,RobotControlPermits_t *p,uint8_t *active)
{(void)now;REQUIRE(gen==generation);*active=1u;*p=(RobotControlPermits_t){.functions=permitted,
#if defined(MC02_PROFILE_COMMISSIONING_NAVIGATION)
 .chassis_source=ROBOT_CONTROL_SOURCE_NAVIGATION,
#else
 .chassis_source=ROBOT_CONTROL_SOURCE_MANUAL,
#endif
 .gimbal_source=ROBOT_CONTROL_SOURCE_MANUAL,.fire_allowed=unexpected_fire};return 1u;}
MessageStatus_t MessageTopicGetDescriptor(MessageTopicId_t topic,MessageTopicDescriptor_t *d)
{REQUIRE(topic==ROBOT_TOPIC_GIMBAL_FEEDBACK);memset(d,0,sizeof(*d));d->max_age_ms=5u;d->source_clock=MESSAGE_CLOCK_LOCAL;return MESSAGE_OK;}
MessagePublisher_t *MessagePublisherRegister(MessageTopicId_t topic,MessageEndpointId_t e)
{REQUIRE(e==ROBOT_TOPIC_ENDPOINT_COMMAND);return topic==ROBOT_TOPIC_CHASSIS_COMMAND?CP:GP;}
MessageSubscriber_t *MessageSubscriberRegister(MessageTopicId_t topic,MessageEndpointId_t e)
{REQUIRE(topic==ROBOT_TOPIC_GIMBAL_FEEDBACK && e==ROBOT_TOPIC_ENDPOINT_COMMAND);return PS;}
MessageStatus_t MessageReadSnapshot(MessageSubscriber_t *p,void *data,size_t size,uint32_t now,MessageFreshness_t *f)
{(void)now;REQUIRE(p==PS && size==sizeof(Gimbal_Upload_Data_s));memset(data,0,size);
 ((Gimbal_Upload_Data_s*)data)->yaw_motor_single_round_angle=big_angle;*f=pose;return MESSAGE_OK;}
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
 tick=now;radio.radio_source_time_ms=now-20u;radio.radio_sequence++;
 ins.timestamp_ms=now;pose=(MessageFreshness_t){.valid=1u,.sequence=9u,.source_time_ms=pose_time,
 .published_time_ms=pose_time,.received_time_ms=pose_time,.source_clock=MESSAGE_CLOCK_LOCAL,.source_max_age_ms=5u};
 pubs=0u;CommissioningVehicleCmdTask();REQUIRE(irq==0u);
}
int main(void)
{
 for(unsigned i=0u;i<STD_CMD_AXIS_COUNT;++i){map.remote_map.axis[i].input_limit=660.0f;map.keyboard_map.axis[i].input_limit=1.0f;}
 map.remote_map.axis[STD_CMD_VX]=(StdCmdAxisMap_t){660.0f,1.0f/660.0f,1.0f};
 map.remote_map.axis[STD_CMD_VY]=(StdCmdAxisMap_t){660.0f,-1.0f/660.0f,1.0f};
 map.remote_axis[STD_CMD_VX]=STD_CMD_RC_RIGHT_Y;map.remote_axis[STD_CMD_VY]=STD_CMD_RC_RIGHT_X;
 map.remote_map.max_age_ms=100u;map.keyboard_map.max_age_ms=100u;
 map.remote_map.allowed_frames=1u<<STD_CMD_FRAME_CHASSIS;map.keyboard_map.allowed_frames=1u<<STD_CMD_FRAME_CHASSIS;
 map.remote_frame=STD_CMD_FRAME_CHASSIS;map.keyboard_frame=STD_CMD_FRAME_CHASSIS;
 manual=(RobotManualInputConfig_s){.map=&map,.max_dt_ms=20u,.commissioning_linear_accel_m_s2=1.5f,.commissioning_angular_accel_rad_s2=1.57f};
 gimbal.gimbal_offset.pitch_min_angle=-35.0f;gimbal.gimbal_offset.pitch_max_angle=25.0f;
 gimbal.gimbal_offset.yaw_offset=88.24f;gimbal.pitch_sign=-1;gimbal.yaw_sign=1;gimbal.big_yaw_sign=1;gimbal.directions_confirmed=1u;
 radio.remote_online=1u;radio.input.rc.switch_left=2u;radio.input.rc.switch_right=2u;radio.input.rc.rocker_r1=330;
 ins.valid=1u;ins.sequence=1u;
 REQUIRE(CommissioningVehicleCmdInit(&manual));
#if defined(MC02_PROFILE_COMMISSIONING_NAVIGATION)
 REQUIRE(usb.receive != NULL);
 Feed(1000u);Cycle(1001u,1001u);REQUIRE(!pubs); // 双下仍然不能移动。
 radio.input.rc.switch_right=RC_SW_UP;
 Cycle(1002u,1002u);Cycle(1003u,1003u);REQUIRE(!pubs); // 切档前的速度不可重放。
 big_angle=178u;Feed(1004u);Cycle(1005u,1005u);REQUIRE(pubs==2u && last_chassis.vx==0.0f);
 Cycle(1015u,1015u);REQUIRE(pubs==2u && last_chassis.chassis_mode==CHASSIS_NO_FOLLOW);
 REQUIRE(fabsf(last_chassis.vx-9.0f)<0.01f && fabsf(last_chassis.vy+12.0f)<0.01f);
 REQUIRE(last_chassis.offset_angle==0.0f && fabsf(last_chassis.wz+1.71887f)<0.01f);
 REQUIRE(last_aim.yaw==0.0f && last_aim.pitch==0.0f); // 忽略云台回填和手动摇杆。
 Cycle(1030u,1030u);Cycle(1045u,1045u);Cycle(1053u,1053u);
 REQUIRE(pubs==2u && last_source==1004u && last_source+last_age==1054u); // 新方向或遥控不能为 USB 续期。
 Cycle(1055u,1055u);REQUIRE(!pubs && !queued[0] && !queued[1] && revokes);
 Feed(1060u);Cycle(1061u,1061u);REQUIRE(pubs==2u && last_chassis.vx==0.0f);
 ++connection;Cycle(1062u,1062u);REQUIRE(!pubs && !queued[0] && !queued[1]);
 Feed(1063u);Cycle(1064u,1064u);REQUIRE(pubs==2u);
 radio.input.rc.switch_right=RC_SW_MID;Cycle(1065u,1065u);REQUIRE(!pubs && !queued[0]);
 radio.input.rc.switch_right=RC_SW_UP;Cycle(1066u,1066u);Feed(1067u);
 radio.remote_online=0u;Cycle(1068u,1068u);REQUIRE(!pubs);
 radio.remote_online=1u;Cycle(1069u,1069u);Feed(1070u);Cycle(1071u,1071u);REQUIRE(pubs==2u);
 ++connection;Feed(1072u);Cycle(1073u,1073u);REQUIRE(!pubs && !queued[0] && !queued[1]);
 return 0;
#else
 Cycle(1000u,1000u);REQUIRE(pubs==2u && queued[0] && queued[1] && gestures_calls==1u);
 REQUIRE(last_source==980u && last_age==25u && last_chassis.vx==0.0f); // 较早的无线时刻加25ms，仍只到方向来源的1005ms。
 big_angle=108u;Cycle(1001u,1000u);REQUIRE(pubs==2u && last_source+last_age==1005u && last_chassis.vx>0.0f && last_chassis.wz>0.0f);
 big_angle=68u;Cycle(1002u,1000u);Cycle(1003u,1000u);REQUIRE(pubs==2u && last_chassis.wz<0.0f);big_angle=88u;
 unsigned before=revokes;Cycle(1006u,1000u);REQUIRE(pubs==0u && !queued[0] && !queued[1] && revokes==before+1u);
 Cycle(1007u,1007u);REQUIRE(pubs==2u && last_chassis.vx==0.0f); // 过期后恢复先交付零速度。
 permitted=ROBOT_CONTROL_CHASSIS;Cycle(1008u,1008u);REQUIRE(pubs==0u && !queued[0] && !queued[1]);
 permitted=ROBOT_CONTROL_GIMBAL;Cycle(1008u,1008u);REQUIRE(pubs==0u && !queued[0] && !queued[1]);
 permitted=ROBOT_CONTROL_CHASSIS|ROBOT_CONTROL_GIMBAL;unexpected_fire=1u;Cycle(1008u,1008u);REQUIRE(pubs==0u);
 unexpected_fire=0u;Cycle(1009u,1009u);
 fail_second=1u;before=revokes;Cycle(1010u,1010u);
 REQUIRE(pubs==2u && !queued[0] && !queued[1] && revokes==before+1u); // 第二份发布失败，第一份也必须立即撤销。
 fail_second=0u;Cycle(1011u,1011u);REQUIRE(pubs==2u && last_chassis.vx==0.0f);
 final_remote=0u;Cycle(1012u,1012u);REQUIRE(pubs==0u && !queued[0] && !queued[1]);
 final_remote=1u;Cycle(1013u,1013u);before=revokes;reject_lease=1u;Cycle(1014u,1014u);
 REQUIRE(pubs==0u && revokes==before+1u); // 新来源提交失败仍须撤销此前有效的来源。
 reject_lease=0u;Cycle(1015u,1015u);radio.source_selection_generation++;Cycle(1016u,1016u);
 REQUIRE(pubs==0u && !queued[0] && !queued[1]);
 Cycle(1017u,1017u);REQUIRE(pubs==2u && last_chassis.vx==0.0f);
 Cycle(1038u,1038u);REQUIRE(pubs==0u && !queued[0] && !queued[1]); // 规划超期不续用旧目标。
 Cycle(1039u,1039u);REQUIRE(pubs==2u);RobotStopCommissioningVehicleCommand();
 REQUIRE(enables_stopped==1u && !queued[0] && !queued[1] && invalidations[0]==invalidations[1]);
 // 实际命令入口的左右反转与更快跟随；不改变安装符号。
 big_angle=118u;radio.input.rc.rocker_l_=660;Cycle(1040u,1040u);float yaw_start=last_aim.yaw;
 for(unsigned n=1u;n<=100u;++n) Cycle(1040u+n*10u,1040u+n*10u);
 REQUIRE(last_aim.yaw<yaw_start && last_chassis.wz>89.9f && last_chassis.wz<=90.01f);
 radio.input.rc.rocker_l_=-660;Cycle(2042u,2042u);float reversed=last_aim.yaw;
 REQUIRE(reversed<yaw_start && reversed>yaw_start-120.01f);
 puts("vehicle paired publication checks passed");return 0;
#endif
}
