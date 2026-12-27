/** @file robot_messages.h
* @brief 应用传递的控制及反馈消息；调整布局会影响双板通信。
 */
/**
 * @file robot_messages.h
 * @author NeoZeng neozng1@hnu.edu.cn
 * @author Even
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */
#pragma once // 可以用#pragma once代替#ifndef ROBOT_MESSAGES_H(header guard)
#ifndef ROBOT_MESSAGES_H
#define ROBOT_MESSAGES_H

#include "ins_task.h"
#include "master_process.h"
#include "../../framework/modules/communication/vision/vision_transport_select.h"
#include "../../framework/runtime/safety/robot_state.h"
#include "stdint.h"

#include "board_role.h"

#pragma pack(1) // 压缩结构体,取消字节对齐,下面的数据都可能被传输
/* -------------------------基本控制模式和数据类型定义-------------------------*/
/**
 * @brief 这些枚举类型和结构体会作为CMD控制数据和各应用的反馈数据的一部分
 *
 */
// 应用状态
typedef enum
{
    APP_OFFLINE = 0,
    APP_ONLINE,
    APP_ERROR,
} App_Status_e;

// 底盘模式设置
/**
 * @brief 后续考虑修改为云台跟随底盘,而不是让底盘去追云台,云台的惯量比底盘小.
 *
 */
typedef enum
{
    CHASSIS_ZERO_FORCE = 0,    // 电流零输入
    CHASSIS_ROTATE,            // 小陀螺模式
    CHASSIS_NO_FOLLOW,         // 不跟随，允许全向平移
    CHASSIS_FOLLOW_GIMBAL_YAW, // 跟随模式，底盘叠加角度环控制
} chassis_mode_e;

// 云台模式设置
typedef enum
{
    GIMBAL_ZERO_FORCE = 0, // 命令缺失、过期或停机时停止电机并清零参考。
    GIMBAL_FREE_MODE,      // 当前与 GYRO 行为相同，角度和速度环都使用外部 IMU。
    GIMBAL_GYRO_MODE,      // 使用外部 IMU 闭环；yaw、pitch 命令以度传入并换成弧度参考。
} gimbal_mode_e;

// 发射模式设置
typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON,
} shoot_mode_e;
typedef enum
{
    FRICTION_OFF = 0, // 摩擦轮关闭
    FRICTION_ON,      // 摩擦轮开启
} friction_mode_e;

typedef enum
{
    LID_OPEN = 0, // 弹舱盖打开
    LID_CLOSE,    // 弹舱盖关闭
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,  // 停止发射
    LOAD_REVERSE,   // 反转
    LOAD_1_BULLET,  // 单发
    LOAD_3_BULLET,  // 三发
    LOAD_BURSTFIRE, // 连发
} loader_mode_e;

// 功率限制,从裁判系统获取,是否有必要保留?
typedef struct
{ // 功率控制
    float chassis_power_mx;
} Chassis_Power_Data_s;

/* ----------------CMD应用发布的控制数据,应当由gimbal/chassis/shoot订阅---------------- */
/**
 * @brief 对于双板情况,遥控器和pc在云台,裁判系统在底盘
 *
 */
// cmd发布的底盘控制数据,由chassis订阅
typedef struct
{
    // 控制部分
    float vx;           // 前进速度，单位 mm/s。
    float vy;           // 横移速度，向右为正，单位 mm/s。
    float wz;           // 底盘转动角速度，单位 deg/s。
    float offset_angle; // 平移参照相对底盘的方向角，向右转为正，单位 deg；本体参照填零。
    chassis_mode_e chassis_mode;
    int chassis_speed_buff;
    uint32_t safety_generation; // 单板命令所属安全代际，不进入双板线协议。
    uint32_t local_direction_sequence; // 单板使用的大 yaw 反馈序号，0 表示无此依赖，不进入双板线协议。
    uint32_t local_power_generation; // V2 导航使用的裁判供电区间，0 表示无此依赖，不进入双板线协议。
    // UI部分
    //  ...

} Chassis_Ctrl_Cmd_s;

#define GIMBAL_INS_MAX_AGE_MS 5u // 云台外环和综合版 SP 上行都只用 5 ms 内的 IMU 数据。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
// 只在板内标出能用同帧速度、加速度的轴。两个数都为零也可能是有效的静止目标。
#define GIMBAL_TRAJECTORY_YAW   0x01u
#define GIMBAL_TRAJECTORY_PITCH 0x02u
#define GIMBAL_TRAJECTORY_MAX_AGE_MS 20u // 从 USB 收到该帧算起，重复发布不能延长。
#endif

// cmd发布的云台控制数据,由gimbal订阅
typedef struct
{ // 云台角度控制
    // yaw、pitch 是云台目标角度，单位 deg；chassis_rotate_wz 为底盘角速度，单位 deg/s。
    float yaw;
    float pitch;
    float chassis_rotate_wz;

    // 视觉已换算后的角速度与角加速度，单位分别为 deg/s、deg/s²；是否使用由控制模块决定。
    float yaw_vel;
    float yaw_acc;
    float pitch_vel;
    float pitch_acc;

    gimbal_mode_e gimbal_mode;
    uint32_t safety_generation; // 单板命令所属安全代际。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    uint8_t pitch_sampled; // 仅综合视觉版的板内话题：1 表示离散角度样本，0 表示遥控每拍规划的目标。不授予许可。
    uint8_t trajectory_axes; // 仅跟踪模式下、目标角未被限速的轴；不进入 SP 线协议。
#endif
} Gimbal_Ctrl_Cmd_s;

// cmd发布的发射控制数据,由shoot订阅
typedef struct
{
    shoot_mode_e shoot_mode;
    loader_mode_e load_mode;
    lid_mode_e lid_mode;
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed; // 弹速枚举
    uint8_t rest_heat;
    float shoot_rate; // 连续发射的射频,unit per s,发/秒
    uint32_t safety_generation; // 命令计算前读取的安全代际，供发射任务拒绝故障前旧命令。
    uint8_t fire_source; // 当前拨弹请求的来源，取 RobotControlSource_t 的值。
} Shoot_Ctrl_Cmd_s;

/* ----------------gimbal/shoot/chassis发布的反馈数据----------------*/
/**
 * @brief 由cmd订阅,其他应用也可以根据需要获取.
 *
 */

typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD) // 非单板的时候底盘还将imu数据回传(若有必要)
    // attitude_t chassis_imu_data;
#endif
    // 后续增加底盘的真实速度
    // float real_vx;
    // float real_vy;
    // float real_wz;

    uint8_t rest_heat;           // 剩余枪口热量
    Bullet_Speed_e bullet_speed; // 弹速限制
    Enemy_Color_e enemy_color;   // COLOR_NONE、COLOR_BLUE、COLOR_RED，编号见 master_process.h。

} Chassis_Upload_Data_s;


typedef struct
{
    attitude_t gimbal_imu_data;
    uint16_t yaw_motor_single_round_angle; // yaw 电机单圈角度，单位 deg，整型保存不含小数。
    float heading_relative_deg; // 枪口相对底盘的左右角，包含大小yaw，左转为正。
    uint8_t heading_relative_valid; // 两台编码器均新鲜且安装符号明确时为1。
} Gimbal_Upload_Data_s;

typedef struct
{
    // code to go here
    // ...
} Shoot_Upload_Data_s;

#pragma pack() // 开启字节对齐,结束前面的#pragma pack(1)

#endif // !ROBOT_MESSAGES_H
