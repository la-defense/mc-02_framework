/** @file infantry.h
 * @brief 单板麦轮步兵。中断只收原始字节，以下接口都在同一前台循环调用。
 */
#ifndef DJI_C_INFANTRY_H
#define DJI_C_INFANTRY_H

#include <stdbool.h>
#include <stdint.h>
#include "controller.h"
#include "mecanum.h"
#include "remote_control.h"
#include "integrated_rc_mode.h"
#include "vision_protocol.h"

enum { LF, RF, LB, RB, YAW, PITCH, FRICTION_L, FRICTION_R, LOADER, MOTOR_COUNT };
enum { C620_3508, GM6020_CURRENT, C610_2006 };
enum { AXIS_YAW, AXIS_PITCH, AXES };
enum { OUTPUT_COUNT = 6 }; // 只给四轮和两轴分配电流命令。
enum { GROUP_WHEELS, GROUP_YAW, GROUP_PITCH, GROUP_COUNT };
enum { BUS1_OK = 1, BUS2_OK = 2, BUSES_OK = 3 };
enum { WHEELS_MASK = 0x0f, AXES_MASK = 0x30, JOINT_MASK = 0x3f, ALL_MOTORS_MASK = 0x1ff };
enum { PERIOD_MS = 2, RC_LIMIT_MS = 50, MOTOR_LIMIT_MS = 20, IMU_LIMIT_MS = 10 };

typedef enum {
    NEED_WHEELS, LEARN_WHEELS, BASE_READY, TAKE_LEFT_UP,
    TAKE_RIGHT_DOWN, TAKE_CENTER, JOINT_READY
} CalibrationStage;

typedef enum { LOCKED, WAIT_NEUTRAL, RUN_BASE, RUN_JOINT, RUN_GIMBAL, RUN_SPIN } RunMode;

// 当前模式实际要用的反馈。仅云台时，四轮掉电不能被当作 Pitch 失联。
static inline unsigned RequiredMotors(RunMode mode)
{
    switch (mode) {
    case RUN_BASE: return WHEELS_MASK;
    case RUN_GIMBAL: return AXES_MASK;
    case RUN_JOINT:
    case RUN_SPIN: return JOINT_MASK;
    default: return 0;
    }
}

static inline bool UsesAxes(RunMode mode) { return (RequiredMotors(mode) & AXES_MASK) != 0; }
static inline bool UsesWheels(RunMode mode) { return (RequiredMotors(mode) & WHEELS_MASK) != 0; }

typedef enum {
    STOP_NONE, STOP_RC, STOP_SWITCH, STOP_DIAL, STOP_CAN, STOP_FEEDBACK,
    STOP_IMU, STOP_TIME, STOP_LIMIT, STOP_NUMERIC, STOP_KEY, STOP_SPEED,
    STOP_CALIBRATION, STOP_NOT_CENTERED, STOP_OUTPUT, STOP_HOT, STOP_TRACKING
} StopReason;

typedef struct {
    uint8_t bus, type, id;        // 总线号、电机种类、电调号。
    uint16_t feedback_id;         // 同一个反馈 ID 可在两条总线上复用。
} MotorPort;

extern const MotorPort kPorts[MOTOR_COUNT];
extern const MecanumGeometry_t kGeometry;

typedef struct {
    uint16_t ecd;                 // 电机单圈编码器计数 0..8191。
    int16_t rpm, effort;          // 转子转速和原始反馈，保留 C610 与 C620 的区别。
    uint8_t temp_c, valid;
    uint32_t stamp_ms, frames;
} MotorFeedback;

typedef struct {
    uint8_t bus;
    uint16_t id;
    uint8_t data[8];
} CanCommand;

typedef struct {
    uint8_t valid;
    uint32_t stamp_ms;
    float accel_g[3];             // BMI088 原始轴，单位 g。
    float gyro[3];                // BMI088 原始轴，单位 rad/s。
    float mean_accel[3], mean_gyro[3]; // 静止取点前的低通值。
} BoardImu;

typedef struct {
    CalibrationStage stage;
    int8_t wheel_sign[4];         // 轮子朝车头滚动时电机编码的方向。
    uint8_t next_wheel;           // 依次录入 LF、RF、LB、RB，4 表示等待确认。
    uint8_t axes_only;            // 单独标定云台时不猜轮向，即使四轮后来上线也不能驱动。
    int32_t net_count[4];         // 每次手转的净行程，反复晃动不计作有效行程。
    uint32_t travel[4];
    uint16_t center[AXES];        // 云台对正且水平时的 Yaw、Pitch 编码值。
    int8_t axis_sign[AXES];       // 左转、抬头时的原始编码器方向。
    int8_t face;                  // 重力朝芯片 +Z 为 1，朝 -Z 为 -1。
    float bias[3];                // 对正时的静止陀螺零偏，rad/s。
    float low[AXES], high[AXES];  // 两个人工采样点，rad。仅 Pitch 用作行程界限。
    float gyro_yaw;               // 标定动作中绕竖直方向的累计转动，rad。
    uint32_t started_ms;
} MountCalibration;

typedef struct {
    uint8_t active;
    uint32_t since;
} HoldTime;

// SP 字节由 USB 前台服务传入。统计量不构成控制许可，残包不得跨连接或跨模式。
typedef struct {
    VisionSPStream_t stream;
    Vision_Recv_s command;
    uint32_t generation, chunks, frames, bad_crc, rejected, stripped;
    uint32_t first_ms, gate_ms;
    uint8_t online, handshake, listener, offer, pending, tracking, reset_target;
} VisionLink;

typedef struct {
    float yaw, pitch;              // 向左、向上为正；Yaw 相对本次静止参考，rad。
    float rate[AXES];              // 同方向，rad/s。
    uint8_t valid, calibrated, flip_q;
    int8_t face;
} GimbalPose;

typedef struct {
    MotorFeedback motor[MOTOR_COUNT];
    RC_ctrl_t rc;
    BoardImu imu;
    MountCalibration cal;
    uint32_t rc_ms, rc_seq, bad_rc, bad_can;
    uint16_t fresh_mask;
    uint8_t rc_valid, estop, input_lost, initialized;
    RunMode mode, requested;
    StopReason stop;              // 最近一次拒绝的原因，重新取得许可后清除。
    HoldTime neutral, release, key, stationary, settle;
    HoldTime blocked[4], reversed[4]; // 区分持续堵转和短暂换向。
    uint8_t ready, key_long, key_blocked;
    uint32_t switch_generation, last_ms;
    IntegratedRcState_s safety;
    VisionLink vision;
    GimbalPose pose;
    float relative_yaw;         // 车头到云台的最短角，rad；不能当成视觉世界角。
    uint8_t stepped;
    ChassisWheelProjector_t projector;
    ChassisVelocityEstimator_t estimator;
    ChassisTwist_t measured;      // 由四轮估算；IMU 装在云台上，不用于底盘里程计。
    uint8_t measured_valid;
    float wheel_target[4];        // 输出轴 rad/s，尚未应用电机方向。
    float axis_actual[AXES], axis_target[AXES], axis_rate[AXES];
    PIDInstance wheel_pid[4], axis_pid[AXES];
    int16_t current[OUTPUT_COUNT]; // 左前、右前、左后、右后、Yaw、Pitch。
} Infantry;

/** @brief 初始化配置与全部控制器，冷启动没有方向和运动许可。
 * @param[out] car 独占的长期存储，不能为 NULL。
 * @return 成功为 true；失败不得启动控制。
 */
bool InfantryInit(Infantry *car);

/** @brief 收取一帧标准 CAN 数据帧，扩展帧和远程帧由板级先拒绝。
 * @param[in,out] car 车型状态。
 * @param[in] bus 总线 1 或 2。
 * @param[in] id 标准反馈 ID。
 * @param[in] data 原始负载，须覆盖 dlc 字节。
 * @param[in] dlc 数据长度，电机必须恰好 8 字节。
 * @param[in] ms 接收时刻，单位 ms。
 * @return 匹配到有效电机反馈为 true，未知或损坏的帧为 false。
 */
bool InfantryCan(Infantry *car, unsigned bus, unsigned id, const uint8_t *data, unsigned dlc, uint32_t ms);

/** @brief 接收一帧 DBUS；串口错误必须作为坏帧报告，不能只丢弃。
 * @param[in,out] car 车型状态。
 * @param[in] data 18 字节数据，错误时可为 NULL。
 * @param[in] size 实收长度，错误时给 0。
 * @param[in] ms 串口空闲时刻，单位 ms。
 * @return 成功为 true；失败撤销该次输入并记住断流。
 */
bool InfantryDbus(Infantry *car, const uint8_t *data, unsigned size, uint32_t ms);

/** @brief 提交一次新鲜测量；读失败时传空指针使旧数据失效。
 * @param[in,out] car 车型状态。
 * @param[in] accel_g BMI088 原始轴加速度，单位 g。
 * @param[in] gyro BMI088 原始轴角速度，单位 rad/s。
 * @param[in] ms 本次测量时刻，单位 ms。
 */
void InfantryImu(Infantry *car, const float accel_g[3], const float gyro[3], uint32_t ms);

/** @brief 端点打开、复位、挂起或连接丢失时调用；每次都撤销旧视觉目标。
 * @param[in,out] car 前台独占的车辆状态。
 * @param[in] online CDC 双向端点已打开且未挂起；不依赖 DTR。
 */
void InfantryVisionLink(Infantry *car, bool online);

/** @brief 提交同一连接内的连续接收块，支持跨 USB 包及连续多帧。
 * @param[in,out] car 前台独占的车辆状态。
 * @param[in] bytes 至少有 size 个可读字节。
 * @param[in] size 本块 1～255 字节。
 * @param[in] received_ms、now_ms 本机接收和处理时间，单位 ms。
 */
void InfantryVisionInput(Infantry *car, const uint8_t *bytes, size_t size,
                         uint32_t received_ms, uint32_t now_ms);

/** @brief 取回本拍的 SP 状态。观察版和失能状态只回答 IDLE。
 * @param[in] car 最近一次控制后的状态。
 * @param[in] ms 取样时的毫秒值。
 * @param[out] status 成功时写满 43 字节，含小端 CRC16。
 * @return 收到合法请求或主机置 DTR、且姿态新鲜时为 true，失败时不能发包。
 */
bool InfantryVisionStatus(const Infantry *car, uint32_t ms, Vision_Send_s *status);

/** @brief 每 2 ms 调用一次；确认失联、开关或故障后先清除输出。
 * @param[in,out] car 车型状态。
 * @param[in] ms 本机毫秒计数，可自然回绕。
 * @param[in] buses 当前可用总线位，bit0 为 CAN1，bit1 为 CAN2。
 * @param[in] key C 板按键是否按下。
 * @param[in] allow_motion 只读固件固定 false，不能通过遥控修改。
 */
void InfantryStep(Infantry *car, uint32_t ms, unsigned buses, bool key, bool allow_motion);

/** @brief 板级或控制逻辑发现故障时立即撤销许可及所有旧目标。
 * @param[in,out] car 车型状态。
 * @param[in] reason 要显示的停机原因。
 */
void InfantryStop(Infantry *car, StopReason reason);

/** @brief 按固定白名单填写三帧；撤销许可后只产生零值。
 * @param[in] car 最近一次计算的状态。
 * @param[in] ms 准备发送的本机毫秒，发送前再检查来源期限。
 * @param[out] out 三帧空间，调用者只向当前及刚撤销的控制组发帧。
 * @return true 表示目标还有效，false 表示只可发零值。
 */
bool InfantryFrames(const Infantry *car, uint32_t ms, CanCommand out[GROUP_COUNT]);
#endif
