/**
* @file ins_task.h
* @brief 声明 IMU 姿态解算任务和姿态数据。
* 启动协调任务调用 INS_Init，随后 INS 专属任务以1kHz调用 INS_Task。
* 角度使用度，角速度使用 rad/s，加速度使用 m/s²。
* @author Wang Hongxi
* @author annotation and modification by NeoZeng
 * @version V2.0.0
* @date 2022/2/23
 */
#ifndef __INS_TASK_H
#define __INS_TASK_H

#include "stdint.h"
#include "../../platform/api/platform_resources.h"

/* 用 enum 而非宏定义坐标轴索引, 避免 X/Y/Z 宏污染全局预处理器
 * (曾与 CMSIS core_cm7.h 位域成员 Z 冲突) */
enum
{
    X = 0,
    Y = 1,
    Z = 2
};

#define INS_TASK_PERIOD 1

typedef struct
{
    float Gyro[3];  // x/y/z 轴角速度，单位 rad/s
    float Accel[3]; // x/y/z 轴加速度，单位 m/s²，包含重力
    float Roll;
    float Pitch;
    float Yaw;
    float YawTotalAngle;
} attitude_t; // 姿态角单位度；YawTotalAngle 会累积多圈转动

typedef struct
{
    float q[4]; // q0、q1、q2、q3 四元数估计值

    float MotionAccel_b[3]; // 去掉重力后的机体坐标系加速度，单位 m/s²
    float MotionAccel_n[3]; // 同一加速度转到导航坐标系后的结果，单位 m/s²

    float AccelLPF; // 加速度低通滤波时间参数，单位 s

    // bodyframe在绝对系的向量表示
    float xn[3];
    float yn[3];
    float zn[3];

    // 加速度在机体系和XY两轴的夹角
    // float atanxz;
    // float atanyz;

    // IMU 测量数据
    float Gyro[3];  // x/y/z 轴角速度，单位 rad/s
    float Accel[3]; // x/y/z 轴加速度，单位 m/s²
    // 位姿
    float Roll;
    float Pitch;
    float Yaw;
    float YawTotalAngle;

    uint8_t init;
} INS_t;

/** @brief 电机外部反馈使用的 INS 一致快照，角度为 rad、角速度为 rad/s。 */
typedef struct
{
    float yaw_rad; /**< 当前偏航角，单位 rad。 */
    float yaw_total_rad; /**< 启动基准后的多圈偏航角，单位 rad。 */
    float pitch_rad; /**< 当前俯仰角，单位 rad。 */
    float gyro_rad_s[3]; /**< 机体系 x/y/z 角速度，单位 rad/s。 */
    attitude_t attitude; /**< 同一份样本的完整姿态，供保留度制的应用消息使用。 */
    uint32_t timestamp_ms; /**< 对应 BMI088 样本的本机接收时刻，允许为0。 */
    uint32_t sequence; /**< 对应 BMI088 样本序号，0 表示尚无有效样本。 */
    uint8_t valid; /**< 姿态和角速度均通过本轮有限值检查时为1。 */
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    float q[4]; /**< 与本次角度和陀螺读数对应的原始姿态四元数，顺序 w、x、y、z。 */
#endif
} INS_Control_Snapshot_s;

/* 用于修正安装误差的参数 */
typedef struct
{
    uint8_t flag;

    float scale[3];

    float Yaw;
    float Pitch;
    float Roll;
} IMU_Param_t;

/** @brief 启动阶段选择姿态任务使用的逻辑 IMU。
 * @param[in] port 车型配置的逻辑编号。
 * @return 1 为板级绑定存在，0 为编号无效或姿态任务已经初始化。
 * @note 在 INS_Init 之前串行调用；失败时保留此前选择，不操作传感器。
 */
uint8_t INS_ConfigureSensor(PlatformImuPort_t port);

/**
* @brief 注册 BMI088 并准备姿态解算所需的滤波器。
* @return 返回内部姿态数据地址；初始姿态计算或卡尔曼滤波器初始化失败时返回 NULL。
* @note 先调用 INS_ConfigureSensor，再由启动协调任务调用。
*       IMU 注册、姿态初始化或滤波器初始化失败均返回 NULL，重复调用保持失败；
*       返回 NULL 时关闭加热并撤销 IMU／标定许可，业务不得使用旧姿态。
 */
attitude_t *INS_Init(void);

/**
* @brief 读取一份新样本，更新姿态和视觉上行数据。
* @note 由 INS 专属任务每 1 ms 调用。样本无效时清除有效状态；综合视觉版跳过该次上行。
 */
void INS_Task(void);

/**
* @brief 取得 INS 内部姿态数据的地址，不会重新初始化。
* @return INS 开始初始化后返回内部地址；调用者不要释放，内容由 INS_Task 更新。
 */
attitude_t *INS_GetAttitude(void);

/** @brief 在 INS 任务启动前取得长期有效的内部存储地址；此时内容尚未准备好。 */
attitude_t *INS_GetStorage(void);

/**
 * @brief 复制一份供电机控制读取的姿态／角速度快照。
 * @param[out] snapshot 接收输出；空指针返回0，非空时复制当前快照，包括无效标记。
 * @return 快照当前有效时返回1；尚未初始化、采样无效或输出为空时返回0。
 * @note 读取不会刷新样本时间；调用者还须检查快照年龄。函数在短临界区内复制。
 */
uint8_t INSGetControlSnapshot(INS_Control_Snapshot_s *snapshot);

/**
* @brief 根据陀螺仪角速度推进四元数。
* @param q 至少包含4个可写 float，顺序为 q0、q1、q2、q3。
* @param gx x轴角速度，单位 rad/s。
* @param gy y轴角速度，单位 rad/s。
* @param gz z轴角速度，单位 rad/s。
* @param dt 与上次更新的间隔，单位 s。
* @note 不检查空指针或数组长度。
 */
void QuaternionUpdate(float *q, float gx, float gy, float gz, float dt);

/**
* @brief 将四元数换成 ZYX 顺序的偏航、俯仰和横滚角。
* @param q 至少包含4个 float，顺序为 q0、q1、q2、q3。
* @param Yaw 接收偏航角的可写地址，单位度。
* @param Pitch 接收俯仰角的可写地址，单位度。
* @param Roll 接收横滚角的可写地址，单位度。
* @note 不检查空指针或数组长度。
 */
void QuaternionToEularAngle(float *q, float *Yaw, float *Pitch, float *Roll);

/**
* @brief 将 ZYX 顺序的偏航、俯仰和横滚角换成四元数。
* @param Yaw 偏航角，单位度。
* @param Pitch 俯仰角，单位度。
* @param Roll 横滚角，单位度。
* @param q 接收 q0、q1、q2、q3 的可写数组，至少包含4个 float。
* @note 不检查空指针或数组长度。
 */
void EularAngleToQuaternion(float Yaw, float Pitch, float Roll, float *q);

/**
* @brief 使用四元数把三维向量从机体坐标系转到导航坐标系。
* @param vecBF 至少包含3个 float 的输入数组。
* @param vecEF 至少包含3个 float 的可写输出数组。
* @param q 至少包含4个 float 的姿态四元数。
* @note 不检查空指针或数组长度。
 */
void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q);

/**
* @brief 使用四元数把三维向量从导航坐标系转到机体坐标系。
* @param vecEF 至少包含3个 float 的输入数组。
* @param vecBF 至少包含3个 float 的可写输出数组。
* @param q 至少包含4个 float 的姿态四元数。
* @note 不检查空指针或数组长度。
 */
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q);

#endif
