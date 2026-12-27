/** @file wheel_leg_kinematics.h
 * @brief Infantry 单腿几何。主机与目标端共用纯 C 函数，不收发帧、不产生电机命令。
 * @note 以髋轴为原点，x 朝前、z 朝上。大腿和小腿都相对车架正下量角，向前为正。
 *       不检查实车行程、干涉或供电状态。函数无需初始化，输入与输出须分开存放。
 */
#ifndef MC02_WHEEL_LEG_KINEMATICS_H
#define MC02_WHEEL_LEG_KINEMATICS_H

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    WHEEL_LEG_KIN_OK = 0,       /**< 数值计算成功，不代表该姿态允许实车运行。 */
    WHEEL_LEG_KIN_ARGUMENT,     /**< 空指针、数值无效、通道或分支不符。 */
    WHEEL_LEG_KIN_UNREACHABLE,  /**< 超出两段杆的几何范围。 */
    WHEEL_LEG_KIN_SINGULAR      /**< 两杆共线或太接近共线，无法可靠区分弯曲方向。 */
} WheelLegKinematicsStatus_t;

typedef struct {
    int motor_id;         /**< 实际 ID：LF 1、RF 2、RB 3、LB 4。不要传从 0 开始的数组下标。 */
    int sign;             /**< 本路读数向前增大填 +1，向前减小填 -1。零初始化值 0 无效。 */
    double position_rad;  /**< 连续位置读数，rad，与 p0_rad 使用同一基准。 */
    double p0_rad;        /**< 对应杆段朝正下时的读数，rad。调用方提供，库中不保存估计值。 */
} WheelLegPosition_t;

typedef struct {
    double alpha_rad; /**< 大腿 H→K 的绝对角，rad。 */
    double beta_rad;  /**< 小腿 K→W 的绝对角，rad，不是膝关节相对角。 */
} WheelLegAngles_t;

typedef struct {
    double x_m, z_m;       /**< 髋轴到轮心的前向和上向分量，m。 */
    double length_m;       /**< 髋轴至轮心的直线距离，m，不含轮胎。 */
    double swing_rad;      /**< 整条虚拟腿从正下向前的摆角，rad。 */
    double jacobian[2][2]; /**< 轮心对杆角的导数，行 x、z，列 α、β，单位 m/rad。 */
} WheelLegPose_t;

/**
 * @brief 按编号识别同侧大、小腿，把两路读数换算成杆角。只用于外链传动比为 1 的装配。
 * @param[in] first 第一路读数，非空；位置及正下参考均在 ±12.5 rad 内。
 * @param[in] second 同一姿态的另一路，非空；先后顺序不限，调用方核对同步与位置连续性。
 * @param[out] angles 输出连续角，非空；失败时清零，不自动加减整圈。
 * @return OK 或 ARGUMENT。不会判断传入的零位是否经过实车验证。
 */
WheelLegKinematicsStatus_t WheelLegAnglesFromPositions(const WheelLegPosition_t *first,
    const WheelLegPosition_t *second, WheelLegAngles_t *angles);

/**
 * @brief 同时求轮心、腿长、摆角和雅可比，复用同一组杆段投影。
 * @param[in] angles 两个有限的车体系杆角，非空。
 * @param[out] pose 非空；参数错误时全部清零。共线时只保留位置、腿长和摆角供诊断，雅可比清零。
 * @return 仅 OK 时可使用雅可比；另可返回 SINGULAR 或 ARGUMENT。
 */
WheelLegKinematicsStatus_t WheelLegForward(const WheelLegAngles_t *angles, WheelLegPose_t *pose);

/**
 * @brief 按指定的弯曲方向反求两个杆角，结果以 ±π 为界，不负责多圈跟踪。
 * @param[in] x_m 轮心相对髋轴的前向距离，m。
 * @param[in] z_m 轮心相对髋轴的上向距离，m。
 * @param[in] branch 已知姿态中 sin(β−α) 的符号，只接受 +1 或 -1，不能按左右腿猜测。
 * @param[out] angles 非空；任一失败时清零。
 * @return OK、ARGUMENT、UNREACHABLE 或 SINGULAR。
 */
WheelLegKinematicsStatus_t WheelLegInverse(double x_m, double z_m, int branch, WheelLegAngles_t *angles);

#ifdef __cplusplus
}
#endif
#endif
