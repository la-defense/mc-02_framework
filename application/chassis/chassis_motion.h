/**
 * @file chassis_motion.h
 * @brief 四轮底盘运动计算所用的模式、安装参数、速度范围和输出。
 *
 * ChassisTask 提供本次运动要求，使用启动时准备好的几何取回四轮目标。
 * 输入、设置和输出要分开存放，计算期间不能改写输入和设置。
 */
#ifndef CHASSIS_MOTION_H
#define CHASSIS_MOTION_H

#include <stdint.h>
#include "mecanum.h"
#include "omni.h"

/** @brief 选择底盘怎样转动，各有效模式下都计算平移速度。 */
typedef enum
{
    CHASSIS_MOTION_MODE_INVALID = 0, ///< 模式未设置，计算失败。
    CHASSIS_MOTION_MODE_NO_FOLLOW,   ///< 不主动转动。
    CHASSIS_MOTION_MODE_FOLLOW,      ///< 按云台与底盘的角度差计算跟随转速。
    CHASSIS_MOTION_MODE_ROTATE,      ///< 使用设置中的旋转转速。
} ChassisMotionMode_e;

/** @brief 按云台方向给出的平移速度，以及云台与底盘的角度差。 */
typedef struct
{
    float vx_mm_s;             ///< 前进速度，mm/s（毫米/秒）。
    float vy_mm_s;             ///< 旧消息的横移速度，向右为正，mm/s。
    float requested_wz_deg_s;  ///< 不跟随模式请求的底盘角速度，deg/s。
    float offset_angle_deg;    ///< 旧消息的方向角，向右转为正，-180～180 deg，含两端。
    ChassisMotionMode_e mode;
} ChassisMotionInput_s;

/** @brief 选择底盘几何计算模型。
 * @note 车型构建只能选择与当前固件编译进来的运动学实现相匹配的类型。
 */
typedef enum
{
    CHASSIS_MOTION_MODEL_MECANUM = 0, ///< 使用麦克纳姆轮运动学。
    CHASSIS_MOTION_MODEL_OMNI = 1,    ///< 使用四轮全向轮运动学。
} ChassisMotionModel_e;

/**
 * @brief 底盘模型和公共减速比。只读取选中的轮组几何，尺寸采用前左上坐标下的 m。
 */
typedef struct
{
    float reduction_ratio;           ///< 电机轴转速与轮子转速之比。
    ChassisMotionModel_e model;      ///< 当前底盘采用的计算模型。
    MecanumGeometry_t mecanum;        ///< 麦轮几何，仅麦轮使用，长度单位为米。
    OmniGeometry_t omni;             ///< 全向轮模型使用，长度单位为米。
} ChassisMotionGeometry_s;

/** @brief 由只读车型配置准备的轮速投影、模型和减速比。 */
typedef struct
{
    ChassisWheelProjector_t projector; ///< 四轮输出轴投影，准备失败时不可用。
    ChassisMotionModel_e model;        ///< 选择对应的轮序和符号约定。
    float reduction_ratio;             ///< 电机轴转速与轮轴转速之比。
} ChassisMotionPrepared_s;

/** @brief 底盘功率限幅参数；limit_w 为 0 时关闭限幅。 */
typedef struct
{
    float limit_w;                  ///< 规则允许的底盘功率上限，单位 W；0 表示不启用。
    float margin_w;                 ///< 留在上限以下的余量，单位 W，须小于上限。
    float filter_ms;                ///< 功率限幅缩放的平滑时间常数，单位 ms。
    float fallback_bus_voltage_v;   ///< 母线电压读数无效时的回退值，单位 V。
    float min_scale;                ///< 缩放系数的下限，范围 (0, 1]。
} ChassisPowerLimitConfig_s;

/** @brief 底盘和电机轴的转速设置，单位均为 deg/s（度/秒）。 */
typedef struct
{
    uint8_t configured;             ///< 非0表示设置已准备好；为0时计算失败。
    float max_wz_deg_s;             ///< 底盘转速的最大绝对值，必须大于0。
    float rotate_wz_deg_s;          ///< 旋转模式转速，可正可负，绝对值不超过 max_wz_deg_s。
    float max_motor_speed_deg_s;    ///< 电机轴转速的最大绝对值，必须大于0。
    ChassisPowerLimitConfig_s power; ///< 功率限幅参数；limit_w 为 0 时不参与计算。
} ChassisMotionLimits_s;

/** @brief 本次计算得到的底盘转速和四轮电机轴目标速度。 */
typedef struct
{
    uint8_t valid;    ///< 1=计算成功；0=结果不能使用。
    float wz_deg_s;   ///< 底盘转速，deg/s；四轮共同降速时也随之减小。
    /* 左前、右前、左后、右后，单位为电机轴 deg/s，已计入减速比。 */
    float motor_speed_deg_s[4];
} ChassisMotionOutput_s;

/** @brief 将一个平移参照下的底盘中心速度转到底盘本体坐标。
 * @param[in] source 转换前速度，前进及左移为 m/s，绕上轴为 rad/s。
 * @param[in] frame_heading_rad 参照正前方相对底盘正前方的角，左转为正，范围 [-π, π]。
 * @param[out] body 成功时写入本体坐标速度，角速度保持原值；允许与 source 指向同一对象。
 * @return 1 成功；空指针、非有限值或角度越界返回 0，保持原输出。
 */
uint8_t ChassisMotionRotateToBody(const ChassisTwist_t *source, float frame_heading_rad,
                                   ChassisTwist_t *body);

/**
 * @brief 将平移和转动要求换算为四轮电机轴目标速度，并检查允许的速度范围。
 * @param[in] input 本次运动要求；NULL 时失败。
 * @param[in] geometry 安装尺寸和减速比；NULL 时失败。
 * @param[in] limits 转速设置；NULL、未准备好或数值不合要求时失败。
 * @param[out] output 计算结果；NULL 时失败。
 * @return 1=成功，output->valid 为1；0=失败，非 NULL 的 output 各项清零。
 * @note 所有浮点参数都不能是 NaN 或无穷大，计算中出现这类结果也会失败。
 *       运动输入和转速配置必须有效，轮组几何按所选模型检查。
 *       有轮子超过转速上限时，四轮和输出 wz_deg_s 按同一比例减小。
 *       若仍无法把结果保持在允许范围内，返回失败。
 */
uint8_t ChassisMotionCalculate(const ChassisMotionInput_s *input,
                               const ChassisMotionGeometry_s *geometry,
                               const ChassisMotionLimits_s *limits,
                               ChassisMotionOutput_s *output);

/** @brief 启动或更换车型几何时检查参数并准备轮速投影。
 * @param[in] geometry 按当前固件编译选项提供的安装尺寸和减速比。
 * @param[out] prepared 调用者提供的只读运行配置；失败时投影标为不可用。
 * @return 1 成功，0 为指针、几何或选择的模型无效。
 */
uint8_t ChassisMotionPrepare(const ChassisMotionGeometry_s *geometry, ChassisMotionPrepared_s *prepared);

/** @brief 为电机反馈准备底盘速度估算系数。
 * @param[in] geometry 与目标计算共用的轮组安装尺寸，长度为米。
 * @param[out] estimator 按电机槽位接受左前、右前、左后、右后的驱动输出轴 rad/s；失败时标为不可用。
 * @return OK，或表示几何无效、模型未编入的错误。
 */
ChassisKinematicsStatus_t ChassisMotionPrepareVelocityEstimator(const ChassisMotionGeometry_s *geometry,
    ChassisVelocityEstimator_t *estimator);

/** @brief 取得旧电机轴转速接口到驱动输出轴转速的换算系数。
 * @param[in] prepared 已成功准备的运动配置，不可为 NULL。
 * @return 旧接口的电机轴 deg/s 乘此值，得到驱动输出轴 rad/s。
 */
float ChassisMotionRotorToOutputScale(const ChassisMotionPrepared_s *prepared);

/** @brief 使用启动时的投影计算目标，保留原有模式、单位与限速检查。
 * @param[in] input 本次运动要求。
 * @param[in] prepared 与当前车辆几何一致的运行配置。
 * @param[in] limits 车型的转速限制。
 * @param[out] output 计算结果；失败时非空输出清零。
 * @return 1 表示全部四轮目标有效，0 表示参数或计算结果无效。
 */
uint8_t ChassisMotionCalculatePrepared(const ChassisMotionInput_s *input,
    const ChassisMotionPrepared_s *prepared, const ChassisMotionLimits_s *limits, ChassisMotionOutput_s *output);

/** @brief 校验功率限幅参数。
 * @param[in] config 待检查参数；可为 NULL。
 * @return 1 表示参数可用；limit_w 为 0 时表示关闭限幅，也返回 1。
 */
uint8_t ChassisPowerLimitConfigValid(const ChassisPowerLimitConfig_s *config);

/** @brief 由功率估计计算轮速缩放系数，并按滤波时间常数平滑。
 * @param[in] config 功率限幅参数；NULL、未启用或数据无效时返回 1。
 * @param[in] power_w 当前功率估计，单位 W。
 * @param[in] previous_scale 上一轮缩放，范围 (0, 1]。
 * @param[in] dt_s 距上一轮的秒数；非正时保留上一轮缩放。
 * @return 缩放系数，范围 [min_scale, 1]。
 */
float ChassisPowerLimitScale(const ChassisPowerLimitConfig_s *config, float power_w,
    float previous_scale, float dt_s);

/** @brief 用一阶低通近似窗口平均功率，供 10 Hz 结算前的诊断使用。
 * @param[in] previous 上一轮平均值，单位 W。
 * @param[in] power_w 本次瞬时功率，单位 W。
 * @param[in] dt_s 距上一轮的秒数。
 * @param[in] window_ms 期望平均窗口，单位 ms。
 * @return 新的平均值；输入无效时保留上一轮。
 */
float ChassisPowerAverage(float previous, float power_w, float dt_s, float window_ms);

/** @brief 底盘质量与阻力模型参数；只用于功率预测和加速度规划。 */
typedef struct
{
    float mass_kg;                  ///< 整车质量（含电池），单位 kg。
    float rolling_resistance;       ///< 滚动阻力系数，无量纲。
    float drag_area_m2;             ///< 风阻系数乘迎风面积 Cd·A，单位 m²；低速可置 0。
    float drivetrain_efficiency;    ///< 传动与电驱效率，范围 (0, 1]。
    float gravity_m_s2;             ///< 重力加速度，单位 m/s²。
} ChassisMassModelConfig_s;

/** @brief 校验质量模型参数；质量、效率和重力必须为正，阻力系数不得为负。 */
uint8_t ChassisMassModelValid(const ChassisMassModelConfig_s *config);

/** @brief 按质量模型估算匀速/加速时的机械功率需求（折算到电侧）。
 * @param[in] config 质量模型参数。
 * @param[in] speed_m_s 车速，单位 m/s；非正时返回 0。
 * @param[in] accel_m_s2 纵向加速度，单位 m/s²。
 * @return 估算电功率，单位 W；参数无效时返回 0。
 */
float ChassisMassModelPowerW(const ChassisMassModelConfig_s *config, float speed_m_s, float accel_m_s2);

/** @brief 在给定功率预算下，按质量模型允许的最大加速度。
 * @param[in] config 质量模型参数。
 * @param[in] speed_m_s 当前车速，单位 m/s。
 * @param[in] power_budget_w 电功率预算，单位 W。
 * @return 加速度上限，单位 m/s²；低速或无效参数时返回一个很大的值，表示不由模型限制。
 */
float ChassisMassModelAccelLimit(const ChassisMassModelConfig_s *config, float speed_m_s,
    float power_budget_w);

#endif
