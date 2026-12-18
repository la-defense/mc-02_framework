/**
 * @file sentinel_chassis_config.h
 * @brief 哨兵底盘的实测几何、保守限值与人工输入映射；配置与主机回归共用的唯一来源。
 * @note 数值来自 2026-11-28 现场实测与约定；滚动方向由推车实测后填入，未确认时保持 0。
 */
#ifndef SENTINEL_CHASSIS_CONFIG_H
#define SENTINEL_CHASSIS_CONFIG_H

#include <stdint.h>
#include "chassis_motion.h"
#include "omni.h"
#include "std_cmd_remote.h"

/* 几何：前后轮触地点 314.32 mm、左右轮触地点 349.65 mm，单位 m。 */
#define SENTINEL_CHASSIS_HALF_WHEELBASE_M 0.157160f
#define SENTINEL_CHASSIS_HALF_TRACK_M 0.174825f
/* 轮直径 152.2 mm（辊子外缘）换算的半径，单位 m。 */
#define SENTINEL_WHEEL_RADIUS_M 0.076100f
/* M3508 配 P19 齿轮箱的减速比。 */
#define SENTINEL_WHEEL_REDUCTION_RATIO 19.0f

/* 受限调试限值；输出限幅与电机转速上限已按 2026-11-28 阶跃实测复核，其余待首次运动后复核。 */
#define SENTINEL_WHEEL_OUTPUT_LIMIT_RAW 8000u // 2026-11-28 阶跃实测：4000 时制动饱和，停车 5～9 秒；8000 后 1～2 秒。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
#define SENTINEL_CHASSIS_MAX_WZ_DEG_S 180.0f // 用户确认小陀螺目标，两秒一圈。
#define SENTINEL_CHASSIS_MAX_MOTOR_SPEED_DEG_S 20000.0f // 避免原10000转子deg/s把180度每秒旋转先行缩小。
#else
#define SENTINEL_CHASSIS_MAX_WZ_DEG_S 90.0f
#define SENTINEL_CHASSIS_MAX_MOTOR_SPEED_DEG_S 10000.0f // 原单项测试转子速度上限。
#endif
#define SENTINEL_CHASSIS_ROTATE_WZ_DEG_S 60.0f
// 实际自旋速度仍受功率和电机速度上限影响，须以现场反馈验收。
#define SENTINEL_CHASSIS_LINEAR_SPEED_M_S 1.0f
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
#define SENTINEL_CHASSIS_ANGULAR_SPEED_RAD_S 3.14159265f // 整车调试手动自转上限180度每秒，原值的两倍。
#else
#define SENTINEL_CHASSIS_ANGULAR_SPEED_RAD_S 1.5707963f
#endif

/* 整车现场调试暂用150W、扣除10W余量；其他构建仍按100W配置。 */
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
#define SENTINEL_CHASSIS_POWER_LIMIT_W 150.0f // 用户授权放宽调试功率，实际可用140W。
#else
#define SENTINEL_CHASSIS_POWER_LIMIT_W 100.0f
#endif
#define SENTINEL_CHASSIS_POWER_MARGIN_W 10.0f
#define SENTINEL_CHASSIS_POWER_FILTER_MS 30.0f
#define SENTINEL_CHASSIS_BUS_VOLTAGE_FALLBACK_V 24.0f
#define SENTINEL_CHASSIS_POWER_SCALE_MIN 0.2f

/* 质量与阻力模型：14.3 kg 为 2026-11-29 实测，后续加设备或弹丸需更新。
 * 阻力系数和风阻面积为待落地辨识的占位值；效率是电驱到机械的估算。 */
#define SENTINEL_CHASSIS_MASS_KG 14.3f
#define SENTINEL_CHASSIS_ROLLING_RESISTANCE 0.02f
#define SENTINEL_CHASSIS_DRAG_AREA_M2 0.0f
#define SENTINEL_CHASSIS_DRIVETRAIN_EFFICIENCY 0.8f

/* 人工运动的变化率与最大间隔；起步与停车是否足够平顺仍待实测。 */
#define SENTINEL_MANUAL_MAX_DT_MS 20u
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
#define SENTINEL_MANUAL_LINEAR_ACCEL_M_S2 4.0f // 1m/s满前进到满后退的规划时间由1.33s缩短到0.50s。
#define SENTINEL_MANUAL_ANGULAR_ACCEL_RAD_S2 6.0f // 到180度每秒的规划加速约0.52s。
#else
#define SENTINEL_MANUAL_LINEAR_ACCEL_M_S2 1.5f
#define SENTINEL_MANUAL_ANGULAR_ACCEL_RAD_S2 1.5f
#endif

/* 任务时序：先取保守值，首次上板后按实测抖动与耗时复核。 */
#define SENTINEL_CHASSIS_TASK_PERIOD_US 5000u
#define SENTINEL_CHASSIS_TASK_BUDGET_US 1000u
#define SENTINEL_CHASSIS_TASK_DEADLINE_MS 20u
#define SENTINEL_CHASSIS_STARTUP_GRACE_MS 100u
#define SENTINEL_CHASSIS_TASK_STACK_WORDS 512u
#if defined(MC02_PROFILE_COMMISSIONING_CHASSIS)
/* 受限底盘的派发周期是 2 ms，电机计算和发送必须与它对齐。 */
#define SENTINEL_MOTOR_COMPUTE_US 2000u
#define SENTINEL_MOTOR_TRANSMIT_US 2000u
#else
#define SENTINEL_MOTOR_COMPUTE_US 1000u
#define SENTINEL_MOTOR_TRANSMIT_US 1000u
#endif

/** @brief 四轮全向轮几何；滚动方向未实测时四项为 0，校验会拒绝。 */
const OmniGeometry_t *SentinelChassisGeometry(void);

/** @brief 底盘转速与电机轴转速上限。 */
const ChassisMotionLimits_s *SentinelChassisMotionLimits(void);

/** @brief 质量与阻力模型；质量取 2026-11-29 实测 14.3 kg，阻力系数待落地辨识。 */
const ChassisMassModelConfig_s *SentinelChassisMassModel(void);

/** @brief 摇杆与键盘到各运动通道的映射。 */
const StdCmdRemoteMap_t *SentinelManualInputMap(void);

#endif // SENTINEL_CHASSIS_CONFIG_H
