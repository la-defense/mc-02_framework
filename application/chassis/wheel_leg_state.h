/** @file wheel_leg_state.h
 * @brief Infantry 单腿的车体系状态。只做代数计算，无历史、无滤波、不访问硬件。
 * @note 使用 wheel_leg_kinematics.h 的角度约定。两段均相对车架正下向前量角，
 *       不叠加车身俯仰或车轮自转。无需初始化；输入和输出须分开存放。
 */
#ifndef MC02_WHEEL_LEG_STATE_H
#define MC02_WHEEL_LEG_STATE_H

#include "wheel_leg_kinematics.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    WHEEL_LEG_STATE_OK = 0,    /**< 四项均可用于数值核对，不代表允许实车运动。 */
    WHEEL_LEG_STATE_ARGUMENT,  /**< 缺少数据、数值无效、通道错误或时间窗无效。 */
    WHEEL_LEG_STATE_SINGULAR,  /**< 原正解判为共线或近共线，不使用该次雅可比。 */
    WHEEL_LEG_STATE_FUTURE,    /**< 至少一路时间晚于本次计算时刻。 */
    WHEEL_LEG_STATE_STALE,     /**< 至少一路反馈太旧。 */
    WHEEL_LEG_STATE_SKEW       /**< 两路时间差超过调用方指定值。 */
} WheelLegStateStatus_t;

typedef struct {
    double alpha_rate_rad_s; /**< 大腿绝对角速度，rad/s。 */
    double beta_rate_rad_s;  /**< 小腿绝对角速度，rad/s，不是相对膝角速度。 */
} WheelLegAngleRates_t;

typedef struct {
    double length_m;         /**< 髋轴至轮心距离，m。 */
    double swing_rad;        /**< 从车架正下向前为正，rad，在 ±π 处折回。 */
    double length_rate_m_s;  /**< 伸长为正，m/s。 */
    double swing_rate_rad_s; /**< 向前摆为正，rad/s，不对折回后的角直接做差。 */
} WheelLegState_t;

typedef struct {
    WheelLegPosition_t position; /**< 含 ID、位置、符号和本次上电基准对应的正下参考。 */
    double velocity_rad_s;       /**< 与 Position 同轴、同帧的原方向读数，未乘 sign，rad/s。 */
    uint64_t sample_us;          /**< 同一单调时钟上的采样时刻，µs；0 表示缺失。 */
} WheelLegHipSample_t;

typedef struct {
    uint64_t now_us;      /**< 计算时刻，µs；非零，不能传尚未扩展回绕的计数器。 */
    uint32_t max_age_us;  /**< 允许的最大样本年龄，µs，必须大于 0。 */
    uint32_t max_skew_us; /**< 两路允许的最大时间差，µs，不得大于 max_age_us；0 要求同刻。 */
} WheelLegSampleWindow_t;

/**
 * @brief 用同一时刻的车体系杆角和角速度计算一条腿的四项状态。
 * @param[in] angles 非空，大、小腿绝对角，rad。
 * @param[in] rates 非空，与 angles 对应的绝对角速度，rad/s。数值均须有限。
 * @param[out] state 非空；仅返回 OK 时有效。其他返回值将非空输出全部清零。
 * @return OK、ARGUMENT 或 SINGULAR。共线时如仅需位置诊断，请另用 WheelLegForward。
 */
WheelLegStateStatus_t WheelLegStateFromAngles(const WheelLegAngles_t *angles,
    const WheelLegAngleRates_t *rates, WheelLegState_t *state);

/**
 * @brief 将同侧两帧已解码的位置和速度换算为单腿状态。仅适用于本项目 1:1 外链。
 * @param[in] first 非空，位置与正下参考在 ±12.5 rad 内，速度在 ±45 rad/s 内。
 * @param[in] second 同侧另一路，要求同上；支持 4/1 或 3/2，顺序不限。
 * @param[in] window 非空，调用方提供同一时钟的时刻和上限，恰好等于上限时接受。
 * @param[out] state 非空；失败时清零。必须先看返回值，禁止把清零当作静止状态。
 * @return WheelLegStateStatus_t。校验时间，不插值或外推；两帧不满足时限则不计算。
 * @note 调用方负责校验帧来源、驱动状态、反馈轴端、零位和连续性。时间检查不能替代这些检查。
 *       此处检查的是反馈显示量程，不是实车运行限速。
 */
WheelLegStateStatus_t WheelLegStateFromFeedback(const WheelLegHipSample_t *first,
    const WheelLegHipSample_t *second, const WheelLegSampleWindow_t *window, WheelLegState_t *state);

#ifdef __cplusplus
}
#endif
#endif
