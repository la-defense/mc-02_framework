/** @file gimbal_smc.h
 * @brief 连续边界层滑模位置控制；输入为同一输出轴rad、rad/s，输出为驱动原始值。
 */
#ifndef MC02_GIMBAL_SMC_H
#define MC02_GIMBAL_SMC_H
#include <stdint.h>
/** @brief 不依赖电机型号的滑模参数；drive_gain是原始输出／角加速度比例，未标定为惯量。 */
typedef struct {
    float lambda, reach_gain, switch_accel, boundary_rate; ///< 滑模面系数、趋近系数、切换角加速度及边界宽度。
    float drive_gain, angle_deadband_rad; ///< 原始输出比例与连续角度死区。
    float target_rate_max, target_accel_max; ///< 目标导数／二阶导数的绝对上限。
    float rate_filter_s, output_slew_raw_s, output_max; ///< 速度滤波、原始输出变化率和限幅。
    uint32_t max_dt_ms; ///< 超过此间隔则清状态并拒绝输出。
    uint8_t sampled_target; ///< 1：离散角度只估计目标速度；0：连续规划角还估计加速度。
} GimbalSmcConfig_t;
/** @brief 本拍离散目标随附的导数，已换到当前电机控制轴；两个增益均取 0～1。 */
typedef struct {
    float rate_rad_s;    ///< 目标角速度。零速是有效输入，与没有速度数据不同。
    float accel_rad_s2;  ///< 目标角加速度，与目标角、速度来自同一帧。
    float rate_gain;     ///< 速度限幅后的比例；0 表示改用原来的目标角差分。
    float accel_gain;    ///< 加速度限幅后的比例；0 表示不使用该项。
} GimbalSmcTrajectory_t;
/** @brief 单一控制任务保存的历史值；停止时调用Reset，重新运行首帧输出0。 */
typedef struct {
    float target, target_rate, speed, output;
    uint32_t timestamp_ms;
    uint8_t ready;
    uint8_t sampled_target; ///< 上次有效计算所用的输入类型。切换时不跨来源求导。
    uint8_t external_rate; ///< 上一拍是否使用外部给出的目标速度，交接时清掉旧速度历史。
} GimbalSmcState_t;
/** @brief 检查增益和上限有限且为正、间隔为 1～50 ms，输入类型为 0 或 1。
 * @param[in] config 参数，可空。
 * @return 有效1，无效0。
 */
uint8_t GimbalSmcConfigValid(const GimbalSmcConfig_t *config);
/** @brief 清除控制历史。
 * @param[out] state 状态，可空；清除后首帧重新建立时间基准。
 */
void GimbalSmcReset(GimbalSmcState_t *state);
/** @brief 用当前反馈计算滑模输出；本函数不授予电机许可。
 * @param[in,out] state 单一调用者状态。
 * @param[in] config 已确认参数。
 * @param[in] target_rad 同一轴的目标角，单位 rad，不用单圈取模。切换输入类型的首拍只重建目标导数。
 * @param[in] angle_rad 连续轴反馈rad。
 * @param[in] speed_rad_s 与角度同一轴、同方向的rad/s。
 * @param[in] now_ms 本机毫秒；同毫秒只保持上次有限输出。
 * @param[out] output_raw 成功输出；失败写0并清历史。
 * @return 成功1，非法值／长间隔返回0；调用者还须检查反馈原始时刻和实际许可。
 */
uint8_t GimbalSmcUpdate(GimbalSmcState_t *state, const GimbalSmcConfig_t *config,
    float target_rad, float angle_rad, float speed_rad_s, uint32_t now_ms, float *output_raw);
/** @brief 用本拍的可选目标速度和加速度计算同一条滑模控制律。
 * @param[in,out] state 同一根轴的历史值，不能在多根轴之间共享。
 * @param[in] config 原有滑模参数，仍使用该轴的速度、加速度和输出限幅。
 * @param[in] target_rad 与电机反馈同方向的连续目标角，单位 rad。
 * @param[in] angle_rad 当前角度，单位 rad。
 * @param[in] speed_rad_s 当前角速度，单位 rad/s。
 * @param[in] now_ms 本机毫秒，首拍只建时间基准，同毫秒保持上次输出。
 * @param[in] trajectory 仅用于离散目标，调用者检查来源和时效。NULL 等效于 GimbalSmcUpdate。
 * @param[out] output_raw 非空，返回本拍驱动原始值。
 * @return 成功为 1。无效输入或间隔过长返回 0，输出指针有效时清零输出和历史。
 */
uint8_t GimbalSmcUpdateTrajectory(GimbalSmcState_t *state, const GimbalSmcConfig_t *config,
    float target_rad, float angle_rad, float speed_rad_s, uint32_t now_ms,
    const GimbalSmcTrajectory_t *trajectory, float *output_raw);
#endif
