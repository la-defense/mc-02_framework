/** @file gimbal_follow.h
 * @brief 双 yaw 追中的纯计算：大 yaw 目标限速移动、小 yaw 相对目标钳位。
 */
#ifndef GIMBAL_FOLLOW_H
#define GIMBAL_FOLLOW_H

#include <stdint.h>

/** @brief 大 yaw 追中的回差状态；首次使用前清零。 */
typedef struct
{
    uint8_t active; ///< 1 表示已进入追中，直到误差小于停止门限。
} GimbalFollowState_t;

/** @brief 按回差和最大角速度逼近总瞄准角。
 * @param[in,out] state 追中状态。
 * @param[in] current_deg 当前大 yaw 角，单位度。
 * @param[in] command_deg 期望总瞄准角，单位度。
 * @param[in] dt_s 本轮时间，单位秒；非正时返回 current。
 * @param[in] max_rate_dps 最大追中角速度，单位度/秒。
 * @param[in] start_deadband_deg 超过该误差才开始追。
 * @param[in] stop_deadband_deg 小于该误差停止追，须不大于 start。
 * @return 新的大 yaw 目标角；数据无效时返回 current。
 */
float GimbalFollowBigStep(GimbalFollowState_t *state, float current_deg, float command_deg,
    float dt_s, float max_rate_dps, float start_deadband_deg, float stop_deadband_deg);

/** @brief 由总瞄准角和大 yaw 角求小 yaw 相对目标。
 * @param[in] command_deg 期望总瞄准角，单位度。
 * @param[in] big_deg 当前大 yaw 角，单位度。
 * @param[in] min_rel_deg 小 yaw 相对下限，单位度。
 * @param[in] max_rel_deg 小 yaw 相对上限，单位度。
 * @return 钳位后的相对目标；输入无效时返回 0。
 */
float GimbalFollowSmallTarget(float command_deg, float big_deg,
    float min_rel_deg, float max_rel_deg);

#endif /* GIMBAL_FOLLOW_H */
