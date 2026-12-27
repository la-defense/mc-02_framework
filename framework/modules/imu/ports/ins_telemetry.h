/** @file ins_telemetry.h
 * @brief 姿态任务向已选上层提交样本，接口不决定协议、任务权限或传输方式。
 */
#ifndef INS_TELEMETRY_H
#define INS_TELEMETRY_H

#include "ins_task.h"

/** @brief 同步读取姿态快照，不持有指针，失败时撤销上一次的值。
 * @param[in] attitude 当次有效姿态；NULL 表示源或滤波无效。
 */
void InsPublishAttitude(const INS_t *attitude);

/** @brief 传递原始加速度的来源时间；与姿态解算成败无关。
 * @param[in] acceleration 三轴加速度，单位 m/s²；NULL 表示源无效。
 * @param[in] sequence 来源序列号；源无效时忽略。
 * @param[in] time_ms 来源毫秒时戳；源无效时忽略。
 */
void InsPublishAcceleration(const float acceleration[3], uint32_t sequence, uint32_t time_ms);

#endif /* INS_TELEMETRY_H */
