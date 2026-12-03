/** @file commissioning_friction.h
 * @brief 空仓摩擦轮独立测试，拨弹、云台和底盘不登记。
 */
#ifndef MC02_COMMISSIONING_FRICTION_H
#define MC02_COMMISSIONING_FRICTION_H
#include "config.h"
/** @brief 登记CAN2 ID8左轮、ID4右轮，两台均为直驱M3508。
 * @param[in] config 长期车型配置；空指针、身份错误或部分登记失败返回0。
 * @return 完整登记成功1；失败0，启动清理由ReleaseStartup执行。
 */
uint8_t CommissioningFrictionInit(const Robot_Config_s *config);
/** @brief 左开关下档给总许可，右开关中→上→中完成一次后切换双轮开／关。
 * @note 中档先稳定100ms，上档40～700ms、返回中档稳定40ms；固定600rpm、两轮等幅反向。
 * 左开关离开下档、右下档、失联或许可失效均关闭，恢复后需重新操作完整手势。
 */
void CommissioningFrictionTask(void);
/** @brief 撤销许可、来源与开状态，立即清零两轮参考；用于失联、开关和任务故障。 */
void RobotStopCommissioningFriction(void);
/** @brief 仅在启动未放行时撤销已登记电机；成功1、无法清理0。 */
uint8_t CommissioningFrictionReleaseStartup(void);
#endif
