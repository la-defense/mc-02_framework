/** @file commissioning_loader.h
 * @brief 空仓拨弹方向测试；独立固件仅登记一台拨弹电机，摩擦轮没有控制入口。
 */
#ifndef MC02_COMMISSIONING_LOADER_H
#define MC02_COMMISSIONING_LOADER_H
#include <stdint.h>
#include "config.h"
/** @brief 登记CAN2拨弹电机，使用受限速度环与专用用途。
 * @param[in] config 长期车型配置；要求M3508、CAN2、ID7、减速比19。
 * @return 全部成功1，错误0，失败不放行周期。
 */
uint8_t CommissioningLoaderInit(const Robot_Config_s *config);
/** @brief 在通信任务中先检查无线来源、双下和回中使能，再给出有限低速参考。 */
void CommissioningLoaderTask(void);
/** @brief 立即撤销使能、参考与人工来源，时序故障也使用本入口。 */
void RobotStopCommissioningLoader(void);
/** @brief 仅在启动失败且任务尚未放行时撤销已登记电机；成功1，无法安全释放0。 */
uint8_t CommissioningLoaderReleaseStartup(void);
#endif
