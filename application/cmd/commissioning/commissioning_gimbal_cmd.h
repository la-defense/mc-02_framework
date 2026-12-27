/** @file commissioning_gimbal_cmd.h
 * @brief 受限云台调试的单板人工命令入口。
 */
#ifndef MC02_COMMISSIONING_GIMBAL_CMD_H
#define MC02_COMMISSIONING_GIMBAL_CMD_H

#include "config.h"

/** @brief 登记云台命令发布者并校验人工配置。
 * @return 1 成功；配置无效或话题登记失败返回 0。
 */
uint8_t CommissioningGimbalCmdInit(const RobotManualInputConfig_s *input);

/** @brief 处理一次双开关使能、遥控时效和云台目标。 */
void CommissioningGimbalCmdTask(void);

/** @brief 任务周期失败时撤销人工来源并停止云台。 */
void RobotStopCommissioningGimbalCommand(void);

#endif /* MC02_COMMISSIONING_GIMBAL_CMD_H */
