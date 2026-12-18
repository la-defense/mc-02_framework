/** @file commissioning_vision_gimbal_cmd.h
 * @brief 仅云台视觉诊断命令；主控仍由遥控使能，SP 请求不能控制发射。
 */
#ifndef MC02_COMMISSIONING_VISION_GIMBAL_CMD_H
#define MC02_COMMISSIONING_VISION_GIMBAL_CMD_H

#include "config.h"

/** @brief 校验云台限位并登记唯一命令发布者。
 * @param[in] input 已确认的人工输入配置，借用其命令间隔上限。
 * @return 1 表示登记成功；参数或话题错误返回 0，保持电机失能。
 */
uint8_t CommissioningVisionGimbalCmdInit(const RobotManualInputConfig_s *input);

/** @brief 每个电机拍点读取遥控、视觉、姿态及反馈，并只发布云台命令。 */
void CommissioningVisionGimbalCmdTask(void);

/** @brief 周期故障时撤销来源并发布零力矩命令。 */
void RobotStopCommissioningVisionGimbalCommand(void);

#endif
