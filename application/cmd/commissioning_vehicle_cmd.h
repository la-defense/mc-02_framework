/** @file commissioning_vehicle_cmd.h
 * @brief 单 MC-02 受限整车成对命令入口。导航版需额外的 USB 速度和档位授权，均禁止发射。
 */
#ifndef COMMISSIONING_VEHICLE_CMD_H
#define COMMISSIONING_VEHICLE_CMD_H
#include <stdint.h>
#include "config.h"
/** @brief 登记底盘／云台发布者及方向反馈订阅者。
 * @param[in] input 长期有效且已校验的车型人工输入配置。
 * @return 完整登记成功1，否则0；失败不能进入周期运行。
 */
uint8_t CommissioningVehicleCmdInit(const RobotManualInputConfig_s *input);
/** @brief 由 2 ms 通信任务调用；遥控、所选来源和联合许可通过后成对发布。 */
void CommissioningVehicleCmdTask(void);
/** @brief 时序故障时立即失能并撤销两组目标，不沿速度变化率减速。 */
void RobotStopCommissioningVehicleCommand(void);
#endif
