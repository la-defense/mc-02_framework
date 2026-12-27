/** @file commissioning_gimbal_cmd.h
 * @brief 调度测试只声明任务入口，避免引入与拍点无关的车型参数类型。
 */
#ifndef MC02_HOST_GIMBAL_COMMAND_H
#define MC02_HOST_GIMBAL_COMMAND_H
void CommissioningGimbalCmdTask(void);
void RobotStopCommissioningGimbalCommand(void);
#endif
