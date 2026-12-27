/** @file pre_scheduler.h
 * @brief 调度器启动前的复位状态恢复、任务周期与监控资源预检。
 */
#ifndef ROBOT_PRE_SCHEDULER_H
#define ROBOT_PRE_SCHEDULER_H

#include "config.h"

/** @brief 处理复位锁定并准备周期监控，不创建任务、不授予运行许可。
 * @param[in] robot_config 已经通过本次车型预检的只读配置。
 * @return 1 为监控准备完成，0 时调用者必须沿原有失败路径关闭受控输出。
 */
uint8_t RobotPrepareMonitoring(const Robot_Config_s *robot_config);

#endif /* ROBOT_PRE_SCHEDULER_H */
