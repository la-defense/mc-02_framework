/** @file commissioning_integrated_cmd.h
 * @brief 单MC02整车人工调试：开关选择底盘、云台及发射，由一个入口维护许可。
 */
#ifndef COMMISSIONING_INTEGRATED_CMD_H
#define COMMISSIONING_INTEGRATED_CMD_H
#include "config.h"
/** @brief 启动时登记底盘、云台命令及方向反馈，复制规划参数。
 * @param[in] input 长期有效、已校验的车型人工输入配置，不可为空。
 * @return 全部登记成功1，失败0，失败后禁止创建运行任务。
 */
uint8_t CommissioningIntegratedCmdInit(const RobotManualInputConfig_s *input);
/** @brief 单一2ms电机任务调用；人工版只读无线，自瞄版另接USB SP目标。 */
void CommissioningIntegratedCmdTask(void);
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
/** @brief 当前视觉选择：0未接管，1为mode0，2为mode1，3为mode2；仅供只读诊断。 */
extern volatile uint8_t integrated_vision_mode_diag;
#endif
/** @brief 时序或初始化故障时撤销整车许可、清除全部目标和READY资格；人工版重做双中准备，自瞄版需新帧。 */
void RobotStopCommissioningIntegratedCommand(void);
#endif
