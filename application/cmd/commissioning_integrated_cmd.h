/** @file commissioning_integrated_cmd.h
 * @brief 单MC02整车调试：开关选择底盘、云台及发射，综合版另接视觉来源。
 */
#ifndef COMMISSIONING_INTEGRATED_CMD_H
#define COMMISSIONING_INTEGRATED_CMD_H
#include "config.h"
/** @brief 启动时登记底盘、云台命令及方向反馈，复制规划参数。
 * @param[in] input 长期有效、已校验的车型人工输入配置，不可为空。
 * @return 全部登记成功1，失败0，失败后禁止创建运行任务。
 */
uint8_t CommissioningIntegratedCmdInit(const RobotManualInputConfig_s *input);
/** @brief 单一2ms电机任务调用；读取无线与可选视觉、选来源、发布运动并更新发射，不接键鼠。 */
void CommissioningIntegratedCmdTask(void);
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
/** @brief 由 RobotTask 在视觉模块启动后调用，提交一帧 SP 状态，不下发控制指令。
 * @note 只使用新鲜有效的同一份 IMU 样本，姿态无效或欧拉角变化率无法求解时不重发旧帧。
 *       模式 1 表示此刻允许新的合法视觉请求接管，不表示主控已执行任何指令。
 */
void CommissioningIntegratedVisionSend(void);
#endif
/** @brief 时序或初始化故障时撤销整车许可、清除全部目标和READY资格，恢复须重新双下。 */
void RobotStopCommissioningIntegratedCommand(void);
#endif
