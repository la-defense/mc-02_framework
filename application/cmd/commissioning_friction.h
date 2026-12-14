/** @file commissioning_friction.h
 * @brief 空仓摩擦轮／发射联动测试；联动构建增加拨弹，均不登记云台和底盘。
 */
#ifndef MC02_COMMISSIONING_FRICTION_H
#define MC02_COMMISSIONING_FRICTION_H
#include "config.h"
/** @brief 登记CAN2 ID8左轮、ID4右轮，两台均为直驱M3508；联动构建另登记CAN2 ID7、减速19的M3508。
 * @param[in] config 长期车型配置；空指针、身份错误或部分登记失败返回0。
 * @return 完整登记成功1；失败0，启动清理由ReleaseStartup执行。
 */
uint8_t CommissioningFrictionInit(const Robot_Config_s *config);
/** @brief 左开关下档给总许可，右开关中→上→中完成一次后切换双轮开／关。
 * @note 中档先稳定100ms，上档40～700ms、返回中档稳定40ms；本轮固定6000rpm、两轮等幅反向。
 * 正常关手势先停拨弹、再用3秒速度轨迹主动制动，5rpm内稳定100ms即卸力；4秒未停稳记超时并停驱动。
 * 左开关离开下档、右下档、失联或许可失效均直接关闭，恢复后需重新操作完整手势。
 * 联动构建双轮误差在5%内持续100ms、拨轮再回中100ms后，拨轮正反控制拨弹±6rad/s。
 */
void CommissioningFrictionTask(void);
/** @brief 独立版撤销许可和来源并停发射；整车版仅清零发射驱动，全局许可由整车仲裁者撤销。 */
void RobotStopCommissioningFriction(void);
/** @brief 仅在启动未放行时撤销已登记电机；成功1、无法清理0。 */
uint8_t CommissioningFrictionReleaseStartup(void);
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
#include "remote_control.h"
/** @brief 查询开启或正常制动是否仍需发射功能许可，不改变状态。
 * @param[in] on 当前右上持续请求。
 * @return 需要许可1，完全停机0。
 */
uint8_t CommissioningFrictionExternalNeedsPermit(uint8_t on);
/** @brief 仅整车仲裁者在等待当前代际的新无线来源时调用；发射全部卸力，保留正常制动状态，清除拨弹回中资格。 */
void CommissioningFrictionExternalSuspend(void);
/** @brief 仅由整车唯一仲裁者调用，沿用双轮／拨弹与主动制动，不发布全局安全请求。
 * @param[in] remote 当前真实无线输入，不能为空，最终提交时再次检查。
 * @param[in] on 右上持续请求；0正常制动，硬停止调用RobotStopCommissioningFriction。
 * @param[in] generation 本轮已发布人工来源对应的安全代际。
 * @return 正常执行或停稳1；反馈、代际、提交或制动超时失败0，由调用方撤销整车动作。
 */
uint8_t CommissioningFrictionExternalStep(const RemoteControlSnapshot_s *remote,uint8_t on,uint32_t generation);
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
/** @brief 自瞄版沿用6000rpm双轮；首份mode 2立即按已确认送料方向给6rad/s，后续mode 1/2持续。
 * @param[in] remote 当前有效无线帧，提交前重新核对原来源。
 * @param[in] on mode 1/2为1；mode 0由整车入口直接停止，不调用本函数。
 * @param[in] feed 仅新鲜合法mode 2为1；mode 1保留已开始的自动送料。
 * @param[in] generation 本轮安全代际。
 * @return 1为当前双轮参考已提交或正常停稳，0为失去反馈、许可或提交失败。
 */
uint8_t CommissioningFrictionExternalAimStep(const RemoteControlSnapshot_s *remote,uint8_t on,
    uint8_t feed,uint32_t generation);
#endif
#endif
#endif
