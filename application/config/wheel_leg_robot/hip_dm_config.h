/** @file hip_dm_config.h
 * @brief 将四髋截图读值转成显式DM注册配置，只允许接收，不执行注册或发送。
 */
#ifndef WHEEL_LEG_HIP_DM_CONFIG_H
#define WHEEL_LEG_HIP_DM_CONFIG_H
#include "dmmotor.h"

/** @brief 以机器人前进方向为前的位置编号，顺序与截图只读表一致。 */
typedef enum {
    WHEEL_LEG_HIP_LF = 0,
    WHEEL_LEG_HIP_RF,
    WHEEL_LEG_HIP_RB,
    WHEEL_LEG_HIP_LB,
    WHEEL_LEG_HIP_COUNT
} WheelLegHipPosition_t;

/** @brief 单台待登记配置；逻辑CAN1及ID来自记录，协议量程与访问方式显式传入驱动。 */
typedef struct {
    Motor_Init_Config_s motor; /**< OPEN_LOOP、无前馈；方向NORMAL仅保留协议原方向，不表示机械转向已确认。 */
    DMMotorProfile_t profile; /**< P/V/T分别来自该项读值，访问方式固定RX_ONLY。 */
    uint32_t observed_can_bitrate_bps; /**< 工具识别结果；0表示工具未识别，不替代下方配置速率。 */
    uint32_t configured_can_bitrate_bps; /**< 用户确认四台均为1000000；构造函数不写CAN外设或电机参数。 */
} WheelLegHipDmConfig_t;

/** @brief 从截图表构造单台只接收配置，不分配资源、不访问硬件、不发帧。
 * @param[in] position LF/RF/RB/LB枚举；越界拒绝。
 * @param[out] config 不可为空；成功复制完整配置，失败保持原内容。
 * @return OK、INVALID_PARAMETER或INVALID_CONFIG。
 * @note 如将来显式登记，必须调用DMMotorInitWithProfile(&config.motor,&config.profile)，不能退回旧Init。
 *       当前生产车型仍未选择轮腿；本函数不能证明CAN速率、反馈ID或机械方向已在实物验证。
 */
DMMotorStatus_t WheelLegHipBuildDmConfig(WheelLegHipPosition_t position, WheelLegHipDmConfig_t *config);
#endif
