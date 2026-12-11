/** @file dm_protocol.h
 * @brief DM MIT直接力矩报文的纯C换算；不访问CAN、RTOS或电机参数寄存器。
 * @note 只支持对称P/V/T量程、KP=KD=0的报文，不推断机械限位或安全力矩。
 */
#ifndef MC02_DM_PROTOCOL_H
#define MC02_DM_PROTOCOL_H
#include <stdint.h>

/** @brief 每台电调配置的协议最大绝对值；三项均须为有限正数。 */
typedef struct {
    float position_max; /**< PMAX；用户截图以rad显示，参考轴仍须按具体固件确认。 */
    float velocity_max; /**< VMAX；用户截图以rad/s显示，不使用界面另一个“限速”字段。 */
    float torque_max; /**< TMAX；协议映射上限，不代表允许连续输出的力矩。 */
} DMProtocolRange_t;

/** @brief 一帧反馈的协议读值；不做方向、机械零点或减速比换算。 */
typedef struct {
    float position, velocity, torque;
    uint8_t state; /**< D0高四位的电调状态。 */
    uint8_t motor_id; /**< D0低四位，不等同CAN报文的反馈标识符。 */
    uint8_t mos_temperature, rotor_temperature; /**< 报文原值，当前协议按摄氏度解释。 */
} DMProtocolFeedback_t;

/** @brief 检查对称量程能否用当前float换算表达。
 * @param[in] range 不可为空，值须在FLT_MIN到FLT_MAX/131072之间。
 * @return 1有效；0为空、非有限、非正或超出换算可表达范围。
 */
uint8_t DMProtocolRangeIsValid(const DMProtocolRange_t *range);

/** @brief 编码直接力矩帧；位置、速度、KP和KD目标均为0。
 * @param[in] range 本台电机的P/V/T映射，必须有效。
 * @param[in] torque 有限协议力矩值；超出映射范围时限制到端点。
 * @param[out] frame 至少8字节，成功时写入8字节，失败时不修改。
 * @return 1成功；0为空参数、非法量程或非有限目标。
 * @note 仅生成字节，不发送；0力矩量化为0x7FF，存在半个量化步长的误差。
 */
uint8_t DMProtocolEncodeTorque(const DMProtocolRange_t *range, float torque, uint8_t frame[8]);

/** @brief 按本台电机的量程解码8字节反馈。
 * @param[in] range 本台电机的有效P/V/T映射。
 * @param[in] frame 反馈原始字节，不可为空。
 * @param[in] length 必须为8；短帧及其他长度拒绝。
 * @param[out] feedback 成功时复制完整结果，失败时保持原内容。
 * @return 1成功；0为参数、长度或量程错误。
 */
uint8_t DMProtocolDecodeFeedback(const DMProtocolRange_t *range, const uint8_t *frame,
                                 uint8_t length, DMProtocolFeedback_t *feedback);
#endif
