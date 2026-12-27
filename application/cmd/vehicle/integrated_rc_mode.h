/** @file integrated_rc_mode.h
 * @brief 整车开关组合与双下准备确认；纯计算，不直接操作电机或安全状态。
 */
#ifndef INTEGRATED_RC_MODE_H
#define INTEGRATED_RC_MODE_H
#include <stdint.h>
typedef enum {
    INTEGRATED_IDLE=0,
    INTEGRATED_CHASSIS,
    INTEGRATED_FOLLOW,
    INTEGRATED_SPIN,
    INTEGRATED_GIMBAL_ONLY, ///< 左下右中，仅遥控云台；前四档的回读编号保持不变。
} IntegratedMotion_e;
/** @brief READY资格与双下计时；断线或故障后由调用方清零。 */
typedef struct {uint8_t armed, holding;uint32_t since, last_source, last_sequence, switch_generation;} IntegratedRcState_s;
/** @brief ready 为 0 时禁止运动；综合视觉跟踪版的 shooter 始终为 0。 */
typedef struct {uint8_t ready, shooter;IntegratedMotion_e motion;} IntegratedRcMode_s;
/** @brief 用新鲜遥控帧选择模式，双下保持1000ms进入READY但没有动作。
 * @param[in,out] state 单一命令任务持有的状态；失联时清空。
 * @param[in] fresh 输入及原始时间已检查为有效；0立即清除READY资格。
 * @param[in] left 左开关，DBUS上1、下2、中3。
 * @param[in] right 右开关，同左开关编码。
 * @param[in] sequence 无线帧序号，重复读取不能累计准备时间。
 * @param[in] source_ms 无线原始接收时间，允许计数回绕。
 * @param[in] switch_generation 任一开关或链路变化时递增，短暂离档也终止准备计时。
 * @return 本拍完整模式；空状态或非法开关返回全部禁止。
 */
IntegratedRcMode_s IntegratedRcModeStep(IntegratedRcState_s *state,uint8_t fresh,uint8_t left,uint8_t right,
    uint32_t sequence,uint32_t source_ms,uint32_t switch_generation);
#endif
