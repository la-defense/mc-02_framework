/** @file hip_dm_config.c
 * @brief 四髋截图量程到DM只接收配置的适配；不写电机、不启用运动。
 */
#include "hip_dm_config.h"
#include "hip_motor_readback.h"
#include <stddef.h>

#if WHEEL_LEG_RUNTIME_OUTPUTS_ENABLED || WHEEL_LEG_RUNTIME_DRIVER_BINDING_ENABLED
#error "Wheel-leg readback adapter must not open production motor output or registration"
#endif

DMMotorStatus_t WheelLegHipBuildDmConfig(WheelLegHipPosition_t position, WheelLegHipDmConfig_t *config)
{
    if (config == NULL || (unsigned)position >= WHEEL_LEG_HIP_COUNT) return DMMOTOR_STATUS_INVALID_PARAMETER;
    const WheelLegHipReadback_t *source = &WheelLegHipReadbackTable()[position]; // 逐项取值，不用全局DM默认量程。
    if (source->mc02_can_bus != 1u || source->configured_can_bitrate_bps != 1000000u ||
        WHEEL_LEG_HIP_REPORTED_CONTROL_MODE != 1u ||
        source->can_id > 0x7ffu || source->reported_master_id > 0x7ffu)
        return DMMOTOR_STATUS_INVALID_CONFIG; // 位置仍须属于MC-02 CAN1的标准帧MIT电机。
    const WheelLegHipDmConfig_t candidate = {
        .motor = {
            .motor_type = DM8009, // 只登记真实型号，不套用DM4310或承诺统一输出轴能力。
            .output_role = MOTOR_OUTPUT_CHASSIS,
            .controller_setting_init_config = {
                .close_loop_type = OPEN_LOOP,
                .outer_loop_type = OPEN_LOOP,
                .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 只接收配置不猜测机构方向。
                .feedforward_flag = FEEDFORWARD_NONE,
                .enable = 0u
            },
            .can_init_config = {
                .can_bus = PLATFORM_CAN_BUS_1,
                .tx_id = source->can_id,
                .rx_id = source->reported_master_id, // 使用截图Master ID；真实反馈ID仍待核对。
                .identifier_type = CAN_TX_ID_STANDARD
            }
        },
        .profile = {
            .range = {source->pmax_rad,source->vmax_rad_s,source->tmax_nm},
            .access = DMMOTOR_ACCESS_RX_ONLY // 即使误调用Enable/SetRef/置零，也不允许提交报文。
        },
        .observed_can_bitrate_bps = source->observed_can_bitrate_bps,
        .configured_can_bitrate_bps = source->configured_can_bitrate_bps // 使用用户确认的1M，不受工具“未识别”影响。
    };
    if (!DMProtocolRangeIsValid(&candidate.profile.range)) return DMMOTOR_STATUS_INVALID_CONFIG;
    *config = candidate; // 不把限速600、速度环增益、KT_OUT或内部减速比写入运行控制。
    return DMMOTOR_STATUS_OK;
}
