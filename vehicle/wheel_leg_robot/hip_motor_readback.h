/** @file hip_motor_readback.h
 * @brief 由motor_readback.json生成的DM8009只读参数，不是运行电机配置。
 * @note 不得手改；运行tools/wheel_leg/generate_motor_readback.py更新。
 * 逐实例只接收适配见hip_dm_config；实帧、方向和零点仍待验证，不能据此使能。
 */
#ifndef WHEEL_LEG_HIP_MOTOR_READBACK_H
#define WHEEL_LEG_HIP_MOTOR_READBACK_H
#include <stdint.h>
#define WHEEL_LEG_HIP_READBACK_COUNT 4u
#define WHEEL_LEG_RUNTIME_OUTPUTS_ENABLED 0u
#define WHEEL_LEG_RUNTIME_DRIVER_BINDING_ENABLED 0u
#define WHEEL_LEG_DRIVER_PROFILE_COMPATIBLE 0u
#define WHEEL_LEG_HIP_DIRECTIONS_CONFIRMED 0u
#define WHEEL_LEG_HIP_ZERO_OFFSETS_CONFIRMED 0u
#define WHEEL_LEG_HIP_READBACK_JSON_SHA256 "3b67bd50de2563ac766b97d57e6e488ae27e5e8e40c368572b216b92dc192617"
#define WHEEL_LEG_HIP_POSITION_MAPPING_CONFIRMED 1u
#define WHEEL_LEG_HIP_REPORTED_CONTROL_MODE 1u
#define WHEEL_LEG_HIP_REPORTED_POLE_PAIRS 21u
typedef struct {
    const char *position; /**< LF/RF/RB/LB，用户确认的物理位置，不含转向符号。 */
    uint16_t can_id,reported_master_id; /**< 截图读值；尚未用真实反馈帧核对。 */
    uint8_t mc02_can_bus; /**< 本车髋关节仅接MC-02 CAN1。 */
    uint32_t observed_can_bitrate_bps; /**< 0为工具未识别，不等于实际速率未知；配置速率另存。 */
    float pmax_rad,vmax_rad_s,tmax_nm; /**< MIT映射最大绝对值，不是机械限位或安全输出限幅。 */
    float internal_reduction_ratio; /**< 界面内部减速比，与JSON中的齿轮系数分开记录。 */
    float phase_resistance_ohm,phase_inductance_h,flux_linkage_wb; /**< 电阻/电感已由mΩ/µH换到SI单位。 */
    float viscous_coefficient_raw; /**< 界面未显示单位，暂不进入动力学模型。 */
    float identified_inertia_kg_m2; /**< 电机辨识惯量，参考轴待确认，不能替代整车/腿惯量。 */
    float speed_limit_raw; /**< 界面“限速”原值，单位待核实，不等于VMAX。 */
    float velocity_kp_raw,velocity_ki_raw; /**< 界面速度环参数，不是MIT报文KP/KD。 */
    uint32_t configured_can_bitrate_bps; /**< 用户确认的实际速率；四台1M，不由识别状态回退。 */
} WheelLegHipReadback_t;
/** @brief 取得四台电机的只读截图参数，顺序为LF/RF/RB/LB。
 * @return 长期有效的4项常量表；没有初始化、写参数、发CAN或运动使能副作用。
 */
static inline const WheelLegHipReadback_t *WheelLegHipReadbackTable(void)
{
    static const WheelLegHipReadback_t motors[WHEEL_LEG_HIP_READBACK_COUNT] = {
        {"LF",1u,1u,1u,1000000u,
            12.5f,45.0f,54.0f,9.0f,
            0.144639f,0.0000598869f,0.0043017f,
            0.00126392f,0.000254155f,600.0f,0.0068f,0.002f,
            1000000u,
        },
        {"RF",2u,2u,1u,0u,
            12.5f,45.0f,54.0f,9.0f,
            0.157094f,0.0000627402f,0.00438342f,
            0.000823049f,0.000232423f,143.724f,0.0091955f,0.019635f,
            1000000u,
        },
        {"RB",3u,3u,1u,0u,
            12.5f,45.0f,54.0f,9.0f,
            0.157382f,0.0000629705f,0.00450981f,
            0.000787632f,0.00022797f,140.172f,0.00772583f,0.019635f,
            1000000u,
        },
        {"LB",4u,4u,1u,0u,
            12.5f,45.0f,54.0f,9.0f,
            0.158201f,0.0000639847f,0.0043441f,
            0.000862523f,0.000237646f,145.053f,0.00828083f,0.019635f,
            1000000u,
        },
    };
    return motors;
}
#endif
