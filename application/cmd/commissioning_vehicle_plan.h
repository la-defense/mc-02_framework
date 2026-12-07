/** @file commissioning_vehicle_plan.h
 * @brief 整车人工目标纯计算；不读取遥控、时钟或电机，不授予运行许可。
 */
#ifndef COMMISSIONING_VEHICLE_PLAN_H
#define COMMISSIONING_VEHICLE_PLAN_H
#include <stdint.h>
#include "commissioning_gimbal_config.h"

/** @brief 整车人工规划参数，角度用度，平移用m/s，底盘转速用rad/s。 */
typedef struct {
    RobotCommissioningGimbalConfig_s gimbal; ///< 复用单独云台调试的速率与起停配置。
    float pitch_min_deg, pitch_max_deg; ///< 物理pitch软件范围。
    float big_center_deg; ///< 大yaw朝车头正前方时的单圈编码器角。
    int8_t big_sign; ///< 物理左转使编码器增大为+1，否则−1。
    float linear_accel_m_s2, angular_accel_rad_s2; ///< 底盘速度变化上限。
    float follow_kp, follow_max_dps, follow_deadband_deg; ///< 底盘跟随比例、最大转速及停止死区。
    float yaw_slow_deg, yaw_stop_deg; ///< 大yaw偏角增大时，逐渐减小继续向外的瞄准速率。
} VehicleManualConfig_s;

/** @brief 运动规划类型；0保留既有底盘跟随行为。 */
typedef enum {VEHICLE_PLAN_FOLLOW=0,VEHICLE_PLAN_CHASSIS,VEHICLE_PLAN_SPIN,
    VEHICLE_PLAN_GIMBAL_ONLY} VehiclePlanMode_e; ///< 最后一档不请求底盘追随或车头偏角减速。
/** @brief 一拍已经校验来源的输入；摇杆范围−660～660。 */
typedef struct {
    float vx_m_s, vy_m_s; ///< 已按车型映射的底盘本体平移，前／左为正。
    int16_t yaw_stick, pitch_stick;
    float yaw_deg, pitch_deg, big_raw_deg; ///< 当前世界yaw、物理pitch和大yaw单圈角。
    uint32_t now_ms, generation;
    VehiclePlanMode_e mode; ///< 手动底盘、跟随或小陀螺，模式切换时调用方重建状态。
    float requested_wz_rad_s; ///< 手动自转或小陀螺角速度；跟随模式忽略。
    float heading_relative_deg; ///< 枪口相对底盘方向，包含大小yaw；仅小陀螺用于平移换算。
    uint8_t hold_pitch_at_center; ///< 云台尚未回到中位时为1；此时忽略pitch摇杆，目标保持0°。
} VehicleManualInput_s;

/** @brief 交付目标；调用方仍须检查同一代际的联合许可和来源期限。 */
typedef struct {
    float vx_m_s, vy_m_s, wz_rad_s;
    float yaw_deg, pitch_deg;
} VehicleManualOutput_s;

/** @brief 单一命令任务持有的规划状态；首次使用及失能后清零。 */
typedef struct {
    VehicleManualOutput_s output;
    float pitch_rate_dps;
    uint32_t last_ms, generation;
    uint8_t ready;
    uint8_t pitch_centering; ///< 上一拍仍处于回中阶段，完成后留一拍0°目标再接受摇杆。
} VehicleManualState_s;

/** @brief 检查规划参数是否完整、有限且范围正确。
 * @param[in] config 参数，可为空。
 * @return 合法为1，否则0。
 */
uint8_t VehicleManualConfigValid(const VehicleManualConfig_s *config);
/** @brief 用真实间隔规划下一拍；新代际先从当前位置和零底盘速度开始。
 * @param[in,out] state 单一任务持有的状态。
 * @param[in] config 已确认的配置。
 * @param[in] input 新鲜输入，单位见结构说明。
 * @param[out] output 完整成功后才改写，不能与state.output重叠。
 * @return 成功1；空指针、非法数值或超期返回0并保留state/output。
 */
uint8_t VehicleManualPlanStep(VehicleManualState_s *state, const VehicleManualConfig_s *config,
    const VehicleManualInput_s *input, VehicleManualOutput_s *output);
#endif
