/**
 * @file sentinel_chassis_config.c
 * @brief 保存哨兵底盘实测几何、保守限值与人工映射；数值含义见头文件。
 */
#include "sentinel_chassis_config.h"
#include "remote_control.h"

/* 轮序与底盘运动计算一致：左前、右前、左后、右后。 */
/* 2026-11-28 晚按新编号重做手转方向后，把每个轮子的物理前进统一为输出正方向。
 * 前进时四个轮子都向车头滚动，因此 drive_x 全为正；左移与自转的分量按 45° 全向轮
 * 的对角线关系取符号：左前与右后同号，右前与左后同号。45° 单排全向轮取单位向量。 */
static const OmniGeometry_t sentinel_omni_geometry = {
    .wheels = {
        [0] = {
            .x_m = SENTINEL_CHASSIS_HALF_WHEELBASE_M, // 左前在中心前方。
            .y_m = SENTINEL_CHASSIS_HALF_TRACK_M, // 左前在中心左侧。
            .drive_x = 0.70710678f, // 前进时为正。
            .drive_y = -0.70710678f, // 左移时为负。
            .radius_m = SENTINEL_WHEEL_RADIUS_M,
        },
        [1] = {
            .x_m = SENTINEL_CHASSIS_HALF_WHEELBASE_M, // 右前。
            .y_m = -SENTINEL_CHASSIS_HALF_TRACK_M,
            .drive_x = 0.70710678f, // 前进与左移时都为正。
            .drive_y = 0.70710678f,
            .radius_m = SENTINEL_WHEEL_RADIUS_M,
        },
        [2] = {
            .x_m = -SENTINEL_CHASSIS_HALF_WHEELBASE_M, // 左后。
            .y_m = SENTINEL_CHASSIS_HALF_TRACK_M,
            .drive_x = 0.70710678f, // 前进与左移时都为正。
            .drive_y = 0.70710678f,
            .radius_m = SENTINEL_WHEEL_RADIUS_M,
        },
        [3] = {
            .x_m = -SENTINEL_CHASSIS_HALF_WHEELBASE_M, // 右后。
            .y_m = -SENTINEL_CHASSIS_HALF_TRACK_M,
            .drive_x = 0.70710678f, // 前进时为正。
            .drive_y = -0.70710678f, // 左移时为负。
            .radius_m = SENTINEL_WHEEL_RADIUS_M,
        },
    },
};

static const ChassisMotionLimits_s sentinel_motion_limits = {
    .configured = 1u, // 限值来自本次约定的保守值。
    .max_wz_deg_s = SENTINEL_CHASSIS_MAX_WZ_DEG_S,
    .rotate_wz_deg_s = SENTINEL_CHASSIS_ROTATE_WZ_DEG_S,
    .max_motor_speed_deg_s = SENTINEL_CHASSIS_MAX_MOTOR_SPEED_DEG_S,
    .power = {
        .limit_w = SENTINEL_CHASSIS_POWER_LIMIT_W, // 规则上限 100 W。
        .margin_w = SENTINEL_CHASSIS_POWER_MARGIN_W, // 留 10 W 给采样和瞬态。
        .filter_ms = SENTINEL_CHASSIS_POWER_FILTER_MS, // 缩放平滑时间常数。
        .fallback_bus_voltage_v = SENTINEL_CHASSIS_BUS_VOLTAGE_FALLBACK_V, // ADC 无效时的回退电压。
        .min_scale = SENTINEL_CHASSIS_POWER_SCALE_MIN, // 最小缩放，避免完全停车。
    },
};

/* 质量与阻力模型：质量已实测，阻力、风阻和效率是待落地辨识的占位值。 */
static const ChassisMassModelConfig_s sentinel_mass_model = {
    .mass_kg = SENTINEL_CHASSIS_MASS_KG,
    .rolling_resistance = SENTINEL_CHASSIS_ROLLING_RESISTANCE,
    .drag_area_m2 = SENTINEL_CHASSIS_DRAG_AREA_M2,
    .drivetrain_efficiency = SENTINEL_CHASSIS_DRIVETRAIN_EFFICIENCY,
    .gravity_m_s2 = 9.81f,
};

/* 各轴映射：input_limit 为来源原始量程，gain 为带符号比例，output_limit 为 SI 上限。 */
static const StdCmdRemoteMap_t sentinel_manual_map = {
    .remote_map = {
        .axis = {
            [STD_CMD_VX] = {
                .input_limit = 660.0f, // DBUS 摇杆相对中心的最大偏移。
                .gain = SENTINEL_CHASSIS_LINEAR_SPEED_M_S / 660.0f, // 右摇杆前推为前进；符号待实机核对。
                .output_limit = SENTINEL_CHASSIS_LINEAR_SPEED_M_S,
            },
            [STD_CMD_VY] = {
                .input_limit = 660.0f,
                .gain = -SENTINEL_CHASSIS_LINEAR_SPEED_M_S / 660.0f, // 向右推为右移，与左正方向相反。
                .output_limit = SENTINEL_CHASSIS_LINEAR_SPEED_M_S,
            },
            [STD_CMD_WZ] = {
                .input_limit = 660.0f,
                .gain = -SENTINEL_CHASSIS_ANGULAR_SPEED_RAD_S / 660.0f, // 向左推为左转；符号待实机核对。
                .output_limit = SENTINEL_CHASSIS_ANGULAR_SPEED_RAD_S,
            },
            [STD_CMD_YAW_RATE] = {
                .input_limit = 660.0f, // 本次不接云台，保留合法量程但不产生输出。
                .gain = 0.0f,
                .output_limit = 0.0f,
            },
            [STD_CMD_PITCH_RATE] = {
                .input_limit = 660.0f,
                .gain = 0.0f,
                .output_limit = 0.0f,
            },
        },
        .max_age_ms = 100u, // 小于无线来源期限，过期后由来源检查撤销。
        .allowed_frames = (uint32_t)1u << STD_CMD_FRAME_CHASSIS, // 只接受底盘本体参照。
    },
    .keyboard_map = {
        .axis = {
            [STD_CMD_VX] = {.input_limit = 1.0f, .gain = SENTINEL_CHASSIS_LINEAR_SPEED_M_S,
                            .output_limit = SENTINEL_CHASSIS_LINEAR_SPEED_M_S},
            [STD_CMD_VY] = {.input_limit = 1.0f, .gain = SENTINEL_CHASSIS_LINEAR_SPEED_M_S,
                            .output_limit = SENTINEL_CHASSIS_LINEAR_SPEED_M_S},
            [STD_CMD_WZ] = {.input_limit = 1.0f, .gain = SENTINEL_CHASSIS_ANGULAR_SPEED_RAD_S,
                            .output_limit = SENTINEL_CHASSIS_ANGULAR_SPEED_RAD_S},
            [STD_CMD_YAW_RATE] = {.input_limit = 1.0f, .gain = 0.0f, .output_limit = 0.0f},
            [STD_CMD_PITCH_RATE] = {.input_limit = 1.0f, .gain = 0.0f, .output_limit = 0.0f},
        },
        .max_age_ms = 100u,
        .allowed_frames = (uint32_t)1u << STD_CMD_FRAME_CHASSIS,
    },
    .remote_axis = {
        [STD_CMD_VX] = STD_CMD_RC_RIGHT_Y, // 右摇杆前后控制前进。
        [STD_CMD_VY] = STD_CMD_RC_RIGHT_X, // 右摇杆左右控制平移。
        [STD_CMD_WZ] = STD_CMD_RC_LEFT_X, // 左摇杆左右控制自转。
        [STD_CMD_YAW_RATE] = STD_CMD_RC_ZERO,
        [STD_CMD_PITCH_RATE] = STD_CMD_RC_ZERO,
    },
    .keyboard_positive = {
        [STD_CMD_VX] = (uint16_t)(1u << Key_W),
        [STD_CMD_VY] = (uint16_t)(1u << Key_A), // A 键为左移，符合左正方向。
        [STD_CMD_WZ] = (uint16_t)(1u << Key_Q), // Q 键为左转。
    },
    .keyboard_negative = {
        [STD_CMD_VX] = (uint16_t)(1u << Key_S),
        [STD_CMD_VY] = (uint16_t)(1u << Key_D),
        [STD_CMD_WZ] = (uint16_t)(1u << Key_E),
    },
    .remote_frame = STD_CMD_FRAME_CHASSIS,
    .keyboard_frame = STD_CMD_FRAME_CHASSIS,
};

const OmniGeometry_t *SentinelChassisGeometry(void)
{
    return &sentinel_omni_geometry;
}

const ChassisMotionLimits_s *SentinelChassisMotionLimits(void)
{
    return &sentinel_motion_limits;
}

const ChassisMassModelConfig_s *SentinelChassisMassModel(void)
{
    return &sentinel_mass_model;
}

const StdCmdRemoteMap_t *SentinelManualInputMap(void)
{
    return &sentinel_manual_map;
}
