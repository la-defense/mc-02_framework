/**
 * @file sentinel_chassis_config.c
 * @brief 保存哨兵底盘实测几何、保守限值与人工映射；数值含义见头文件。
 */
#include "sentinel_chassis_config.h"
#include "remote_control.h"

/* 轮序与底盘运动计算一致：左前、右前、左后、右后。 */
/* 滚动方向原按 2026-11-28 推车实测记录；当晚新编号后的架空方向测试发现车体坐标相对
 * 实测矩阵转了 90°（右摇杆上推得到左移、左推得到前进），旋转方向仍正确。因此把每个轮的
 * 驱动向量转置（交换 drive_x 与 drive_y），等效于交换左前与右后的向量。45° 单排全向轮取单位向量。 */
static const OmniGeometry_t sentinel_omni_geometry = {
    .wheels = {
        [0] = {
            .x_m = SENTINEL_CHASSIS_HALF_WHEELBASE_M, // 左前在中心前方。
            .y_m = SENTINEL_CHASSIS_HALF_TRACK_M, // 左前在中心左侧。
            .drive_x = -0.70710678f, // 前进时为负，左移时为正。
            .drive_y = 0.70710678f,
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
            .drive_x = -0.70710678f, // 前进与左移时都为负。
            .drive_y = -0.70710678f,
            .radius_m = SENTINEL_WHEEL_RADIUS_M,
        },
        [3] = {
            .x_m = -SENTINEL_CHASSIS_HALF_WHEELBASE_M, // 右后。
            .y_m = -SENTINEL_CHASSIS_HALF_TRACK_M,
            .drive_x = 0.70710678f, // 前进时为正，左移时为负。
            .drive_y = -0.70710678f,
            .radius_m = SENTINEL_WHEEL_RADIUS_M,
        },
    },
};

static const ChassisMotionLimits_s sentinel_motion_limits = {
    .configured = 1u, // 限值来自本次约定的保守值。
    .max_wz_deg_s = SENTINEL_CHASSIS_MAX_WZ_DEG_S,
    .rotate_wz_deg_s = SENTINEL_CHASSIS_ROTATE_WZ_DEG_S,
    .max_motor_speed_deg_s = SENTINEL_CHASSIS_MAX_MOTOR_SPEED_DEG_S,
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

const StdCmdRemoteMap_t *SentinelManualInputMap(void)
{
    return &sentinel_manual_map;
}
