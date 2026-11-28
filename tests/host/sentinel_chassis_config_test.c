/**
 * @file sentinel_chassis_config_test.c
 * @brief 核对哨兵实测底盘几何、保守限值和人工映射的取值与可准备性。
 * @note 不连接硬件，也不使能任何电机；滚动方向未确认时要求几何校验拒绝。
 */
#include "test_check.h"
#include "sentinel_chassis_config.h"
#include "chassis_kinematics.h"
#include "omni.h"
#include "std_cmd_remote.h"

#include <math.h>

/* 四个轮位按左前、右前、左后、右后排列，坐标以底盘中心为原点。 */
static void CheckWheelPositions(void)
{
    const OmniGeometry_t *geometry = SentinelChassisGeometry();
    TEST_CHECK(geometry != NULL);
    const float half_base = SENTINEL_CHASSIS_HALF_WHEELBASE_M;
    const float half_track = SENTINEL_CHASSIS_HALF_TRACK_M;

    TEST_CHECK(fabsf(geometry->wheels[0].x_m - half_base) < 1e-6f);
    TEST_CHECK(fabsf(geometry->wheels[0].y_m - half_track) < 1e-6f); // 左前在中心左前方。
    TEST_CHECK(fabsf(geometry->wheels[1].x_m - half_base) < 1e-6f);
    TEST_CHECK(fabsf(geometry->wheels[1].y_m + half_track) < 1e-6f); // 右前在前方右侧。
    TEST_CHECK(fabsf(geometry->wheels[2].x_m + half_base) < 1e-6f);
    TEST_CHECK(fabsf(geometry->wheels[2].y_m - half_track) < 1e-6f); // 左后在后方左侧。
    TEST_CHECK(fabsf(geometry->wheels[3].x_m + half_base) < 1e-6f);
    TEST_CHECK(fabsf(geometry->wheels[3].y_m + half_track) < 1e-6f); // 右后在后方右侧。
    for (unsigned index = 0u; index < CHASSIS_WHEEL_COUNT; ++index)
        TEST_CHECK(fabsf(geometry->wheels[index].radius_m - SENTINEL_WHEEL_RADIUS_M) < 1e-6f);
}

/* 未确认滚动方向时，全向轮准备必须拒绝，避免配置被误当作可运动。 */
static void CheckDirectionGate(void)
{
    ChassisWheelProjector_t projector = {0};
    ChassisVelocityEstimator_t estimator = {0};
    TEST_CHECK(OmniPrepareProjector(SentinelChassisGeometry(), &projector) == CHASSIS_KINEMATICS_ARGUMENT);
    TEST_CHECK(projector.ready == 0u);
    TEST_CHECK(OmniPrepareEstimator(SentinelChassisGeometry(), &estimator) == CHASSIS_KINEMATICS_ARGUMENT);
    TEST_CHECK(estimator.ready == 0u);
}

/* 限值都来自约定值，且自转不超过最大角速度。 */
static void CheckMotionLimits(void)
{
    const ChassisMotionLimits_s *limits = SentinelChassisMotionLimits();
    TEST_CHECK(limits != NULL);
    TEST_CHECK(limits->configured == 1u);
    TEST_CHECK(limits->max_wz_deg_s == SENTINEL_CHASSIS_MAX_WZ_DEG_S);
    TEST_CHECK(limits->rotate_wz_deg_s == SENTINEL_CHASSIS_ROTATE_WZ_DEG_S);
    TEST_CHECK(limits->max_motor_speed_deg_s == SENTINEL_CHASSIS_MAX_MOTOR_SPEED_DEG_S);
    TEST_CHECK(fabsf(limits->rotate_wz_deg_s) <= limits->max_wz_deg_s);
}

/* 映射必须完整合法，并且各轴增益方向与约定一致。 */
static void CheckManualMap(void)
{
    const StdCmdRemoteMap_t *map = SentinelManualInputMap();
    TEST_CHECK(map != NULL);
    TEST_CHECK(StdCmdRemoteMapIsValid(map) == 1u);
    TEST_CHECK(map->remote_axis[STD_CMD_VX] == STD_CMD_RC_RIGHT_Y);
    TEST_CHECK(map->remote_axis[STD_CMD_VY] == STD_CMD_RC_RIGHT_X);
    TEST_CHECK(map->remote_axis[STD_CMD_WZ] == STD_CMD_RC_LEFT_X);
    TEST_CHECK(map->remote_axis[STD_CMD_YAW_RATE] == STD_CMD_RC_ZERO);
    TEST_CHECK(map->remote_axis[STD_CMD_PITCH_RATE] == STD_CMD_RC_ZERO);
    TEST_CHECK(map->remote_map.axis[STD_CMD_VX].gain > 0.0f); // 前推为正。
    TEST_CHECK(map->remote_map.axis[STD_CMD_VY].gain < 0.0f); // 右推为负（左正）。
    TEST_CHECK(map->remote_map.axis[STD_CMD_WZ].gain < 0.0f); // 右转对应负角速度。
    TEST_CHECK(map->remote_map.axis[STD_CMD_YAW_RATE].gain == 0.0f); // 本次不接云台。
    TEST_CHECK(map->remote_map.axis[STD_CMD_PITCH_RATE].gain == 0.0f);
    TEST_CHECK(map->keyboard_positive[STD_CMD_VX] == (uint16_t)(1u << Key_W));
    TEST_CHECK(map->keyboard_negative[STD_CMD_VX] == (uint16_t)(1u << Key_S));
    TEST_CHECK(map->keyboard_positive[STD_CMD_VY] == (uint16_t)(1u << Key_A));
    TEST_CHECK(map->keyboard_negative[STD_CMD_VY] == (uint16_t)(1u << Key_D));
    TEST_CHECK(map->keyboard_positive[STD_CMD_WZ] == (uint16_t)(1u << Key_Q));
    TEST_CHECK(map->keyboard_negative[STD_CMD_WZ] == (uint16_t)(1u << Key_E));
    TEST_CHECK(map->remote_frame == STD_CMD_FRAME_CHASSIS);
    TEST_CHECK(map->keyboard_frame == STD_CMD_FRAME_CHASSIS);
    TEST_CHECK(map->remote_map.max_age_ms == 100u && map->keyboard_map.max_age_ms == 100u);
}

int main(void)
{
    CheckWheelPositions();
    CheckMotionLimits();
    CheckManualMap();
    CheckDirectionGate(); // 阶段 A：滚动方向未确认，必须是拒绝状态。
    return 0;
}
