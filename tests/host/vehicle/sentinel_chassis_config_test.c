/**
 * @file sentinel_chassis_config_test.c
 * @brief 核对哨兵实测底盘几何、保守限值和人工映射的取值与可准备性。
 * @note 不连接硬件，也不使能任何电机；滚动方向未确认时要求几何校验拒绝。
 */
#include "../test_check.h"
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

/* 滚动方向实测后，几何准备必须成功，且与推车测到的符号一致。 */
static void CheckDirectionPrepared(void)
{
    const OmniGeometry_t *geometry = SentinelChassisGeometry();
    ChassisWheelProjector_t projector = {0};
    ChassisVelocityEstimator_t estimator = {0};
    TEST_CHECK(OmniPrepareProjector(geometry, &projector) == CHASSIS_KINEMATICS_OK);
    TEST_CHECK(projector.ready == 1u);
    TEST_CHECK(OmniPrepareEstimator(geometry, &estimator) == CHASSIS_KINEMATICS_OK);
    TEST_CHECK(estimator.ready == 1u);

    /* 每轮滚动方向是单位向量，并且落在四个对角方向之一。 */
    for (unsigned index = 0u; index < CHASSIS_WHEEL_COUNT; ++index)
    {
        const float drive_x = geometry->wheels[index].drive_x;
        const float drive_y = geometry->wheels[index].drive_y;
        TEST_CHECK(fabsf(drive_x * drive_x + drive_y * drive_y - 1.0f) < 1e-4f);
        TEST_CHECK(fabsf(fabsf(drive_x) - 0.70710678f) < 1e-4f);
        TEST_CHECK(fabsf(fabsf(drive_y) - 0.70710678f) < 1e-4f);
    }
    /* 2026-11-28 晚按新编号重做手转方向：物理前进统一为输出正，四个 drive_x 都为正。 */
    TEST_CHECK(geometry->wheels[0].drive_x > 0.0f && geometry->wheels[1].drive_x > 0.0f);
    TEST_CHECK(geometry->wheels[2].drive_x > 0.0f && geometry->wheels[3].drive_x > 0.0f);
    /* 左移时左前、右后为负，右前、左后为正（45° 全向轮对角线关系）。 */
    TEST_CHECK(geometry->wheels[0].drive_y < 0.0f && geometry->wheels[2].drive_y > 0.0f);
    TEST_CHECK(geometry->wheels[1].drive_y > 0.0f && geometry->wheels[3].drive_y < 0.0f);

    /* 纯前进时四轮同号，纯左移时对角同号。 */
    ChassisWheelSpeeds_t speeds = {0};
    const ChassisTwist_t forward = {.vx_m_s = 1.0f};
    TEST_CHECK(OmniCalculate(&forward, geometry, &speeds) == CHASSIS_KINEMATICS_OK);
    TEST_CHECK(speeds.rad_s[0] > 0.0f && speeds.rad_s[1] > 0.0f);
    TEST_CHECK(speeds.rad_s[2] > 0.0f && speeds.rad_s[3] > 0.0f);
    const ChassisTwist_t left = {.vy_m_s = 1.0f};
    TEST_CHECK(OmniCalculate(&left, geometry, &speeds) == CHASSIS_KINEMATICS_OK);
    TEST_CHECK(speeds.rad_s[0] < 0.0f && speeds.rad_s[2] > 0.0f);
    TEST_CHECK(speeds.rad_s[1] > 0.0f && speeds.rad_s[3] < 0.0f);
}

/* 方向被清零时仍必须拒绝，保留"未确认不放行"的闸门。 */
static void CheckZeroDirectionRejected(void)
{
    OmniGeometry_t cleared = *SentinelChassisGeometry();
    for (unsigned index = 0u; index < CHASSIS_WHEEL_COUNT; ++index)
    {
        cleared.wheels[index].drive_x = 0.0f;
        cleared.wheels[index].drive_y = 0.0f;
    }
    ChassisWheelProjector_t projector = {0};
    ChassisVelocityEstimator_t estimator = {0};
    TEST_CHECK(OmniPrepareProjector(&cleared, &projector) == CHASSIS_KINEMATICS_ARGUMENT);
    TEST_CHECK(projector.ready == 0u);
    TEST_CHECK(OmniPrepareEstimator(&cleared, &estimator) == CHASSIS_KINEMATICS_ARGUMENT);
    TEST_CHECK(estimator.ready == 0u);
}

/* 质量与阻力模型：质量已实测，其余系数允许是占位值，但必须通过有效性检查。 */
static void CheckMassModel(void)
{
    const ChassisMassModelConfig_s *model = SentinelChassisMassModel();
    TEST_CHECK(model != NULL);
    TEST_CHECK(ChassisMassModelValid(model) == 1u);
    TEST_CHECK(fabsf(model->mass_kg - 14.3f) < 1e-5f);
    /* 0.6 m/s 匀速：只算滚动阻力。 */
    const float rolling = model->rolling_resistance * model->mass_kg * model->gravity_m_s2 * 0.6f /
                          model->drivetrain_efficiency;
    TEST_CHECK(fabsf(ChassisMassModelPowerW(model, 0.6f, 0.0f) - rolling) < 1e-3f);
    /* 同样速度下叠加 1.5 m/s² 加速，功率应增加。 */
    TEST_CHECK(ChassisMassModelPowerW(model, 0.6f, 1.5f) > ChassisMassModelPowerW(model, 0.6f, 0.0f));
    /* 静止时模型不限制加速度。 */
    TEST_CHECK(ChassisMassModelAccelLimit(model, 0.0f, 90.0f) > 1e5f);
    TEST_CHECK(ChassisMassModelAccelLimit(model, 0.6f, 90.0f) > 0.0f);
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
    CheckMassModel(); // 质量与阻力模型参数、功率和加速度上限。
    CheckManualMap();
    CheckDirectionPrepared(); // 推车实测后：几何准备成功且符号与实测一致。
    CheckZeroDirectionRejected(); // 方向清零时仍必须拒绝。
    return 0;
}
