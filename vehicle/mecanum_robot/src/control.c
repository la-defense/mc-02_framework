/** @file control.c
 * @brief 将 DT7 输入交给 MC-02 的人工输入、麦轮投影和 PID 算法。
 * 所有速度在进入电调接口前都用 m/s、rad/s，C620 和 GM6020 已有内部电流环。
 */
#include "internal.h"

static const StdCmdManualMap_t kManual = {
    .axis = {
        [STD_CMD_VX]         = {660,  0.35f / 660, 0.35f}, // 右杆上推前进
        [STD_CMD_VY]         = {660, -0.35f / 660, 0.35f}, // 右杆左推左移
        [STD_CMD_WZ]         = {660, -0.55f / 660, 0.55f}, // 底盘档左杆左推左转
        [STD_CMD_YAW_RATE]   = {660, -0.35f / 660, 0.35f}, // 云台档左杆左推云台左转
        [STD_CMD_PITCH_RATE] = {660,  0.22f / 660, 0.22f}, // 云台档左杆上推抬头
    },
    .max_age_ms = RC_LIMIT_MS,
    .allowed_frames = 1u << STD_CMD_FRAME_CHASSIS // 标准化后再按档位转到底盘系。
};

// 低速架空联调初值。轮速反馈用轮轴 rad/s，输出为电调的有符号电流指令。
static const PID_Init_Config_s kWheel = {
    .Kp = 220, .Ki = 80, .Kd = 0, .MaxOut = WHEEL_MAX, .IntegralLimit = 260,
    .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral,
    .DtMin_s = 0.0009f, .DtMax_s = 0.0041f
};

// 两轴使用角度比例外环、陀螺速度 PI 内环。以下增益不是原来电压模式的参数。
static const PID_Init_Config_s kRate[AXES] = {
    [AXIS_YAW] = {.Kp = 2700, .Ki = 750, .MaxOut = GIMBAL_MAX, .IntegralLimit = 380,
                  .Improve = PID_Integral_Limit, .DtMin_s = 0.0009f, .DtMax_s = 0.0041f},
    [AXIS_PITCH] = {.Kp = 2900, .Ki = 900, .MaxOut = GIMBAL_MAX, .IntegralLimit = 480,
                    .Improve = PID_Integral_Limit, .DtMin_s = 0.0009f, .DtMax_s = 0.0041f}
};

bool InfantryInit(Infantry *c)
{
    if (!c) return false;
    memset(c, 0, sizeof *c);
    if (MecanumPrepareProjector(&kGeometry, &c->projector) != CHASSIS_KINEMATICS_OK ||
        MecanumPrepareEstimator(&kGeometry, &c->estimator) != CHASSIS_KINEMATICS_OK) return false;
    unsigned ids = 0;
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        const MotorPort *p = &kPorts[i];
        // 同一条总线不能用两个名字登记同一反馈；不同总线允许相同 ID。
        if (p->bus < 1 || p->bus > 2 || !p->id || p->id > 7 ||
            p->feedback_id != (p->type == GM6020_CURRENT ? 0x204 : 0x200) + p->id) return false;
        for (unsigned j = 0; j < i; ++j)
            if (p->bus == kPorts[j].bus && p->feedback_id == kPorts[j].feedback_id) return false;
        if (i < YAW) {
            if (p->bus != 1 || p->type != C620_3508 || p->id > 4) return false;
            ids |= 1u << (p->id - 1u);
            if (PIDInit(&c->wheel_pid[i], &kWheel) != PID_OK) return false;
        }
    }
    if (ids != 15u) return false;
    for (unsigned j = 0; j < AXES; ++j) {
        const MotorPort *p = &kPorts[YAW + j];
        if (p->type != GM6020_CURRENT || p->bus != j + 1u || p->id != j + 1u) return false;
        if (PIDInit(&c->axis_pid[j], &kRate[j]) != PID_OK) return false;
    }
    c->key_blocked = 1;
    c->initialized = 1;
    return true;
}

void ClearControl(Infantry *c)
{
    memset(c->current, 0, sizeof c->current);
    memset(c->blocked, 0, sizeof c->blocked);
    memset(c->reversed, 0, sizeof c->reversed);
    memset(c->wheel_target, 0, sizeof c->wheel_target);
    memset(c->axis_target, 0, sizeof c->axis_target);
    for (unsigned i = 0; i < 4; ++i) (void)PIDReset(&c->wheel_pid[i]);
    for (unsigned j = 0; j < AXES; ++j) (void)PIDReset(&c->axis_pid[j]);
}

static float Stick(int16_t v)
{
    // 去掉中间 35 个计数的游隙，保留正负满杆对应的速度上限。
    if (abs(v) <= STICK_DEAD) return 0;
    return (float)(v - (v > 0 ? STICK_DEAD : -STICK_DEAD)) * (660.0f / (660 - STICK_DEAD));
}

static bool Wheels(Infantry *c, ChassisTwist_t command, float dt)
{
    ChassisWheelSpeeds_t target;
    if (ChassisKinematicsCalculatePrepared(&command, &c->projector, &target) != CHASSIS_KINEMATICS_OK)
        return false;
    // 先统一缩放再限制每拍变化，不能分别削掉最快的轮而改变行进方向。
    float peak = 0;
    for (unsigned i = 0; i < 4; ++i) peak = fmaxf(peak, fabsf(target.rad_s[i]));
    float scale = peak > 7.0f ? 7.0f / peak : 1.0f;
    float max_change = 0;
    for (unsigned i = 0; i < 4; ++i) {
        target.rad_s[i] *= scale;
        max_change = fmaxf(max_change, fabsf(target.rad_s[i] - c->wheel_target[i]));
    }
    float blend = max_change > 14.0f * dt ? 14.0f * dt / max_change : 1.0f;
    for (unsigned i = 0; i < 4; ++i) {
        int direction = c->cal.wheel_sign[i];
        if (abs(direction) != 1) return false;
        c->wheel_target[i] += blend * (target.rad_s[i] - c->wheel_target[i]);
        float actual = (float)(direction * c->motor[i].rpm) * RPM_TO_WHEEL;
        float value;
        if (PIDCalculate(&c->wheel_pid[i], actual, c->wheel_target[i], dt, &value) != PID_OK) return false;
        c->current[i] = (int16_t)(direction * value); // 反馈和输出只各应用一次安装方向。
    }
    return true;
}

// 两种来源共用同一外环和限速。视觉偏航给的是单圈角，跨 ±π 要走短边。
static bool Gimbal(Infantry *c, const StdCmdManualIntent_t *intent, uint32_t ms, float dt)
{
    const float low = PitchLow(c), high = PitchHigh(c);
    if (!(low < 0 && high > 0)) return false;
    bool manual = abs(c->rc.rc.rocker_l_) > STICK_DEAD || abs(c->rc.rc.rocker_l1) > STICK_DEAD;
    VisionGate(c, !manual && c->vision.online, ms);
    float goal[AXES] = {0};
    bool vision = VisionTarget(c, ms, goal);
    if (c->vision.reset_target) {
        // 接管、手动打断和失去目标都丢掉旧误差，不把上一来源的积分带给新来源。
        memcpy(c->axis_target, c->axis_actual, sizeof c->axis_target);
        for (unsigned j = 0; j < AXES; ++j) (void)PIDReset(&c->axis_pid[j]);
        c->vision.reset_target = 0;
    }
    for (unsigned j = 0; j < AXES; ++j) {
        bool yaw = j == AXIS_YAW;
        float max_rate = yaw ? 0.50f : 0.32f;
        float step = intent->axis[yaw ? STD_CMD_YAW_RATE : STD_CMD_PITCH_RATE] * dt;
        if (vision) {
            float dist = goal[j] - c->axis_target[j];
            float slew = (yaw ? 0.35f : 0.22f) * dt;
            step = Clamp(yaw ? Shortest(dist) : dist, -slew, slew);
        }
        float target = c->axis_target[j] + step;
        c->axis_target[j] = yaw ? Shortest(target) : Clamp(target, low, high);
        float error = c->axis_target[j] - c->axis_actual[j];
        if (yaw) error = Shortest(error);
        if (fabsf(error) > RAD(8.0f)) return false; // 方向不对或卡住时停止，不继续积累目标。
        float demand = Clamp(error * 5.0f, -max_rate, max_rate);
        float value;
        if (PIDCalculate(&c->axis_pid[j], c->axis_rate[j], demand, dt, &value) != PID_OK) return false;
        if (!yaw && ((c->axis_actual[j] >= high && value > 0) ||
                     (c->axis_actual[j] <= low && value < 0))) {
            (void)PIDReset(&c->axis_pid[j]);
            value = 0;
        }
        c->current[YAW + j] = (int16_t)(c->cal.axis_sign[j] * value);
    }
    return true;
}

bool RunControl(Infantry *c, uint32_t ms, float dt)
{
    const RC_ctrl_t *r = &c->rc;
    const bool axes = UsesAxes(c->mode);
    StdCmdManualInput_t input = {
        .axis = {Stick(r->rc.rocker_r1), Stick(r->rc.rocker_r_),
                 axes ? 0 : Stick(r->rc.rocker_l_), axes ? Stick(r->rc.rocker_l_) : 0,
                 axes ? Stick(r->rc.rocker_l1) : 0},
        .source_time_ms = c->rc_ms, .sequence = c->rc_seq,
        .max_age_ms = RC_LIMIT_MS, .source = STD_CMD_REMOTE,
        .frame = STD_CMD_FRAME_CHASSIS, .valid = c->rc_valid
    };
    StdCmdManualIntent_t out;
    if (StdCmdAdaptManual(&kManual, &input, ms, &out) != STD_CMD_OK) return false;
    if (axes && !Gimbal(c, &out, ms, dt)) return false;
    if (!UsesWheels(c->mode)) return true;
    float x = out.axis[STD_CMD_VX], y = out.axis[STD_CMD_VY];
    ChassisTwist_t command = {x, y, out.axis[STD_CMD_WZ]};
    if (axes) {
        // 云台左偏 90° 时，右杆前推应令车体左移。自旋只改变底盘角速度，
        // 不把自旋速度叠加到陀螺测到的世界角上。
        float a = c->relative_yaw;
        float sn = sinf(a), cs = cosf(a);
        float wz = c->mode == RUN_SPIN ? 0.35f : Clamp(1.4f * a, -0.55f, 0.55f);
        command = (ChassisTwist_t){cs*x - sn*y, sn*x + cs*y, wz};
    }
    return Wheels(c, command, dt);
}
