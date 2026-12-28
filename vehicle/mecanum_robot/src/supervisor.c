/** @file supervisor.c
 * @brief 冷启动、重新使能、故障关断和速度观测；没有恢复供电后自动起动的路径。
 */
#include "internal.h"

// 正常切换也要清积分，但不抹去已经确认的双下准备资格。故障则同时清资格。
void ChangeMode(Infantry *c)
{
    c->mode = c->requested = LOCKED;
    c->neutral.active = 0;
    VisionGate(c, false, c->last_ms);
    ClearControl(c);
}

void InfantryStop(Infantry *c, StopReason reason)
{
    ChangeMode(c);
    c->safety = (IntegratedRcState_s){0};
    c->ready = 0;
    c->stop = reason;
}

// 只有四轮方向已知且反馈新鲜时，才把估算值交给诊断口。
static void ObserveMotion(Infantry *c)
{
    c->measured_valid = 0;
    c->measured = (ChassisTwist_t){0};
    if ((c->fresh_mask & WHEELS_MASK) != WHEELS_MASK || c->cal.stage < BASE_READY) return;
    ChassisWheelSpeeds_t actual;
    for (unsigned i = 0; i < 4; ++i) {
        if (abs(c->cal.wheel_sign[i]) != 1) return;
        actual.rad_s[i] = (float)(c->cal.wheel_sign[i] * c->motor[i].rpm) * RPM_TO_WHEEL;
    }
    c->measured_valid = ChassisKinematicsEstimatePrepared(&actual, &c->estimator, &c->measured) ==
                        CHASSIS_KINEMATICS_OK;
}

static StopReason CheckMotors(Infantry *c, RunMode wanted, unsigned buses, uint32_t ms)
{
    // 仅底盘不需要 CAN2；仅云台不需要四轮上电，两个 6020 则各在一条总线上。
    bool axes = UsesAxes(wanted);
    if (!(buses & BUS1_OK) || (axes && !(buses & BUS2_OK))) return STOP_CAN;
    if (c->cal.stage != JOINT_READY && (axes || c->cal.stage != BASE_READY)) return STOP_CALIBRATION;
    if (UsesWheels(wanted) && c->cal.axes_only) return STOP_CALIBRATION;
    unsigned required = RequiredMotors(wanted);
    if ((c->fresh_mask & required) != required) return STOP_FEEDBACK;
    for (unsigned i = LF; i <= PITCH; ++i) {
        if (!(required & (1u << i))) continue;
        if (c->motor[i].temp_c >= 75u) return STOP_HOT;
        if (abs(c->motor[i].rpm) > (i < YAW ? 2100 : 18)) return STOP_SPEED;
        if (!Running(c) && abs(c->motor[i].rpm) > (i < YAW ? 35 : 1)) return STOP_NOT_CENTERED;
    }
    if (axes) {
        if (!ImuFresh(c, ms)) return STOP_IMU;
        if (!ReadAxes(c)) return STOP_LIMIT;
        if (!Running(c) && (fabsf(c->axis_rate[0]) > RAD(5.0f) ||
                            fabsf(c->axis_rate[1]) > RAD(5.0f) ||
                            c->axis_actual[1] < PitchLow(c) || c->axis_actual[1] > PitchHigh(c)))
            return STOP_NOT_CENTERED;
    }
    return STOP_NONE;
}

// 主线负责新帧计时和四种运动。把哨兵视觉版的左下右中补成仅云台，不使用通用发射位。
static RunMode Selected(Infantry *c)
{
    const RC_ctrl_t *r = &c->rc;
    IntegratedRcMode_s m = IntegratedRcModeStep(&c->safety, 1, r->rc.switch_left, r->rc.switch_right,
                                               c->rc_seq, c->rc_ms, c->switch_generation);
    c->ready = m.ready;
    if (!m.ready) return LOCKED;
    switch (m.motion) {
    case INTEGRATED_CHASSIS: return RUN_BASE;
    case INTEGRATED_FOLLOW: return RUN_JOINT;
    case INTEGRATED_SPIN: return RUN_SPIN;
    default: return r->rc.switch_left == RC_SW_DOWN && r->rc.switch_right == RC_SW_MID ?
                    RUN_GIMBAL : LOCKED;
    }
}

// 只在有明确转速要求时检查。换向允许短时间惯性滑行，持续反向或堵转则全车停机。
static bool WheelsRespond(Infantry *c, uint32_t ms)
{
    for (unsigned i = 0; i < 4; ++i) {
        float target = c->wheel_target[i];
        float actual = (float)(c->motor[i].rpm * c->cal.wheel_sign[i]) * RPM_TO_WHEEL;
        // 本车受限自旋时目标只有 0.395 × 0.35 / 0.075 ≈ 1.84 rad/s。
        // 旧的 2 rad/s 门槛会漏掉四轮完全不动的自旋；仍要求持续高指令和低实速。
        bool stalled = fabsf(target) > 1.0f && fabsf(actual) < 0.2f && abs(c->current[i]) > 220;
        bool opposite = fabsf(target) > 1.0f && fabsf(actual) > 0.6f && target * actual < 0;
        if (Held(&c->blocked[i], stalled, ms, 700) || Held(&c->reversed[i], opposite, ms, 180)) return false;
    }
    return true;
}

// 开关跨档时先停机。250 ms 的稳定中位用于避开过渡档，也让旧组停机帧发完。
static void TryArm(Infantry *c, RunMode wanted, unsigned buses, uint32_t ms)
{
    if (wanted == LOCKED) {
        if (c->mode != LOCKED) ChangeMode(c);
        if (c->ready) c->stop = STOP_NONE;
        return;
    }
    StopReason reason = CheckMotors(c, wanted, buses, ms);
    if (reason != STOP_NONE) {
        InfantryStop(c, reason);
        return;
    }
    if (c->requested != wanted) {
        c->neutral.active = 0;
        c->requested = wanted;
    }
    c->mode = WAIT_NEUTRAL;
    if (!Held(&c->neutral, Centered(&c->rc), ms, 250u)) return;
    ClearControl(c);
    if (UsesAxes(wanted)) {
        // 滑环允许任意偏航起点。使能时保持实测姿态，不主动回到标定零位。
        memcpy(c->axis_target, c->axis_actual, sizeof c->axis_target);
        VisionGate(c, c->vision.online, ms);
    }
    c->mode = wanted;
    c->stop = STOP_NONE;
}

void InfantryStep(Infantry *c, uint32_t ms, unsigned buses, bool key, bool allow_motion)
{
    uint32_t elapsed = c->stepped ? ms - c->last_ms : PERIOD_MS;
    c->stepped = 1;
    c->last_ms = ms;
    float dt = (float)elapsed * 0.001f;
    c->fresh_mask = FreshMotors(c, ms);
    ObserveMotion(c);
    bool rc = RadioFresh(c, ms);
    const RC_ctrl_t *r = &c->rc;
    bool parked = r->rc.switch_left == RC_SW_DOWN && r->rc.switch_right == RC_SW_DOWN;
    bool pressed = key || (parked && r->rc.dial < -450);
    bool lost = c->input_lost != 0;
    c->input_lost = 0;
    // 任一接收错误或逾期都会打断保持手势，下一帧恢复也不能沿用旧许可。
    if (!c->initialized || !rc || lost || elapsed == 0 || elapsed > 4) {
        c->release.active = 0;
        CalibrationStep(c, ms, false, false, buses, 0);
        InfantryStop(c, !c->initialized ? STOP_NUMERIC : !rc ? STOP_RC : lost ? STOP_FEEDBACK : STOP_TIME);
        return;
    }
    if (c->estop) {
        InfantryStop(c, STOP_DIAL);
        CalibrationStep(c, ms, false, false, buses, 0);
        // 急停解除只恢复到锁定。拨轮回中、双中保持一秒后仍须完整重新使能。
        bool reset = !key && Centered(r) && abs(r->rc.dial) <= STICK_DEAD &&
                     r->rc.switch_left == RC_SW_MID && r->rc.switch_right == RC_SW_MID;
        if (Held(&c->release, reset, ms, 1000)) {
            c->estop = c->release.active = 0;
            c->stop = STOP_NONE;
        }
        return;
    }
    if (c->mode == LOCKED && c->stop == STOP_RC && parked) c->stop = STOP_NONE;
    bool can_learn = parked && Centered(r) && !Running(c);
    CalibrationStep(c, ms, pressed, can_learn, buses, dt);
    if (!allow_motion || pressed) {
        InfantryStop(c, pressed && !parked ? STOP_KEY : c->stop);
        return;
    }
    // 只有人工标定完成、当前不在按键操作且真实遥控连续居中才能建立资格。
    bool calibrated = c->cal.stage == BASE_READY || c->cal.stage == JOINT_READY;
    if (!calibrated || (!Running(c) && (!Centered(r) || abs(r->rc.dial) > STICK_DEAD))) {
        InfantryStop(c, c->mode == WAIT_NEUTRAL ? STOP_NOT_CENTERED : c->stop);
        return;
    }
    RunMode wanted = Selected(c);
    if (!Running(c)) {
        TryArm(c, wanted, buses, ms);
        return;
    }
    if (wanted != c->mode || abs(r->rc.dial) > ESTOP_DIAL) {
        InfantryStop(c, STOP_SWITCH);
        return;
    }
    StopReason reason = CheckMotors(c, c->mode, buses, ms);
    if (reason != STOP_NONE) {
        InfantryStop(c, reason);
        return;
    }
    if (!RunControl(c, ms, dt)) InfantryStop(c, STOP_OUTPUT);
    else if (UsesWheels(c->mode) && !WheelsRespond(c, ms)) InfantryStop(c, STOP_TRACKING);
}
