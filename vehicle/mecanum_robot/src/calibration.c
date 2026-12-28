/** @file calibration.c
 * @brief 所有方向和行程都由人工移动取得。标定时不产生驱动目标，断电不保留。
 */
#include "internal.h"

static float SignedAngle(const Infantry *c, unsigned axis);

// 陀螺在俯仰轴上。车体自旋时 Yaw 电机转过的角度不等于相机在场地里转过的角度。
// 按新 IMU 样本的真实间隔只积分一次；未标定时只供 IDLE 握手和桌面检查。
static void UpdatePose(Infantry *c, bool continuous, uint32_t elapsed)
{
    GimbalPose *p = &c->pose;
    const MountCalibration *k = &c->cal;
    const BoardImu *imu = &c->imu;
    bool calibrated = k->stage == JOINT_READY;
    int face = calibrated ? k->face : (imu->mean_accel[2] > 0 ? 1 : -1);
    if (abs(face) != 1 || (!calibrated && fabsf(imu->mean_accel[2]) < 0.65f)) {
        p->valid = 0;
        return;
    }
    if (!continuous || !p->valid || face != p->face || calibrated != p->calibrated) {
        // 断流时没有观测，不能补积分。重新建立本地相对零点，旧目标同时作废。
        *p = (GimbalPose){.face = (int8_t)face, .calibrated = calibrated};
        elapsed = 0;
    }
    p->pitch = calibrated ? SignedAngle(c, AXIS_PITCH) :
        atan2f(imu->mean_accel[1], face * imu->mean_accel[2]);
    // 原始 +Y 朝车头。翻面时原始 +X、+Z 同时翻转，不翻转前向的 +Y。
    float x = imu->gyro[0] - (calibrated ? k->bias[0] : 0);
    float y = imu->gyro[1] - (calibrated ? k->bias[1] : 0);
    float z = imu->gyro[2] - (calibrated ? k->bias[2] : 0);
    p->rate[AXIS_PITCH] = face * x;
    p->rate[AXIS_YAW] = sinf(p->pitch) * y + cosf(p->pitch) * face * z;
    float yaw = p->yaw + p->rate[AXIS_YAW] * (0.001f * (float)elapsed);
    p->yaw = Shortest(yaw);
    if (p->yaw != yaw) p->flip_q ^= 1u; // 单圈角跨过 ±π，四元数仍留在上一样本的同一半球。
    p->valid = isfinite(p->pitch) && isfinite(p->yaw) &&
               isfinite(p->rate[0]) && isfinite(p->rate[1]);
}

void InfantryImu(Infantry *c, const float accel[3], const float gyro[3], uint32_t ms)
{
    BoardImu *imu = &c->imu;
    float a, w;
    // 断线、全零或无穷值不能当作板子静止。
    if (Vec3NormF32(accel, &a) != MATH_OK || Vec3NormF32(gyro, &w) != MATH_OK ||
        a < 0.2f || a > 3.0f || w > RAD(600.0f)) {
        imu->valid = 0;
        c->settle.active = 0;
        c->pose.valid = 0;
        if (UsesAxes(c->mode)) c->input_lost = 1;
        return;
    }
    bool continuous = ImuFresh(c, ms);
    if (!continuous && UsesAxes(c->mode)) c->input_lost = 1;
    float alpha = continuous ? 0.04f : 1.0f; // 断流后重建静止均值，不能混入断流前的数据。
    for (unsigned i = 0; i < 3; ++i) {
        imu->accel_g[i] = accel[i];
        imu->gyro[i] = gyro[i];
        imu->mean_accel[i] += alpha * (accel[i] - imu->mean_accel[i]);
        imu->mean_gyro[i] += alpha * (gyro[i] - imu->mean_gyro[i]);
    }
    UpdatePose(c, continuous, ms - imu->stamp_ms);
    imu->stamp_ms = ms;
    imu->valid = 1;
}

// 手转时只累计当前指定轮；转错后续轮、反复摇动或编码器跳变都不通过。
void LearnWheel(Infantry *c, unsigned wheel, int delta)
{
    MountCalibration *k = &c->cal;
    if (wheel < k->next_wheel) return; // 已验过的轮可能仍在惯性滑动。
    if (abs(delta) <= 1) return; // 忽略静止时一个计数的抖动。
    k->travel[wheel] += (uint32_t)abs(delta);
    k->net_count[wheel] += delta;
    if (abs(delta) >= 2048 || k->travel[wheel] > 65536u ||
        (wheel != k->next_wheel && abs(k->net_count[wheel]) > 2048)) {
        k->stage = NEED_WHEELS;
        c->stop = STOP_CALIBRATION;
        return;
    }
    int net = k->net_count[wheel];
    // 电机轴累计两圈，19:1 时约为轮子 38°；净行程须占总行程八成。
    if (wheel == k->next_wheel && abs(net) >= 16384 && 5u * (unsigned)abs(net) >= 4u * k->travel[wheel]) {
        k->wheel_sign[wheel] = net > 0 ? 1 : -1;
        ++k->next_wheel;
    }
}

static bool Capturing(const MountCalibration *k)
{
    return k->stage >= TAKE_LEFT_UP && k->stage <= TAKE_CENTER;
}

static void CancelCapture(Infantry *c)
{
    if (c->cal.stage == LEARN_WHEELS) c->cal.stage = NEED_WHEELS;
    if (Capturing(&c->cal)) {
        c->cal.stage = c->cal.axes_only ? NEED_WHEELS : BASE_READY;
        c->cal.axes_only = 0;
    }
    c->key.active = c->key_long = c->settle.active = 0;
    c->key_blocked = 1; // 必须先松手，不接受从其他档位带入的按下动作。
}

static bool Stationary(const Infantry *c)
{
    for (unsigned i = LF; i <= RB; ++i)
        if (abs(c->motor[i].rpm) > 35) return false;
    return true;
}

// micro USB 朝前，原始 +Y 对应前方；正反面由静止 Z 的符号确定。
static float AccelPitch(const Infantry *c)
{
    return atan2f(c->imu.mean_accel[1], c->cal.face * c->imu.mean_accel[2]);
}

static bool ImuAtRest(const Infantry *c)
{
    float gravity, motion;
    if (Vec3NormF32(c->imu.accel_g, &gravity) != MATH_OK ||
        Vec3NormF32(c->imu.gyro, &motion) != MATH_OK) return false;
    // 手还在转动、板子明显横滚或受到冲击时不采点。
    return fabsf(gravity - 1.0f) < 0.08f && motion < RAD(4.0f) &&
           fabsf(c->imu.mean_accel[0]) < 0.10f &&
           abs(c->motor[YAW].rpm) <= 1 && abs(c->motor[PITCH].rpm) <= 1;
}

static float SignedAngle(const Infantry *c, unsigned axis)
{
    int d = EncoderDelta(c->motor[YAW + axis].ecd, c->cal.center[axis]);
    return (float)(d * c->cal.axis_sign[axis]) * ENCODER_RAD;
}

// Yaw 外环用惯性角，跟随和自旋的平移变换用相对编码角。只有 Pitch 有机械端点。
bool ReadAxes(Infantry *c)
{
    const MountCalibration *k = &c->cal;
    if (k->stage != JOINT_READY || abs(k->face) != 1 || abs(k->axis_sign[0]) != 1 ||
        abs(k->axis_sign[1]) != 1 || !c->pose.valid || !c->pose.calibrated) return false;
    c->relative_yaw = SignedAngle(c, AXIS_YAW);
    c->axis_actual[AXIS_YAW] = c->pose.yaw;
    float pitch = SignedAngle(c, AXIS_PITCH);
    c->axis_actual[AXIS_PITCH] = pitch; // 取最新一帧 CAN 数据核对行程，不等下一次陀螺采样。
    memcpy(c->axis_rate, c->pose.rate, sizeof c->axis_rate);
    return pitch >= k->low[AXIS_PITCH] + RAD(1.0f) &&
           pitch <= k->high[AXIS_PITCH] - RAD(1.0f) &&
           fabsf(c->axis_rate[0]) < RAD(100.0f) && fabsf(c->axis_rate[1]) < RAD(75.0f);
}

// 水平对正、左上、右下、回中共四次人工确认；两个外侧点都应留在机械挡块内。
static bool CapturePose(Infantry *c, uint32_t ms)
{
    MountCalibration *k = &c->cal;
    if (k->stage == NEED_WHEELS || k->stage == BASE_READY || k->stage == JOINT_READY) {
        if (fabsf(c->imu.mean_accel[2]) < 0.9f || fabsf(c->imu.mean_accel[1]) > 0.052f) return false;
        if (k->stage == NEED_WHEELS) k->axes_only = 1;
        k->face = c->imu.mean_accel[2] > 0 ? 1 : -1;
        memcpy(k->bias, c->imu.mean_gyro, sizeof k->bias);
        k->center[0] = c->motor[YAW].ecd;
        k->center[1] = c->motor[PITCH].ecd;
        k->gyro_yaw = 0;
        k->started_ms = ms;
        k->stage = TAKE_LEFT_UP;
        return true;
    }
    if (k->stage == TAKE_LEFT_UP) {
        // 首个采样点必须是向左、抬头，不能用另一个点反推或猜方向。
        for (unsigned i = 0; i < AXES; ++i) {
            int d = EncoderDelta(c->motor[YAW + i].ecd, k->center[i]);
            k->axis_sign[i] = d >= 0 ? 1 : -1;
        }
    }
    float y = SignedAngle(c, AXIS_YAW);
    float p = SignedAngle(c, AXIS_PITCH);
    // 实测重力方向与编码器要相符，偏航用手转时的陀螺积分独立检查方向。
    if (fabsf(AccelPitch(c) - p) > RAD(3.5f) || fabsf(c->imu.mean_accel[2]) < 0.70f)
        return false;
    if (k->stage == TAKE_CENTER) {
        if (fabsf(y) > RAD(2.0f) || fabsf(p) > RAD(2.0f) || fabsf(k->gyro_yaw) > RAD(10.0f)) return false;
        k->stage = JOINT_READY;
        return true;
    }
    int sign = k->stage == TAKE_LEFT_UP ? 1 : -1;
    if (sign * y < RAD(10.0f) || sign * y > RAD(60.0f) ||
        sign * p < RAD(6.0f) || sign * p > RAD(35.0f) ||
        sign * k->gyro_yaw < RAD(5.0f) || fabsf(k->gyro_yaw - y) > RAD(10.0f)) return false;
    float *edge = sign > 0 ? k->high : k->low;
    edge[AXIS_YAW] = y;
    edge[AXIS_PITCH] = p;
    k->stage = sign > 0 ? TAKE_RIGHT_DOWN : TAKE_CENTER;
    return true;
}

void CalibrationStep(Infantry *c, uint32_t ms, bool key, bool safe, unsigned buses, float dt)
{
    MountCalibration *k = &c->cal;
    bool wheels = (c->fresh_mask & WHEELS_MASK) == WHEELS_MASK && (buses & BUS1_OK);
    bool axes = (c->fresh_mask & AXES_MASK) == AXES_MASK && buses == BUSES_OK && ImuFresh(c, ms);
    // 允许只给两轴供电做云台台架验证。部分轮子上线既不能跳过轮向，也不能继续单独采点。
    bool bench = (k->stage == NEED_WHEELS || k->axes_only) && !(c->fresh_mask & WHEELS_MASK) && axes;
    bool full = axes && (wheels || bench);
    bool stopped = Held(&c->stationary, bench || (wheels && Stationary(c)), ms, 200);
    // 只允许双下、居中和无故障的输入来标定。双上是小陀螺，不是标定档。
    if (!safe || (!wheels && !bench) || (Capturing(k) && (!full || (k->axes_only && !bench)))) {
        CancelCapture(c);
        return;
    }
    if ((Capturing(k) || k->stage == LEARN_WHEELS) && ms - k->started_ms >= 90000u) {
        CancelCapture(c);
        c->stop = STOP_CALIBRATION;
        return;
    }
    if (Capturing(k)) {
        // 标定时底盘静止，以重力方向近似竖直轴，只用于核实人工转动的方向。
        float rate[3], unit[3], yaw_rate;
        for (unsigned j = 0; j < 3; ++j) rate[j] = c->imu.gyro[j] - k->bias[j];
        if (Vec3NormalizeF32(c->imu.accel_g, unit) != MATH_OK ||
            Vec3DotF32(rate, unit, &yaw_rate) != MATH_OK) {
            CancelCapture(c);
            c->stop = STOP_IMU;
            return;
        }
        k->gyro_yaw += yaw_rate * dt;
    }
    bool settled = Held(&c->settle, full && stopped && ImuAtRest(c), ms, 500);
    if (c->key_blocked) {
        if (!key) c->key_blocked = 0;
        return;
    }
    if (key) {
        c->ready = 0;
        if (Held(&c->key, true, ms, 1000) && !c->key_long) {
            c->key_long = 1;
            if (!wheels || !stopped) {
                c->stop = STOP_NOT_CENTERED;
                return;
            }
            // 长按只清除标定并开始手转记录，不产生任何电流。
            *k = (MountCalibration){.stage = LEARN_WHEELS, .started_ms = ms};
            c->stop = STOP_NONE;
        }
        return;
    }
    if (!c->key.active) return;
    bool tap = !c->key_long && ms - c->key.since >= 60u && ms - c->key.since < 900u;
    c->key.active = c->key_long = 0;
    if (!tap) return;
    c->stop = STOP_NONE;
    if (k->stage == LEARN_WHEELS) {
        if (k->next_wheel == 4 && stopped) k->stage = BASE_READY;
        else c->stop = STOP_CALIBRATION;
    } else if ((k->stage == NEED_WHEELS && !bench) || !settled || !CapturePose(c, ms)) {
        c->stop = STOP_CALIBRATION; // 采点失败时仍停在原步骤，允许调整姿态后重试。
    }
}
