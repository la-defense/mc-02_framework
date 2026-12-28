/** @file wire.c
 * @brief 只识别本车九个反馈端点。电机指令只准走轮组和两条 GM6020 电流帧。
 */
#include "internal.h"
#include "dbus_decode.h"

const MotorPort kPorts[MOTOR_COUNT] = {
    [LF]         = {1, C620_3508,      2, 0x202}, // 左前
    [RF]         = {1, C620_3508,      1, 0x201}, // 右前
    [LB]         = {1, C620_3508,      3, 0x203}, // 左后
    [RB]         = {1, C620_3508,      4, 0x204}, // 右后
    [YAW]        = {1, GM6020_CURRENT, 1, 0x205}, // 偏航，电流指令
    [PITCH]      = {2, GM6020_CURRENT, 2, 0x206}, // 俯仰，电流指令
    [FRICTION_L] = {2, C620_3508,      1, 0x201}, // 左摩擦轮，只接收
    [FRICTION_R] = {2, C620_3508,      4, 0x204}, // 右摩擦轮，只接收
    [LOADER]     = {2, C610_2006,      7, 0x207}, // 拨盘，只接收，无温度字节
};

const MecanumGeometry_t kGeometry = {
    .half_base_m = 0.185f,   // 370 mm 轴距的一半
    .half_track_m = 0.210f,  // 420 mm 轮距的一半
    .radius_m = 0.075f,      // 150 mm 轮径的一半
    .center_x_m = 0.0f, .center_y_m = 0.0f // 人工平移以轮组几何中心为准
};

static uint16_t BigEndian(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] << 8 | p[1]);
}

uint16_t FreshMotors(const Infantry *c, uint32_t ms)
{
    uint16_t mask = 0;
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        const MotorFeedback *m = &c->motor[i];
        if (m->valid && ms - m->stamp_ms < MOTOR_LIMIT_MS) mask |= (uint16_t)(1u << i);
    }
    return mask;
}

bool InfantryCan(Infantry *c, unsigned bus, unsigned id, const uint8_t *data, unsigned dlc, uint32_t ms)
{
    unsigned i = 0;
    // 不按 ID 单独查表：两块 C620 都可以从各自总线返回 0x201。
    while (i < MOTOR_COUNT && (kPorts[i].bus != bus || kPorts[i].feedback_id != id)) ++i;
    if (i == MOTOR_COUNT) return false;
    MotorFeedback *m = &c->motor[i];
    unsigned required = RequiredMotors(c->mode) | RequiredMotors(c->requested);
    if (c->cal.stage == LEARN_WHEELS) required |= WHEELS_MASK;
    if (c->cal.stage >= TAKE_LEFT_UP && c->cal.stage <= TAKE_CENTER)
        required |= c->cal.axes_only ? AXES_MASK : JOINT_MASK;
    bool needed = (required & (1u << i)) != 0;
    if (dlc != 8 || !data || BigEndian(data) >= 8192u) {
        ++c->bad_can;
        m->valid = 0; // 错帧不能刷新上一次角度的期限。
        if (needed) c->input_lost = 1;
        return false;
    }
    uint16_t ecd = BigEndian(data);
    if (m->valid && ms - m->stamp_ms >= MOTOR_LIMIT_MS) {
        // 同一拍中断流后又恢复，也必须让操作者重新确认。
        if (needed) c->input_lost = 1;
        m->valid = 0;
    }
    if (i < YAW && m->valid && c->cal.stage == LEARN_WHEELS)
        LearnWheel(c, i, EncoderDelta(ecd, m->ecd)); // 先对比旧编码值再覆盖它。
    m->ecd = ecd;
    m->rpm = (int16_t)BigEndian(data + 2);
    m->effort = (int16_t)BigEndian(data + 4);
    m->temp_c = i == LOADER ? 0 : data[6];
    m->stamp_ms = ms;
    ++m->frames;
    m->valid = 1;
    return true;
}

bool Centered(const RC_ctrl_t *r)
{
    return abs(r->rc.rocker_l_) <= STICK_DEAD && abs(r->rc.rocker_l1) <= STICK_DEAD &&
           abs(r->rc.rocker_r_) <= STICK_DEAD && abs(r->rc.rocker_r1) <= STICK_DEAD;
}

bool InfantryDbus(Infantry *c, const uint8_t *data, unsigned size, uint32_t ms)
{
    RC_ctrl_t next;
    if (size != 18 || !RemoteDecodeDbus(data, &next) || (data[17] & 0xf8u)) {
        ++c->bad_rc;
        c->rc_valid = 0;
        c->input_lost = 1; // 后续好帧不能抹掉坏帧导致的失能。
        return false;
    }
    if (c->rc_valid && ms - c->rc_ms >= RC_LIMIT_MS) c->input_lost = 1;
    if (next.rc.dial > ESTOP_DIAL || (next.rc.dial < -ESTOP_DIAL && Running(c)))
        c->estop = 1; // 正向拨轮随时急停；运行时反向也急停。
    if (c->rc_valid && (next.rc.switch_left != c->rc.rc.switch_left ||
                        next.rc.switch_right != c->rc.rc.switch_right)) {
        ++c->switch_generation;
        ChangeMode(c); // 即使同一控制拍内切走又切回，也要清命令并重新居中确认。
        c->release.active = 0;
    }
    if (!Centered(&next) || abs(next.rc.dial) > STICK_DEAD) {
        c->neutral.active = c->release.active = 0;
        if (!Running(c)) {
            c->safety = (IntegratedRcState_s){0};
            c->ready = 0; // 准备过程中哪怕一次离中也必须重新双下。
        }
    }
    if (abs(next.rc.rocker_l_) > STICK_DEAD || abs(next.rc.rocker_l1) > STICK_DEAD)
        VisionGate(c, false, ms); // 很短的人工操作也撤销当前视觉目标。
    c->rc = next;
    c->rc_ms = ms;
    if (++c->rc_seq == 0u) ++c->rc_seq; // 序号零保留给从未收到有效输入。
    c->rc_valid = 1;
    return true;
}

// 写入组帧中的唯一槽位，位置由产品表中的电调号确定。
static void SetSlot(CanCommand *cmd, unsigned id, int16_t raw)
{
    unsigned pos = (id - 1u) * 2u;
    cmd->data[pos] = (uint8_t)((uint16_t)raw >> 8);
    cmd->data[pos + 1u] = (uint8_t)raw;
}

bool InfantryFrames(const Infantry *c, uint32_t ms, CanCommand out[GROUP_COUNT])
{
    out[GROUP_WHEELS] = (CanCommand){.bus = 1, .id = 0x200}; // 只允许 CAN1 四台 C620
    out[GROUP_YAW] = (CanCommand){.bus = 1, .id = 0x1fe};    // GM6020 电流组的第一槽
    out[GROUP_PITCH] = (CanCommand){.bus = 2, .id = 0x1fe};  // GM6020 电流组的第二槽
    unsigned mask = RequiredMotors(c->mode);
    if (!Running(c) || c->estop || c->input_lost || !RadioFresh(c, ms) ||
        ms - c->last_ms >= PERIOD_MS || (FreshMotors(c, ms) & mask) != mask ||
        (UsesAxes(c->mode) && !ImuFresh(c, ms)) ||
        (c->vision.tracking && ms - c->vision.first_ms >= 50u)) return false;
    // 先检查整组，不能把前两轮有效、后两轮错误的半组命令交出去。
    for (unsigned i = LF; i <= PITCH; ++i)
        if (abs(c->current[i]) > (i < YAW ? WHEEL_MAX : GIMBAL_MAX)) return false;
    if (UsesWheels(c->mode))
        for (unsigned i = LF; i <= RB; ++i) SetSlot(&out[GROUP_WHEELS], kPorts[i].id, c->current[i]);
    if (UsesAxes(c->mode)) {
        SetSlot(&out[GROUP_YAW], kPorts[YAW].id, c->current[YAW]);
        SetSlot(&out[GROUP_PITCH], kPorts[PITCH].id, c->current[PITCH]);
    }
    return true;
}
