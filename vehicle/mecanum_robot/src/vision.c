/** @file vision.c
 * @brief 复用框架 SP 解帧和角度检查。串口只提出角度目标，不能使能云台或驱动发射机构。
 */
#include "internal.h"
#include "vision_control.h"
#include "crc.h"

// 中立、坏帧、超时或断线都结束上次跟踪。转回手动的第一拍从实测角重新起步。
static void DropTarget(VisionLink *v)
{
    if (v->tracking) v->reset_target = 1; // 只在真正切换来源时清积分，空闲帧不应打断手动。
    v->pending = v->tracking = 0;          // 清掉候选及已使用的目标，保留计数方便查错。
    v->command = (Vision_Recv_s){0};
}

void VisionGate(Infantry *c, bool offer, uint32_t ms)
{
    VisionLink *v = &c->vision;
    if (v->offer == offer) return; // 连续跟踪不能每拍重开，半帧可能跨两个控制周期。
    v->offer = offer;              // 是否允许新帧接管，不等于当前已经使用视觉。
    v->gate_ms = ms;               // 后续用始字节时间排除许可之前收下的帧。
    DropTarget(v);
    VisionProtocolStreamReset(&v->stream); // 左杆回中也不能补完接管前留下的半帧。
}

void InfantryVisionLink(Infantry *c, bool online)
{
    VisionLink *v = &c->vision;
    ++v->generation;             // 复位前后的字节即使时刻相同也不能拼接。
    v->online = online;          // 只表示端点就绪，不表示有新样本。
    v->offer = v->handshake = v->listener = 0; // 等下一轮握手和遥控状态检查。
    DropTarget(v);
    VisionProtocolStreamReset(&v->stream);
}

// 只由同步解帧回调调用。收到一条命令并不等于本拍使用它，后面还要检查姿态和许可。
static void Receive(void *ctx, const Vision_Recv_s *frame, uint32_t first, uint32_t generation)
{
    VisionLink *v = ctx;
    if (generation != v->generation || !v->online) return;
    ++v->frames; // 统计 CRC 正确的所有帧，字段或范围不合法的另计 rejected。
    if (frame->mode > 2 || !isfinite(frame->yaw) || !isfinite(frame->pitch) ||
        !isfinite(frame->yaw_vel) || !isfinite(frame->pitch_vel) ||
        !isfinite(frame->yaw_acc) || !isfinite(frame->pitch_acc) ||
        fabsf(frame->yaw) > RAD(180.0f) || fabsf(frame->pitch) > RAD(90.0f)) {
        ++v->rejected;
        DropTarget(v);
        return;
    }
    v->handshake = 1; // restar 启动时先发 mode 0；不要求先有云台许可才能读 IDLE。
    if (frame->mode == 2) ++v->stripped; // 只记录被丢弃的附加请求，不留可执行的发射位。
    // 只允许开门后才开始接收的完整帧。无符号差值同时处理毫秒计数回绕。
    uint32_t delta = first - v->gate_ms; // 时刻相同不能证明先后，宁可等待下一帧。
    if (!v->offer || !frame->mode || !delta || delta > INT32_MAX) {
        DropTarget(v);
        return;
    }
    if (v->tracking && first - v->first_ms >= VISION_CONTROL_MAX_AGE_MS)
        DropTarget(v); // 两拍之间刚好断流又恢复，仍须重置角度参考。
    v->command = *frame;
    v->command.mode = 1; // 本车只向通用的云台角度接口传递跟踪请求。
    v->first_ms = first; // 时间取第一字节，不能用拼完尾部的时刻续期。
    v->pending = 1;      // 仍需用本车标定范围验证。
}

void InfantryVisionInput(Infantry *c, const uint8_t *bytes, size_t size,
                         uint32_t received_ms, uint32_t now_ms)
{
    VisionLink *v = &c->vision;
    if (!v->online) return; // 重枚举前不处理上次端点的数据。
    uint32_t errors = 0;
    bool ok = VisionProtocolStreamFeed(&v->stream, bytes, size, received_ms, ++v->chunks,
                                       v->generation, now_ms, Receive, v, &errors);
    v->bad_crc += errors; // 记录本次发现的错误候选数，不是丢失的 USB 包数。
    if (!ok || errors) {
        // 同一 USB 块中一旦出现 CRC 错，本块不授权；等下一条干净的命令。
        DropTarget(v);
        if (!ok) VisionProtocolStreamReset(&v->stream);
    }
}

// 把 SP 的下俯正方向换成物理抬头正方向。先检查目标是否位于实测安全区，绝不把越界值
// 截断后当作合法轨迹；只使用位置，速度和加速度不绕过本地限速器。
bool VisionTarget(Infantry *c, uint32_t ms, float goal[AXES])
{
    VisionLink *v = &c->vision;
    if (!v->offer || !v->online || !v->pending) return false;
    const Vision_Recv_s *f = &v->command;
    VisionControlLimits_s limits = {
        .configured = 1, .yaw_constraint = VISION_YAW_CONTINUOUS,
        .pitch_min_deg = -PitchHigh(c) / RAD(1.0f), .pitch_max_deg = -PitchLow(c) / RAD(1.0f)
    };
    VisionControlInput_s input = {
        .online = v->online, .mode = f->mode, .last_rx_ms = v->first_ms, .now_ms = ms,
        .max_age_ms = VISION_CONTROL_MAX_AGE_MS - PERIOD_MS, // 留足本拍提交 CAN 所需的余量。
        .limits = &limits,
        .yaw = f->yaw, .yaw_vel = f->yaw_vel, .yaw_acc = f->yaw_acc,
        .pitch = f->pitch, .pitch_vel = f->pitch_vel, .pitch_acc = f->pitch_acc
    };
    VisionControlGimbalCommand_s cmd;
    if (!VisionControlBuildGimbalCommand(&input, &cmd)) {
        ++v->rejected;
        DropTarget(v);
        return false;
    }
    goal[AXIS_YAW] = RAD(cmd.yaw);      // 框架检查后返回度，内环使用 rad。
    goal[AXIS_PITCH] = -RAD(cmd.pitch); // 只在协议边界换一次抬头方向。
    if (!v->tracking) v->reset_target = 1;
    v->tracking = 1;
    return true;
}

bool InfantryVisionStatus(const Infantry *c, uint32_t ms, Vision_Send_s *out)
{
    const GimbalPose *p = &c->pose;
    if (!out || !c->vision.online || !(c->vision.handshake || c->vision.listener) || !ImuFresh(c, ms) ||
        !p->valid || (p->calibrated && (FreshMotors(c, ms) & AXES_MASK) != AXES_MASK))
        return false;
    bool active = c->vision.offer && UsesAxes(c->mode) && c->ready && p->calibrated &&
                  RadioFresh(c, ms) && !c->estop && !c->input_lost && ms - c->last_ms < PERIOD_MS;
    // restar 的 solver 对四元数做 Gᵀ R(q) G，G=Rz(-90°)。发送虚拟 IMU 的
    // Rz(yaw) Rx(-抬头角)，上位机就得到 Rz(yaw) Ry(-抬头角)，无需修改其矩阵。
    float sign = p->flip_q ? -1.0f : 1.0f; // 跨圈时同时翻转四个分量，不改变物理转动。
    float cy = sign * cosf(0.5f * p->yaw), sy = sign * sinf(0.5f * p->yaw); // 绕 Z 的半角。
    float cp = cosf(-0.5f * p->pitch), sp = sinf(-0.5f * p->pitch);         // 绕 X 的半角。
    *out = (Vision_Send_s){
        .head = {'S', 'P'}, .mode = active ? 1 : 0,
        .q = {cy * cp, cy * sp, sy * sp, sy * cp}, // qz × qx，按 w、x、y、z 排列。
        .yaw = p->yaw, .yaw_vel = p->rate[AXIS_YAW],
        .pitch = -p->pitch, .pitch_vel = -p->rate[AXIS_PITCH],
        .bullet_speed = 30.0f, .bullet_count = 0 // 哨兵协议默认占位值，非测量值。
    };
    uint32_t crc;
    if (CRCCompute(CRC16_SP_REFEREE, (const uint8_t *)out, sizeof *out - 2u, &crc) != CRC_OK)
        return false;
    out->crc16 = (uint16_t)crc; // F407 小端，正好与 SP 低字节在前的顺序一致。
    return true;
}
