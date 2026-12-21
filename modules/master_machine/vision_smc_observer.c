/** @file vision_smc_observer.c
 * @brief 裸板诊断：用同一滑模函数对照三份输入，不接执行器，不保留带方向的输出。
 */
#include "vision_smc_observer.h"
#include "gimbal_smc.h"
#include <math.h>
#include <stddef.h>

#if !defined(MC02_PROFILE_BENCH_SAFE) || !MC02_BENCH_PROTOCOL_OBSERVER || !MC02_BENCH_SMC_OBSERVER || \
    defined(MC02_PROFILE_COMMISSIONING) || defined(MC02_PROFILE_ROBOT) || defined(MC02_VISION_PROTOCOL_V2)
#error "SP SMC observer requires the dedicated non-actuating bench profile"
#endif

volatile VisionSmcObserver_t vision_smc_observer;

// 沿用 gimbal_smc_test.c 的数值算例。两个虚拟轴用同一套参数，不代表车辆标定值。
static const GimbalSmcConfig_t experiment = {
    .lambda=10.0f, .reach_gain=10.0f, // 滑模面和趋近系数。
    .switch_accel=4.0f, .boundary_rate=0.25f, // 连续切换项和边界宽度。
    .drive_gain=100.0f, .angle_deadband_rad=0.004363323f, // 试算比例和角度死区。
    .target_rate_max=3.0f, .target_accel_max=30.0f, // 导数上限分别为 rad/s、rad/s²。
    .rate_filter_s=0.008f, // 速度平滑时间。
    .output_slew_raw_s=100000.0f, .output_max=6000.0f, // 仍经过变化率和幅值限制。
    .max_dt_ms=VISION_SMC_PAIR_MAX_MS, .sampled_target=1u // 只比较离散目标。
};

typedef struct {
    uint32_t sequence, accepted, generation, time_ms; // 只在同一次连接的相邻记录之间比较。
    float yaw, pitch; // 上一个角度作为本对试算的静止反馈，单位 rad。
} PairStart;
static PairStart previous;

typedef struct {
    float rate, accel; // 两个差值都只保留绝对值。
} Difference;

void VisionSmcObserverInit(void)
{
    previous = (PairStart){0};
    vision_smc_observer = (VisionSmcObserver_t){.magic=VISION_SMC_OBSERVER_MAGIC};
}

// 每次只比较两帧。三次计算都从相同的起点开始，不让前一次试算的滤波或限幅影响下一次。
static uint8_t Compare(float angle, float target, float rate, float accel, uint32_t time_ms, Difference *diff)
{
    GimbalSmcState_t origin = {0};
    GimbalSmcTrajectory_t input = {.rate_gain=1.0f, .accel_gain=0.1f};
    float seed, zero, with_rate, both;
    // 起点的目标与虚拟轴角度相同，速度为零。首拍只初始化时间，不统计贡献。
    if (!GimbalSmcUpdateTrajectory(&origin, &experiment, angle, angle, 0.0f, previous.time_ms, &input, &seed))
        return 0u;
    GimbalSmcState_t copy = origin;
    // 基准显式给两个零。传 NULL 会改用角度差分，无法单独比较速度字段。
    if (!GimbalSmcUpdateTrajectory(&copy, &experiment, target, angle, 0.0f, time_ms, &input, &zero))
        return 0u;
    copy = origin; // 退回同一时刻、同一滤波历史。
    input.rate_rad_s = rate; // 只改变本帧的目标速度。
    if (!GimbalSmcUpdateTrajectory(&copy, &experiment, target, angle, 0.0f, time_ms, &input, &with_rate))
        return 0u;
    input.accel_rad_s2 = accel; // 保留本帧角度和速度，再加入同一帧的加速度。
    if (!GimbalSmcUpdateTrajectory(&origin, &experiment, target, angle, 0.0f, time_ms, &input, &both))
        return 0u;
    diff->rate = fabsf(with_rate - zero); // 比较最终值，包含限幅的影响。
    diff->accel = fabsf(both - with_rate); // 不把速度差也算作加速度的影响。
    return 1u;
}

// 按实际浮点结果是否不同计数。微小差异也计入，不能据此判断肉眼可见的改善。
static void Count(volatile VisionSmcChanges_t *axis, Difference diff)
{
    if (diff.rate > 0.0f) ++axis->rate_changed;
    if (diff.accel > 0.0f) ++axis->accel_changed;
    axis->rate_abs_sum += diff.rate;
    axis->accel_abs_sum += diff.accel;
}

// 清除起点标记，保留编号和累计值。同一帧不能在下一轮变成新起点。
static void EndPair(void)
{
    if (!vision_smc_observer.seed_mode) return;
    ++vision_smc_observer.sequence;
    vision_smc_observer.seed_mode = 0u;
    ++vision_smc_observer.sequence;
}

void VisionSmcObserverStep(const VisionProtocolObserver_t *record, uint32_t now_ms)
{
    if (!record || record->magic != VISION_OBSERVER_MAGIC || record->schema_version != 1u ||
        (record->sequence & 1u) || !record->fresh || record->last_reject_mask ||
        (uint32_t)(now_ms - record->last_accepted_ms) > VISION_SMC_PAIR_MAX_MS) {
        EndPair(); // 即使原协议的 50 ms 期限还没到，也不能继续使用老的导数。
        return;
    }
    if (record->sequence == previous.sequence && record->accepted_count == previous.accepted)
        return; // 同一份记录在未过期时只算一次。
    if (record->accepted_count == previous.accepted || record->accepted_count == UINT32_MAX) {
        EndPair(); // 仅 CRC 计数改变、或接收数已到上限，无法证明又收到一条新样本。
        return;
    }
    const Vision_Recv_s *f = &record->sample;
    const uint32_t t = record->last_accepted_ms;
    const uint32_t dt = t - previous.time_ms; // 毫秒计数允许自然回绕。
    const uint8_t adjacent = record->sequence - previous.sequence == 2u &&
        record->accepted_count - previous.accepted == 1u; // 两次轮询之间不能跳过释放或坏帧。
    const uint8_t same_source = record->generation == previous.generation &&
        vision_smc_observer.seed_mode == f->mode; // 模式改变或重连后先重新记起点。
    const uint8_t pair = adjacent && same_source && dt && dt <= VISION_SMC_PAIR_MAX_MS;
    if (f->mode != 1u && f->mode != 2u) {
        EndPair(); // 模式 0 释放，两轴都不再沿用此前的起点。
        return;
    }
    Difference yaw, pitch;
    const uint8_t ok = pair &&
        Compare(previous.yaw, f->yaw, f->yaw_vel, f->yaw_acc, t, &yaw) &&
        Compare(previous.pitch, f->pitch, f->pitch_vel, f->pitch_acc, t, &pitch);
    previous = (PairStart){record->sequence, record->accepted_count, record->generation, t, f->yaw, f->pitch};
    ++vision_smc_observer.sequence; // 一次公布两轴的结果，避免探针把两拍拼在一起。
    vision_smc_observer.seed_mode = f->mode;
    if (!pair) {
        ++vision_smc_observer.starts; // 首帧、间断以及同毫秒的两份记录都只记起点。
    } else if (!ok) {
        ++vision_smc_observer.failed;
        vision_smc_observer.seed_mode = 0u; // 任一轴失败都丢弃这对输入。
    } else {
        volatile VisionSmcPairs_t *group = f->mode == 2u ? &vision_smc_observer.mode2 : &vision_smc_observer.mode1;
        ++group->pairs; // 两种模式只选择不同的统计区域，不产生硬件指令。
        Count(&group->yaw, yaw);
        Count(&group->pitch, pitch);
    }
    ++vision_smc_observer.sequence;
}
