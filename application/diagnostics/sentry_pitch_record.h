/** @file sentry_pitch_record.h
 * @brief 综合视觉版的 pitch 只读记录。整车任务每一拍先选来源，再由云台补上反馈和力矩。
 * @note 只有该任务能写暂存区。探针只读已提交的 DTCM 环，不读取正在计算的暂存区。
 */
#ifndef SENTRY_PITCH_RECORD_H
#define SENTRY_PITCH_RECORD_H

#include <stdint.h>

#define SP_RING_MAGIC 0x32525053u  // 小端字节为 SPR2。
#define SP_RING_VERSION 3u         // v3 另记仅云台档，旧读数工具不能再把左下右中当成停机。
#define SP_RING_CAPACITY 72u       // 72 × 144 字节，按 20 ms 定时提交时保留约 1.44 秒。
#define SP_RECORD_MS 20u           // 持续记录周期；切源和异常另存一行。

/** @brief 每一位只描述本拍。目标已发布、控制器已计算、电调驱动已收参考是三件事。 */
enum
{
    SP_RC = 1u << 0,              // 遥控在线，且在使用期限内。
    SP_READY = 1u << 1,           // 遥控完成准备手势。
    SP_HAS_FRAME = 1u << 2,       // SP 缓存仍有效。
    SP_ONLINE = 1u << 3,          // 已收到视觉在线信号。
    SP_LEGAL = 1u << 4,           // 请求本身通过角度、模式和时间检查。
    SP_SELECTED = 1u << 5,        // 本拍选择视觉；仍可能在最后复查时撤销。
    SP_ABOVE = 1u << 6,           // 仲裁使用的实测角在上端之外。
    SP_INHIBIT = 1u << 7,         // 曾越过上限，回到行程内并收到释放帧后清除。
    SP_PUBLISHED = 1u << 8,       // 目标已写入云台命令话题。
    SP_IMU = 1u << 9,             // 有新鲜的姿态和角速度；失能时为现场姿态。
    SP_CALCULATED = 1u << 10,     // 已取得新鲜 DM 反馈，并调用力矩控制器。
    SP_ACCEPTED = 1u << 11,       // DMMotorSetRef 返回 OK，不能据此认定电机已执行。
    SP_RC_SHOOT = 1u << 12,       // 旧版遥控发射请求，跟踪版始终为 0。
    SP_FRICTION = 1u << 13,       // 旧版摩擦轮请求，跟踪版始终为 0。
    SP_SAFETY = 1u << 14,         // 成功取得安全状态。
    SP_HEALTHY = 1u << 15,        // 姿态、标定、任务及遥控均正常，未急停。
    SP_ENABLE = 1u << 16,         // 安全管理收到使能请求。
    SP_DECISION = 1u << 17,       // 仲裁拿到了可用的姿态。
    SP_REVOKED = 1u << 18,        // 在最终提交前后撤销了本拍的命令。
    SP_INITIAL = 1u << 19,        // 首次建立控制器时基，本拍返回零。
    SP_UPDATED = 1u << 20,        // 重新计算并限制了总力矩。
    SP_HELD = 1u << 21,           // 同一毫秒再次调用，沿用上一次的结果。
    SP_WAIT_DM = 1u << 22,        // 电调反馈缺失或过期，未调用控制器。
    SP_TOPIC = 1u << 23,          // 仲裁时能读到云台反馈话题。
    SP_AFTER_GATE = 1u << 24,     // 本帧不是失能、切档或无有效姿态时被隔离的那一帧。
    SP_GIMBAL_ONLY = 1u << 25,    // 左下右中且已准备。wire 原有的两位运动档此时为 0。
};

enum
{
    SP_ALARM_SHOOT = 1u << 0,      // 遥控请求或拨弹参考非零。
    SP_ALARM_SPIN = 1u << 1,       // 意外进入旋转档。
    SP_ALARM_FAULT = 1u << 2,      // 状态异常或安全数据缺失。
    SP_ALARM_INCOMPLETE = 1u << 3, // 上拍没有走完命令和云台两个阶段。
    SP_ALARM_REF = 1u << 4,        // 力矩参考非有限或超过调试上限。
    SP_ALARM_CALC = 1u << 5,       // 控制器返回但没有合法的更新、初始化或保持标志。
};

/** @brief 布局同时由主机测试和 Python 解码器核对；所有角均为物理抬头为正。 */
typedef struct
{
    uint32_t tick_ms, cycle;              // 命令入口时刻，整车任务调用次数。
    uint32_t rx_count, last_rx_ms;        // 仲裁看到的累计收帧数、最近有效帧的到达时刻。
    uint32_t crc_errors, mode2_count;     // 在接收处累计，短请求被下一帧覆盖后仍可发现。
    uint32_t flags;
    uint32_t wire;                        // 低 16 位为 SP CRC；高位依次为模式、左右开关、运动档、许可、安全状态。
    uint32_t faults;
    uint32_t imu_sequence, imu_ms;
    float request_deg, published_deg;     // SP 请求、仲裁限速后的发布值，各自有有效位。
    float goal_deg, angle_deg, rate_dps;  // 同一次调用使用的目标、角度和 X 轴角速度。
    float torque_ref;                     // 软件计算值，不是电机反馈。
    uint32_t dm_ms;
    float dm_pos, dm_vel, dm_torque;      // DM 同一反馈帧的协议原值，未换算为标定力矩。
    uint32_t generation;
    int32_t stick;
    float loader_ref; // 旧版拨弹参考，跟踪版不接该驱动，保留 0。
    uint32_t radio_sequence;
    float decision_deg;                   // 选来源的姿态可能比闭环计算早一帧。
    uint32_t calc_ms, tx_drops, alarms;
    // 区间为（上次提交，本次提交]。仅统计真正更新的参考，不包含初始化零值和同毫秒保持。
    uint32_t ref_count;
    float ref_min, ref_max, ref_mean;
} SentryPitchBody_s;

typedef struct
{
    uint32_t first;
    SentryPitchBody_s body;
    uint32_t check;
    uint32_t last;
} SentryPitchSlot_s;

typedef struct
{
    uint32_t magic, version, capacity, slot_bytes, period_ms, committed;
    uint32_t reserved[2];
    SentryPitchSlot_s slots[SP_RING_CAPACITY];
} SentryPitchRing_s;

extern SentryPitchBody_s sentry_pitch_stage;
extern volatile SentryPitchRing_s sentry_pitch_ring;

/** @brief 整车命令初始化时调用一次，废弃上电前残留的记录。 */
void SentryPitchReset(void);
/** @brief 新一拍开始，清空暂存区。没有对应的 Finish 时，下拍记为异常。
 * @param[in] now_ms 取遥控输入时的本机毫秒时刻。
 */
void SentryPitchBegin(uint32_t now_ms);
/** @brief 本拍云台计算结束后调用；必要时写一行并最后更新可读序号。 */
void SentryPitchFinish(void);

/* 同一套 Begin/Finish 还维护联动统计，不改变上面 SPR2 的头部和槽布局。
 * 模式 0 释放后才可读；上电或新一轮接管即作废。它不提供独立姿态真值。 */
#define SM_MAGIC 0x314D5653u  // 小端字节 SVM1。只在冻结完成后发布。
#define SM_WINDOWS 16u        // 最近 16 个 500 ms 窗，末窗可能不足 500 ms。
#define SM_PERIOD_MS 500u
#define SM_MAX_GAP_MS 10u     // 超过五个标称周期的空白不纳入同一段统计。

/** @brief 停止原因只用于分辨数据能否比较，不发出停机、使能或电机命令。 */
enum
{
    SM_RELEASE = 1u,  // 新鲜的模式 0 释放帧，遥控、安全状态正常。
    SM_LOST,          // 未看到正常释放，例如丢帧或换档。
    SM_INVALID,       // 保护、告警、反馈缺失、代次变化或计算未完成。
    SM_GAP,           // 样本间隔异常。
};

/** @brief 仅在本拍内暂存。角度为物理左转、抬头为正；raw 是软件参考，不是实测电流。 */
typedef struct
{
    uint32_t imu_sequence;
    float yaw_goal_deg, yaw_deg, mini_deg, big_raw, mini_raw;
    float wheel_v2, wheel_wz; // 四轮推算的平移速率平方 (m/s)² 与偏航角速度 rad/s，不是车体真值。
    uint8_t yaw_motion, pitch_motion; // 控制器实际收到该轴轨迹，不能只看协议字段。
} SentryMotionSample_s;

/** @brief 以真实更新次数作分母。残差按同一拍的控制目标计算，不用事后收到的视觉终点。 */
typedef struct
{
    uint32_t first_ms, last_ms;
    uint16_t count, max_gap_ms, big_sat, mini_sat, pitch_sat, split_imu, yaw_motion, pitch_motion;
    float yaw_sum2, pitch_sum2, yaw_peak, pitch_peak, mini_peak;
    float yaw_low, yaw_high, pitch_low, pitch_high; // 统计窗内实际采用的目标范围，°。
    float wheel_v2, wheel_wz2, big_sum2, mini_sum2, torque_sum2; // 平方和；离线再开方。
} SentryMotionWindow_s;

typedef struct
{
    uint32_t magic, version, bytes, capacity, period_ms;
    uint32_t session, generation, start_ms, stop_ms, windows, samples;
    uint32_t reason, alarms, flags, wire, check; // 结束拍的状态。校验覆盖版本到 wire 及完整窗数组。
    SentryMotionWindow_s data[SM_WINDOWS];
} SentryMotionLog_s;

extern SentryMotionSample_s sentry_motion_stage;
extern volatile SentryMotionLog_s sentry_motion_log;
#endif
