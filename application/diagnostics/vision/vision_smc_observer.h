/** @file vision_smc_observer.h
 * @brief 裸板 SP 诊断版：用两帧数据分别检查角速度、角加速度能否改变滑模计算值。
 * @note 只读模式 1、2 的字段。只公布次数和差值绝对值之和，不提供电机指令。
 */
#ifndef MC02_VISION_SMC_OBSERVER_H
#define MC02_VISION_SMC_OBSERVER_H

#include "vision_protocol_observer.h"

#define VISION_SMC_OBSERVER_MAGIC 0x534D4331u // SMC1，与原 112 字节协议记录分开放置。
#define VISION_SMC_PAIR_MAX_MS 20u // 每份样本的最大年龄，也是相邻试算样本允许的最大间隔。

typedef struct {
    uint32_t rate_changed;  ///< 只加入同帧角速度后，计算结果不同的次数。
    uint32_t accel_changed; ///< 已有角速度，再加入同帧角加速度后，结果不同的次数。
    float rate_abs_sum;     ///< 速度造成的绝对差累计，单位为试算数值，不是实测力矩。
    float accel_abs_sum;    ///< 加速度造成的绝对差累计，单位同上。
} VisionSmcChanges_t;

typedef struct {
    uint32_t pairs;         ///< 同模式、同连接且两轴计算都成功的样本对数。
    VisionSmcChanges_t yaw;
    VisionSmcChanges_t pitch;
} VisionSmcPairs_t;

typedef struct {
    uint32_t sequence;      ///< 读之前和读之后须相等且为偶数。
    uint32_t magic;
    uint32_t seed_mode;     ///< 已保留的起点来自模式 1 或 2；0 表示没有可用起点。
    uint32_t starts;        ///< 首帧只记起点，不计为两帧试算。
    uint32_t failed;        ///< 滑模计算失败的对数，不计入任一轴的比较。
    VisionSmcPairs_t mode1; ///< 只跟踪样本，仍然只试算。
    VisionSmcPairs_t mode2; ///< 本诊断版的模式 2 无发射含义。
} VisionSmcObserver_t;

extern volatile VisionSmcObserver_t vision_smc_observer;

/** @brief 初始化时清除两轴累计值和上一次的起点，先于首次轮询调用。 */
void VisionSmcObserverInit(void);

/** @brief 用最近一份 SP 观察记录试算，限一个任务串行调用，不发送任何数据。
 * @param[in] record 同一次复制的完整协议观察记录。空指针、过期、断线或拒绝帧会撤销起点。
 * @param[in] now_ms 复制时的本机毫秒时刻，可跨 uint32_t 回绕。
 * @note 同一帧重复轮询不重复计算；跳过记录、换连接或换模式后只从新样本重新开始。
 */
void VisionSmcObserverStep(const VisionProtocolObserver_t *record, uint32_t now_ms);
#endif
