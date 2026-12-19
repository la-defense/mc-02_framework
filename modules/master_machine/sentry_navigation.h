/** @file sentry_navigation.h
 * @brief 哨兵独立 USB CDC 导航。只接受底盘本体速度，不解释云台目标和发射字段。
 */
#ifndef SENTRY_NAVIGATION_H
#define SENTRY_NAVIGATION_H

#include <stdint.h>

#define NAVIGATION_MAX_AGE_MS 50u // 100 Hz 下行，约五个周期未更新即停止使用。

typedef struct {
    float vx_m_s, vy_m_s, wz_rad_s; // 车头为前，左移、逆时针为正。
    uint32_t received_ms;           // 帧头到达本板的时刻，不能用上位机时间判断超时。
    uint32_t generation;            // 断开 USB 后，旧连接的数据立即失效。
} NavigationCommand_t;

typedef struct {
    uint32_t joint_ms, motion_ms; // 两种测量各用自己的来源时刻。
    float pitch_rad, yaw_rad;     // 抬头为正；只用大 yaw 相对车头的角度。
    float vx_m_s, vy_m_s, wz_rad_s;
    uint8_t joint_valid, motion_valid; // 缺测时跳过该帧，不向 ROS 报告假零值。
} NavigationFeedback_t;

/** @brief 在 USB 启动前注册唯一接收回调，只调用一次。
 * @return 1 表示登记成功；CDC 已被其他业务占用时返回 0。
 */
uint8_t NavigationInit(void);

/** @brief 复制最近一条仍在有效期内的指令。
 * @param[out] out 速度及接收信息，失败不改写。
 * @return 有效返回 1，空指针、未收帧、断线或超时返回 0。
 */
uint8_t NavigationRead(NavigationCommand_t *out);

/** @brief 发布控制目标前复查原连接和接收时间，不延长指令寿命。
 * @param[in] command 由 NavigationRead 取得的指令。
 * @param[in] now_ms 本机当前毫秒数。
 * @return 仍有效返回 1，空指针或已失效返回 0。
 */
uint8_t NavigationCurrent(const NavigationCommand_t *command, uint32_t now_ms);

/** @brief 诊断任务将当拍有效的 0x1D、0x1E 合并提交，USB 忙时不排队。
 * @param[in] feedback 本轮传感器读数，NULL 或没有有效下行时不发送。
 * @return 传输层接受返回 1，否则返回 0。
 */
uint8_t NavigationSend(const NavigationFeedback_t *feedback);

#endif
