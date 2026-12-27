/**
 * @file rm_referee.h
 * @brief 声明裁判帧接收、复制读取和串口发送接口。
 * 先注册唯一UART，再由任意任务复制读取；UI不参与接收初始化。
 * @author kidneygood (you@domain.com)
 * @version 0.1
 * @date 2022-11-18
 * @copyright Copyright (c) 2022
 */
#ifndef RM_REFEREE_H
#define RM_REFEREE_H

#include <stdint.h>
#include "../../../platform/api/platform_resources.h"
#include "referee_snapshot.h"
#include "referee_tx.h"

#define REFEREE_LINK_TIMEOUT_MS 300u

/** @brief 按命令发送频率设置的期限；0x0002、0x0206、0x0207、0x0301为事件记录，不使用期限。 */
/** @brief 交互规则的赛项标识；不自动代表官方规则已核验。 */
typedef enum {
    REFEREE_COMPETITION_NONE = 0,
    REFEREE_COMPETITION_RMUC_2026,
    REFEREE_COMPETITION_RMUL_2026
} RefereeCompetition_t;

/** @brief 当前仅实现2026 V2.0的机器人交互线上格式。 */
typedef enum {
    REFEREE_PROTOCOL_NONE = 0,
    REFEREE_PROTOCOL_2026_V2
} RefereeInteractionProtocol_t;

/** @brief 由车型配置提供的通信对象，位0～8分别对应同队编号1～9。 */
typedef struct {
    RefereeCompetition_t competition; /**< 赛项及规则年份；NONE关闭机器人交互。 */
    RefereeInteractionProtocol_t protocol; /**< 启用交互时须为REFEREE_PROTOCOL_2026_V2。 */
    uint8_t local_role; /**< 本机同队编号1～9，不包含红蓝前缀。 */
    uint16_t tx_roles; /**< 允许发送的同队对象掩码。 */
    uint16_t rx_roles; /**< 允许接收的同队对象掩码。 */
} RefereeInteractionPolicy_t;

typedef struct {
    uint32_t timeout_10hz_ms; /**< 0x0201、0x0202、0x0208的有效期限，1～INT32_MAX ms。 */
    uint32_t timeout_3hz_ms;  /**< 0x0003、0x0204、0x0209、0x020A的有效期限，1～INT32_MAX ms。 */
    uint32_t timeout_1hz_ms;  /**< 1Hz命令的有效期限，1～INT32_MAX ms。 */
    uint32_t timeout_map_ms;  /**< 0x0303最近内容的有效期限，1～INT32_MAX ms。 */
    RefereeInteractionPolicy_t interaction; /**< 采用2026 V2.0协议；配置由调用者核验赛规。 */
} RefereeConfig_t;

/** @brief 初始化或快照读取的结果。 */
typedef enum {
    REFEREE_OK = 0,
    REFEREE_ERROR_ARGUMENT,
    REFEREE_ERROR_CONFIG,
    REFEREE_ERROR_ALREADY_INITIALIZED,
    REFEREE_ERROR_NOT_INITIALIZED,
    REFEREE_ERROR_RESOURCE
} RefereeStatus_t;

/**
 * @brief 注册唯一裁判UART并启动跨块帧解析。
 * @param[in] port 车型指定的逻辑串口；未绑定的编号返回参数错误。
 * @param[in] config 可为NULL；非NULL时完整复制，四个期限必须在1～INT32_MAX ms。
 * @return REFEREE_OK或具体参数、配置、重复初始化及资源错误；失败不覆盖已运行实例。
 * @note 默认期限为10Hz组300ms、3Hz组1000ms、1Hz组及0x0303为3000ms。UI可在接收成功后单独绑定。
 *       候选帧最长128字节，首字节RxEvent时间向后50ms内必须完成组帧，边界允许。
 *       默认关闭机器人交互；启用时填写赛项、本机编号和收发掩码，调用者负责按具体比赛阶段核验。
 *       配置固定至重启，合法机器人状态须与本机编号相符；UI不受此配置影响。
 */
RefereeStatus_t RefereeInit(PlatformUartPort_t port, const RefereeConfig_t *config);

/**
 * @brief 一次复制全部命令数据、各自期限状态和链路诊断。
 * @param[out] output 接收完整副本；NULL返回参数错误。未初始化时清零整个可写输出。
 * @return REFEREE_OK、REFEREE_ERROR_ARGUMENT或REFEREE_ERROR_NOT_INITIALIZED。
 * @note 可从任务调用；复制期间接收发布暂时停止。查询不消费数据、不续期，周期数据必须检查state。
 *       事件命令只报告最近记录和年龄，不表示事件仍有效，也不会重放动作。
 */
RefereeStatus_t RefereeGetSnapshot(RefereeSnapshot_t *output);

/** @brief 在一次短临界区内取得底盘额度、供电许可及缓冲能量。
 * @param[out] output 非空时接收各组原时间、状态及两组恢复时刻。过期或未收到的一组数据清零，状态仍可查询。
 * @return REFEREE_OK 或具体参数／未初始化错误。未初始化时清零输出。
 * @note 任务中使用。查询不会延长期限，两个来源也不会互相续期。
 *       新鲜的 0 W 不授予功率。新鲜的 0 J 仍可查询，同时撤销缓冲区间。
 *       上限下调时记录新生效时刻，并废止依赖旧上限的缓冲编号。
 */
RefereeStatus_t RefereeGetChassisPower(RefereeChassisPower_t *output);

/** @brief 检查底盘目标使用的两组裁判数据是否仍处于同一连续有效区间。
 * @param[in] generation 由 RefereeGetChassisPower 交付的非零编号。
 * @param[in] now_ms 调用方读取的本机毫秒时刻，可回绕。接口以同一时钟中较晚的观察复核期限。
 * @return 1 表示区间未中断、上限和供电许可有效、缓冲仍新鲜且大于 0 J，否则为 0。
 * @note 任务上下文调用，可在已有任务临界区中使用，不等待，也不发送报文。
 */
uint8_t RefereeBufferedPowerIsCurrent(uint32_t generation, uint32_t now_ms);

/**
 * @brief 复制最近一条合法机器人交互内容及其接收信息。
 * @param[out] output 非空时接收副本；未初始化时清零，空指针返回参数错误。
 * @return REFEREE_OK、REFEREE_ERROR_ARGUMENT或REFEREE_ERROR_NOT_INITIALIZED。
 * @note 普通任务调用，查询不消费记录或刷新时间；received为0表示从未接收。
 *       内容ID为0x0200～0x02FF，长度为0～112字节。后来的合法记录会覆盖旧记录，
 *       业务自行判断来源年龄及是否允许使用；数据不携带服务器生成时间或对端确认。
 *       接收还检查初始化时配置的来源掩码；具体赛项及阶段的规则由配置者核验。
 */
RefereeStatus_t RefereeGetInteraction(RefereeInteractionRecord_t *output);

/** @brief 用0x0201本组期限检查机器人身份，普通任务可调用。
 * @param[in] robot_id 需要匹配的线上机器人编号。
 * @return 1为已收到、仍新鲜且编号相同，否则0；不会续期或消费数据。
 */
uint8_t RefereeIdentityMatches(uint16_t robot_id);
#endif
