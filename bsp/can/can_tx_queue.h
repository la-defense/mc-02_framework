/** @file can_tx_queue.h
 * @brief 生产批量发送队列的无HAL入口；帧副本、排序、期限及结果规则与旧H723共用。
 * @note 存储由调用者长期持有；所有调用串行执行，IRQ使用时由平台保护临界区。
 */
#ifndef MC02_CAN_TX_QUEUE_H
#define MC02_CAN_TX_QUEUE_H
#include "can_tx_queue_internal.h"
typedef struct {
    CANTxScheduler_t scheduler; /**< 与原生产队列相同的固定容量存储。 */
    uint32_t result_expiry[CAN_TX_RESULT_HISTORY]; /**< 全部交给硬件后仍保留来源期限。 */
    uint8_t bus_index, ownership_uncertain;
} CANTxQueue;
/** @brief 后端复制并提交一帧，返回1已接受、0忙、负值错误。
 * @param[in,out] context 后端长期状态。
 * @param[in] frame 只在本次调用有效；后端必须复制字节。
 * @param[in] expiry_ms 原绝对截止时间，不能从提交时重新续期。
 * @param[out] slot 已接受时写入0～15的硬件位置。
 * @note 不得在该回调内重入队列或报告完成；接受返回前须已取得硬件位置。
 */
typedef int (*CANTxStart)(void *context,const CAN_TxFrame_t *frame,uint32_t expiry_ms,uint8_t *slot);
/** @brief 启动前初始化；失败不修改输出，运行中不得重新初始化。
 * @param[out] queue 非NULL长期存储。
 * @param[in] bus_index 0～2，用于本机请求编号区分。
 * @param[in] config 非NULL，容量和位速率须合法。
 * @return 1成功，0参数错误。
 */
uint8_t CANTxQueueInit(CANTxQueue *queue,uint8_t bus_index,const CAN_TxBusConfig_t *config);
/** @brief 原子复制完整帧组；失败保持request_id原值。
 * @param[in,out] queue 已初始化实例。
 * @param[in] source,frames,count 来源及1～13帧；字节提交后可立即复用。
 * @param[in] priority 调度优先级，urgent到background。
 * @param[in] now_ms,expiry_ms 本机当前时刻及原截止时刻，剩余期限1～INT32_MAX毫秒。
 * @param[out] request_id 接受时写入非零编号。
 * @return 提交结果，成功不表示已完成发送。
 */
CAN_TxSubmitStatus_t CANTxQueueSubmit(CANTxQueue *queue,const void *source,const CAN_TxFrame_t *frames,
    size_t count,CAN_TxPriority_t priority,uint32_t now_ms,uint32_t expiry_ms,uint32_t *request_id);
/** @brief 只检查软件及在途组的来源期限，不触碰硬件。
 * @param[in,out] queue 已初始化实例。
 * @param[in] now_ms 本机毫秒时刻。
 */
void CANTxQueueExpire(CANTxQueue *queue,uint32_t now_ms);
/** @brief 推进最多一帧，不等待硬件空闲。
 * @param[in,out] queue 已初始化实例。
 * @param[in] now_ms 本机毫秒时刻。
 * @param[in] start,context 后端提交入口及上下文，start非NULL。
 * @param[in] check,check_context 可选的本轮发送时限检查；不得重入队列。
 * @note 后端已知繁忙时应先处理完成通知；不应无界反复调用本入口消耗重试。
 */
void CANTxQueueProcess(CANTxQueue *queue,uint32_t now_ms,CANTxStart start,void *context,
    CAN_TxCheckStartFn_t check,void *check_context);
/** @brief 仅凭真实硬件完成/中止证据归还一个位置；重复或无归属通知被忽略。
 * @param[in,out] queue 已初始化实例。
 * @param[in] slot 先前已接受的硬件位置。
 * @param[in] success 1真实发送完成，0中止/失败；error为后端原始错误。
 */
void CANTxQueueNotify(CANTxQueue *queue,uint8_t slot,uint8_t success,uint32_t error);
/** @brief 查询结果；返回0时不修改输出。
 * @param[in] queue 已初始化实例。
 * @param[in] id 非零请求编号。
 * @param[out] result 非NULL输出。
 * @return 1找到，0不存在/已回收/参数错误。
 */
uint8_t CANTxQueueGet(const CANTxQueue *queue,uint32_t id,CAN_TxResult_t *result);
/** @brief 取消未提交余帧；已接受帧仍须等硬件通知，不会自动重发。
 * @param[in,out] queue 已初始化实例。
 * @param[in] id 请求编号。
 * @return 1取消，0不存在或已经全部提交。
 */
uint8_t CANTxQueueCancel(CANTxQueue *queue,uint32_t id);
/** @brief 输入失效时取消全部旧请求，保留硬件未完成计数供后端归还。
 * @param[in,out] queue 已初始化实例。
 */
void CANTxQueueCancelAll(CANTxQueue *queue);
#endif
