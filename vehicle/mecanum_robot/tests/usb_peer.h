/** @file usb_peer.h
 * @brief 进程内 USB 夹具。只有测试链接此文件，既不打开设备也不提供真实发送接口。
 */
#ifndef MI_USB_PEER_H
#define MI_USB_PEER_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
/** @brief 启动内存主机，完成一次枚举和双下准备；每进程仅调用一次。 */
void PeerBegin(void);
/** @brief 推进合成传感器、控制和通信。@param[in] ms 模拟时长，单位 ms。 */
void PeerAdvance(unsigned ms);
/** @brief 将字节提交到 CDC OUT。@param[in] p 字节块。@param[in] size 长度 1～64。 */
void PeerSend(const uint8_t *p, size_t size);
/** @brief 取出待发送的一帧状态。@param[out] out 至少 43 字节。@return 0 或 43。 */
size_t PeerStatus(uint8_t *out);
/** @brief 模拟左下右中或双下。@param[in] enabled 非零为仅云台，否则停机。 */
void PeerGimbal(int enabled);
/** @brief 注入控制线变化。@param[in] enabled 非零表示主机置位 DTR。 */
void PeerDtr(int enabled);
/** @brief 查询模拟车状态。@return 在仅云台档使用视觉目标时非零。 */
int PeerTracking(void);
/** @brief 独立 CDC 回放测试入口，检查失败时以非零状态退出。 */
void PeerTest(void);
#ifdef __cplusplus
}
#endif
#endif
