/** @file vision_auto_send_test.c
 * @brief 非观察器 SP 组合在从未收到上位机帧时也要发送 43 字节状态帧。
 */
#include "protocol_uart_binding_fake.h"
#include "crc.h"
#include "test_check.h"
#include "master_process.h"
#include "vision_protocol.h"
#include "daemon.h"
#include "usb_transport_port.h"
#include <string.h>
#include <math.h>

static uint32_t now_ms, usb_sends;
static uint8_t sent[64];
static uint16_t sent_length;
static DaemonInstance daemon_instance;

uint32_t HAL_GetTick(void) { return now_ms; }
DaemonInstance *DaemonRegister(const Daemon_Init_Config_s *config)
{ (void)config; return &daemon_instance; }
uint8_t DaemonUnregister(DaemonInstance *instance) { (void)instance; return 1u; }
void DaemonReload(DaemonInstance *instance) { (void)instance; }
DaemonStatus_t DaemonReportAt(DaemonInstance *instance, uint32_t received_ms, uint8_t flags)
{ (void)instance; (void)received_ms; (void)flags; return DAEMON_OK; }
uint8_t DaemonIsOnline(DaemonInstance *instance) { (void)instance; return 1u; }

uint32_t USBPortNowMs(void) { return now_ms; }
uint32_t USBPortEnter(void) { return 0u; }
void USBPortExit(uint32_t saved) { (void)saved; }
uint8_t USBPortInISR(void) { return 0u; }
uint8_t USBPortAcquireTick(void) { return 1u; }
void USBPortReleaseTick(void) {}
USBStatus_t USBPortStart(void) { return USB_OK; }
USBStatus_t USBPortStop(void) { return USB_OK; }
USBStatus_t USBPortSubmit(const uint8_t *data, size_t length)
{
    TEST_CHECK(data != NULL && length <= sizeof(sent));
    memcpy(sent, data, length);
    sent_length = (uint16_t)length;
    ++usb_sends;
    return USB_ACCEPTED;
}

int main(void)
{
    now_ms = 0u;
    TEST_CHECK(VisionInit(PLATFORM_UART_INVALID) != NULL);
    TEST_CHECK(USBTransportProcess() == USB_OK);
    USBTransportOnLink(USB_LINK_CONFIGURED, 1u);
    TEST_CHECK(USBTransportProcess() == USB_OK);

    Vision_Status_t status;
    VisionGetStatus(&status);
    TEST_CHECK(status.rx_count == 0u && !status.has_valid_frame && !status.online);

    VisionUpdateTx(1u, 1.0f, 0.0f, 0.0f, 0.0f, 0.5f, -0.25f, -0.1f, 0.2f, 30.0f, 17u);
    VisionSend();
    TEST_CHECK(usb_sends == 1u && sent_length == VISION_STATUS_FRAME_SIZE);
    const Vision_Send_s *frame = (const Vision_Send_s *)sent;
    TEST_CHECK(frame->head[0] == 'S' && frame->head[1] == 'P' && frame->mode == 1u);
    TEST_CHECK(frame->q[0] == 1.0f && frame->yaw == 0.5f && frame->bullet_count == 17u);
    TEST_CHECK(VisionProtocolCheckCRC16(sent, sent_length));

    for (unsigned i = 0u; i < 10u; ++i)
    {
        USBTransportOnTxComplete();
        TEST_CHECK(USBTransportProcess() == USB_OK);
        now_ms += 5u;
        VisionSend();
        TEST_CHECK(usb_sends == 2u + i && sent_length == VISION_STATUS_FRAME_SIZE);
        TEST_CHECK(VisionProtocolCheckCRC16(sent, sent_length));
    }
    VisionGetStatus(&status);
    TEST_CHECK(status.rx_count == 0u && !status.has_valid_frame);
    return 0;
}
