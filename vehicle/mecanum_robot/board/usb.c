/** @file usb.c
 * @brief micro USB 的 CDC 服务。中断只推进设备栈，前台处理连接、时限、姿态和 SP。
 */
#include "board.h"
#include "tusb.h"
#include "device/dcd.h"

enum { STATUS_PERIOD_MS = 5, TX_STALL_MS = 30, MAX_BACKLOG_MS = 10 };
static volatile uint32_t bus_epoch; // 中断写，前台读取，避免在 ISR 内清运动控制状态。
static uint32_t seen_epoch, earliest, last_tx;
static bool tx_busy, dtr;

void OTG_FS_IRQHandler(void) { tusb_int_handler(0, true); }
uint32_t tusb_time_millis_api(void) { return Millis(); }

// 车载供电时未必有拔线回调，因此控制侧另有独立的有效帧超时。
void tud_event_hook_cb(uint8_t port, uint32_t event, bool in_isr)
{
    (void)port;
    (void)in_isr;
    if (event == DCD_EVENT_BUS_RESET || event == DCD_EVENT_UNPLUGGED || event == DCD_EVENT_SUSPEND)
        ++bus_epoch;
}

bool UsbSessionCurrent(void) { return seen_epoch == bus_epoch; }

void tud_cdc_tx_complete_cb(uint8_t itf)
{
    if (!itf) tx_busy = false;
}

// 一次排队内可能既复位又完成配置。重开端点后不能继续等上次发送的完成事件。
void tud_mount_cb(void)
{
    tx_busy = dtr = false;
    ++bus_epoch;
}

void tud_cdc_line_state_cb(uint8_t itf, bool new_dtr, bool rts)
{
    (void)rts;
    if (itf) return;
    // 有些主机不置 DTR，不能依靠它使能。若曾置位又主动关闭，仍要撤销旧连接。
    if (dtr && !new_dtr) ++bus_epoch; // 只认下降沿；不把重复设置当作重连。
    dtr = new_dtr;
}

bool UsbInit(void)
{
    BoardUsbPins();
    earliest = Millis();
    const tusb_rhport_init_t init = {.role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_FULL};
    return tusb_init(0, &init);
}

static void SendStatus(Infantry *c, uint32_t now)
{
    if (tx_busy || now - last_tx < STATUS_PERIOD_MS || now - c->last_ms >= PERIOD_MS) return;
    Vision_Send_s frame;
    if (!InfantryVisionStatus(c, now, &frame)) return;
    // 最多保留一份正在传输的姿态。没有读者时不轮询等待，也不排起一串过期状态。
    last_tx = now;
    if (tud_cdc_write_available() >= sizeof frame &&
        tud_cdc_write(&frame, sizeof frame) == sizeof frame &&
        tud_cdc_write_flush() == sizeof frame) {
        tx_busy = true;
        ++board_status.usb_tx;
    } else {
        (void)tud_cdc_write_clear();
        ++board_status.usb_drop;
        InfantryVisionLink(c, false);
    }
}

void UsbPoll(Infantry *c)
{
    uint32_t now = Millis();
    tud_task_ext(0, false); // 单次最多处理八个事件，不在 USB 上等待。
    bool ready = tud_cdc_ready();
    if (!UsbSessionCurrent() || !ready) {
        seen_epoch = bus_epoch; // 中断只改代号，真正清数据在这里完成。
        if (c->vision.online) InfantryVisionLink(c, false); // 同一个断开区间只撤销一次。
        if (!tud_mounted()) {
            tx_busy = false; // 重新配置端点后旧的完成事件不再到来。
            dtr = false;
        }
        if (ready) tud_cdc_read_flush(); // 很快重连时端点可能已开，丢弃边界不清的残包。
        earliest = now; // 后续只使用重开后的字节。
        return;
    }

    // 取上次排空时刻作为最早到达时间，宁可提前过期，也不把积压在栈里的帧标成新帧。
    bool delayed = now - earliest >= MAX_BACKLOG_MS;
    bool stalled = tx_busy && now - last_tx >= TX_STALL_MS;
    if (delayed || stalled) {
        if (c->vision.online) {
            InfantryVisionLink(c, false);
            ++board_status.usb_drop;
        }
        tud_cdc_read_flush();
    } else {
        if (!c->vision.online) InfantryVisionLink(c, true);
        // 兼容两种 Gimbal 构造方式：主动发中立请求，或打开串口置 DTR 后等第一帧。
        // DTR 只允许回传，绝不会单独给云台授权，更不会被当成新目标。
        c->vision.listener = dtr;
        uint8_t bytes[CFG_TUD_CDC_RX_BUFSIZE];
        if (tud_cdc_available()) {
            uint32_t n = tud_cdc_read(bytes, sizeof bytes);
            if (n) InfantryVisionInput(c, bytes, n, earliest, now);
        }
        if (UsbSessionCurrent()) SendStatus(c, now);
    }
    if (!tud_task_event_ready()) earliest = now; // 事件队列仍有积压就不向前移动接收时刻。
}
