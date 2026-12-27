/** @file vision_smc_observer_test.c
 * @brief 只在内存里检查裸板诊断版。USB 只送原有模式 1 样本，模式 2 只填解码后的字段。
 */
#include "../../support/protocol_uart_binding_fake.h"
#include "../../test_check.h"
#include "master_process.h"
#include "vision_smc_observer.h"
#include "daemon.h"
#include "usb_transport_port.h"
#include <math.h>
#include <string.h>

// 生产 USB 和视觉模块共用可控时钟；记录是否有发送请求，不连接串口。
static uint32_t now_ms, sends;
static DaemonInstance daemon;
uint32_t HAL_GetTick(void) { return now_ms; }
DaemonInstance *DaemonRegister(const Daemon_Init_Config_s *config) { (void)config; return &daemon; }
uint8_t DaemonUnregister(DaemonInstance *instance) { (void)instance; return 1u; }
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
{ (void)data; (void)length; ++sends; return USB_ACCEPTED; }

// 同样的只跟踪样本走真实流解析器。观察器能读到，普通命令读取口只能见到释放值。
static void CheckReceiver(void)
{
    Vision_Recv_s *shared = VisionInit(PLATFORM_UART_INVALID);
    TEST_CHECK(shared != NULL && USBTransportProcess() == USB_OK);
    USBTransportOnLink(USB_LINK_CONFIGURED, 1u);
    TEST_CHECK(USBTransportProcess() == USB_OK);
    static const uint8_t tracking[] = {
        0x53,0x50,0x01,0xcd,0xcc,0x4c,0x3c,0x00,0x00,0x80,
        0xbe,0x00,0x00,0xc0,0x3f,0x00,0x00,0x00,0xbd,0x00,
        0x00,0xc0,0x3e,0x00,0x00,0x20,0xc0,0x3d,0x7c,
    };
    for (unsigned i=0; i<2u; ++i) {
        now_ms += 5u;
        USBTransportOnReceive(tracking, sizeof(tracking));
        TEST_CHECK(USBTransportProcessRx() == USB_OK);
        VisionSend(); // 裸板诊断版在这里取数试算，不回传可接管状态。
    }
    Vision_Status_t status;
    Vision_Recv_s readback;
    VisionGetSnapshot(&readback, &status);
    const Vision_Recv_s empty = {0};
    TEST_CHECK(vision_protocol_observer.sample.mode == 1u && status.rx_count == 2u);
    TEST_CHECK(sends == 0u && status.tx_count == 0u && status.mode == 0u);
    TEST_CHECK(!memcmp(&readback, &empty, sizeof(empty)) && !memcmp(shared, &empty, sizeof(empty)));
}

// 保持同一条模拟连接，在生产周期入口检查 1→2→0。模式 2 不经过组包或物理传输。
static void CheckDiagnosticCycle(void)
{
    const uint32_t link = vision_protocol_observer.generation;
    const Vision_Recv_s fields = {.mode=2u, .yaw_vel=-0.1f, .pitch_acc=2.0f};
    for (unsigned i=0; i<2u; ++i) {
        now_ms+=2u;
        VisionProtocolObserverReceive(&fields, now_ms, link, now_ms);
        VisionSend();
    }
    TEST_CHECK(vision_smc_observer.mode2.pairs == 1u && vision_smc_observer.mode1.pairs == 1u);
    TEST_CHECK(vision_smc_observer.mode2.pitch.accel_changed && vision_smc_observer.mode2.yaw.rate_changed);
    const Vision_Recv_s release={0};
    now_ms+=2u;
    VisionProtocolObserverReceive(&release, now_ms, link, now_ms);
    VisionSend();
    TEST_CHECK(!vision_smc_observer.seed_mode && !sends);
    now_ms+=2u;
    VisionProtocolObserverReceive(&fields, now_ms, link, now_ms);
    VisionSend();
    TEST_CHECK(vision_smc_observer.seed_mode==2u && vision_smc_observer.mode2.pairs == 1u);
    USBTransportOnLink(USB_LINK_RESET, 1u); // 连接通知还没执行，取样时就要撤销旧连接的起点。
    VisionSend();
    TEST_CHECK(!vision_smc_observer.seed_mode && !sends && !vision_protocol_observer.fresh);
}

// 直接把解码结果交给观察器，绝不组装或发送模式 2 的 SP 帧。
static void Observe(Vision_Recv_s fields, uint32_t ms, uint32_t generation, uint32_t age)
{
    VisionProtocolObserverReceive(&fields, ms, generation, ms + age);
    const VisionProtocolObserver_t copy = vision_protocol_observer;
    VisionSmcObserverStep(&copy, ms + age);
    TEST_CHECK((vision_smc_observer.sequence & 1u) == 0u);
}

static void Start(void)
{
    VisionProtocolObserverInit();
    VisionSmcObserverInit();
    TEST_CHECK(vision_smc_observer.magic == VISION_SMC_OBSERVER_MAGIC);
    TEST_CHECK(vision_smc_observer.seed_mode == 0u && vision_smc_observer.starts == 0u);
}

// 与 gimbal_smc_test 的 2 ms 数值例子交叉验证。两个轴分别只改变一个输入，能抓出串轴和漏项。
static void CheckDerivatives(void)
{
    Start();
    Vision_Recv_s f = {.mode=2u, .yaw=0.1f, .pitch=-0.2f};
    Observe(f, 100u, 1u, 0u);
    TEST_CHECK(vision_smc_observer.seed_mode == 2u && !vision_smc_observer.mode2.pairs);
    f.pitch_vel=0.1f; f.yaw_acc=-2.0f;
    Observe(f, 102u, 1u, 0u);
    VisionSmcPairs_t two = vision_smc_observer.mode2;
    TEST_CHECK(two.pairs == 1u && two.pitch.rate_changed == 1u && !two.pitch.accel_changed);
    TEST_CHECK(two.yaw.accel_changed == 1u && !two.yaw.rate_changed);
    // 0.1 rad/s 经 2/(8+2) 平滑；角度不变时速度项改变 72，加速度项单独改变 20。
    TEST_CHECK(fabsf(two.pitch.rate_abs_sum-72.0f) < 0.001f && !two.pitch.accel_abs_sum);
    TEST_CHECK(fabsf(two.yaw.accel_abs_sum-20.0f) < 0.001f && !two.yaw.rate_abs_sum);

    f.yaw_vel=-0.1f; f.pitch_acc=2.0f;
    Observe(f, 104u, 1u, 0u);
    two = vision_smc_observer.mode2;
    TEST_CHECK(two.pairs == 2u && two.pitch.rate_changed == 2u && two.pitch.accel_changed == 1u);
    TEST_CHECK(two.yaw.rate_changed == 1u && two.yaw.accel_changed == 2u);
    TEST_CHECK(fabsf(two.pitch.rate_abs_sum-144.0f)<0.001f && fabsf(two.pitch.accel_abs_sum-20.0f)<0.001f);
    // 同一时刻重复轮询不能让一条样本多计一次。
    const VisionProtocolObserver_t same = vision_protocol_observer;
    const uint32_t sequence = vision_smc_observer.sequence;
    VisionSmcObserverStep(&same, 105u);
    TEST_CHECK(vision_smc_observer.sequence == sequence && vision_smc_observer.mode2.pairs == 2u);
    f.mode=1u;
    Observe(f, 106u, 1u, 0u);
    TEST_CHECK(vision_smc_observer.mode1.pairs == 0u && vision_smc_observer.starts == 2u);
    Observe(f, 108u, 1u, 0u);
    TEST_CHECK(vision_smc_observer.mode1.pairs == 1u && vision_smc_observer.mode2.pairs == 2u);
    f.mode=2u;
    Observe(f, 110u, 1u, 0u);
    TEST_CHECK(vision_smc_observer.mode2.pairs == 2u);
    f=(Vision_Recv_s){.mode=2u, .pitch=-0.15f};
    Observe(f, 112u, 1u, 0u); // 角度变了，明确给出的零速度和零加速度不应表现成非零贡献。
    TEST_CHECK(vision_smc_observer.mode2.pairs == 3u);
    TEST_CHECK(vision_smc_observer.mode2.pitch.rate_changed == 2u && vision_smc_observer.mode2.pitch.accel_changed == 1u);
}

// 给两组完全相同的速度和加速度。每个数都不同，能发现切到模式 2 后串轴、漏项或额外缩放。
static void CheckModeParity(void)
{
    Start();
    Vision_Recv_s fields = {.mode=1u, .yaw_vel=0.05f, .yaw_acc=-1.0f, .pitch_vel=-0.1f, .pitch_acc=2.0f};
    Observe(fields, 10u, 1u, 0u);
    Observe(fields, 12u, 1u, 0u);
    fields.mode=2u;
    Observe(fields, 14u, 1u, 0u);
    Observe(fields, 16u, 1u, 0u);
    const VisionSmcObserver_t result = vision_smc_observer;
    TEST_CHECK(result.starts == 2u && !result.failed); // 换模式时先重新取起点。
    TEST_CHECK(result.mode1.pairs == 1u && result.mode2.pairs == 1u);
    const VisionSmcPairs_t group[] = {result.mode1, result.mode2};
    for (unsigned i=0; i<2u; ++i) {
        // 2 ms 内这四个数都没有碰到变化率上限，三次试算之间的差可分别核对。
        TEST_CHECK(fabsf(group[i].yaw.rate_abs_sum-36.0f) < 0.001f);
        TEST_CHECK(fabsf(group[i].yaw.accel_abs_sum-10.0f) < 0.001f);
        TEST_CHECK(fabsf(group[i].pitch.rate_abs_sum-72.0f) < 0.001f);
        TEST_CHECK(fabsf(group[i].pitch.accel_abs_sum-20.0f) < 0.001f);
    }
}

static void CheckBreaks(void)
{
    Start();
    Vision_Recv_s f = {.mode=2u, .pitch_acc=2.0f};
    Observe(f, UINT32_MAX-9u, 4u, 0u);
    Observe(f, 10u, 4u, 20u); // 跨回绕，接收间隔与年龄恰好都是 20 ms。
    TEST_CHECK(vision_smc_observer.mode2.pairs == 1u);
    Observe(f, 31u, 4u, 0u); // 间隔 21 ms，改用这帧作新起点。
    Observe(f, 31u, 4u, 0u); // 两份不同的记录却没有时间差。
    TEST_CHECK(vision_smc_observer.mode2.pairs == 1u && vision_smc_observer.starts == 3u);
    Observe(f, 33u, 4u, 21u); // 这帧在原协议观察器里仍新鲜，试算已不再使用。
    TEST_CHECK(vision_protocol_observer.fresh && !vision_smc_observer.seed_mode);
    Observe(f, 55u, 4u, 0u);
    Observe(f, 57u, 5u, 0u); // 换连接，不能沿用旧起点。
    TEST_CHECK(vision_smc_observer.mode2.pairs == 1u);
    Observe((Vision_Recv_s){0}, 59u, 5u, 0u);
    TEST_CHECK(!vision_smc_observer.seed_mode);
    Observe(f, 61u, 5u, 0u);
    Vision_Recv_s bad=f;
    bad.yaw_acc=NAN;
    Observe(bad, 63u, 5u, 0u); // 旧记录仍保留，但坏帧要打断试算。
    TEST_CHECK(vision_protocol_observer.fresh && !vision_smc_observer.seed_mode);
    Observe(f, 65u, 5u, 0u);
    // 两次轮询之间丢了一条释放记录；即使最后模式相同，也不能跨过它。
    const Vision_Recv_s release = {0};
    VisionProtocolObserverReceive(&release, 66u, 5u, 66u);
    Observe(f, 67u, 5u, 0u);
    TEST_CHECK(vision_smc_observer.mode2.pairs == 1u);
    VisionProtocolObserverPoll(68u, 1u, 1u); // CRC 计数改变，不能拿上次通过的帧重算。
    VisionProtocolObserver_t copy = vision_protocol_observer;
    VisionSmcObserverStep(&copy, 68u);
    TEST_CHECK(!vision_smc_observer.seed_mode);
    Observe(f, 69u, 5u, 0u);
    VisionProtocolObserverPoll(70u, 0u, 1u);
    copy=vision_protocol_observer;
    VisionSmcObserverStep(&copy, 70u);
    TEST_CHECK(!vision_smc_observer.seed_mode);
    Observe(f, 71u, 6u, 0u);
    copy=vision_protocol_observer;
    VisionSmcObserverStep(&copy, 92u); // 没有新帧也要检查年龄。
    TEST_CHECK(!vision_smc_observer.seed_mode && vision_smc_observer.mode2.pairs == 1u);
    Observe(f, 93u, 6u, 0u);
    VisionSmcObserverStep(NULL, 93u);
    TEST_CHECK(!vision_smc_observer.seed_mode && !vision_smc_observer.failed);
}

int main(void)
{
    CheckReceiver();
    TEST_CHECK(vision_smc_observer.mode1.pairs == 1u);
    TEST_CHECK(vision_smc_observer.mode1.pitch.accel_changed == 1u);
    TEST_CHECK(vision_smc_observer.mode1.yaw.rate_changed == 1u);
    CheckDiagnosticCycle();
    CheckDerivatives();
    CheckModeParity();
    CheckBreaks();
    return 0;
}
