// 对接外部 sentry_serial_bridge 的实际 buildFrame / parseFrame，无需 ROS 运行环境。
// 编译命令见 docs/学习笔记/39-独立USB导航与桥接互验.md；不把外部仓库作为普通主机测试的依赖。
#include "sentry_serial_bridge/protocol.hpp"
#include <cassert>
#include <cstdio>
#include <limits>
extern "C" {
#include "sentry_navigation.h"
#include "usb_transport.h"
#include "platform_irq.h"
uint32_t PlatformTimeNowMs(void); // C++ 测试只替换时钟，不引入 C11 原子类型。
}
using namespace sentry_serial_bridge;
using Bytes = std::vector<uint8_t>;

static USBTransportConfig_t callbacks;
static Bytes sent;
static uint32_t tick, generation = 1, sequence, reports;
static bool busy;
uint32_t PlatformTimeNowMs() {return tick;}
PlatformIrqState_t PlatformIrqSaveAndDisable() {return 0;}
void PlatformIrqRestore(PlatformIrqState_t) {}
USBStatus_t USBTransportInit(const USBTransportConfig_t *config)
{
    callbacks = *config;
    return USB_OK;
}
uint8_t USBTransportGenerationIsCurrent(uint32_t id) {return id == generation;}
void USBTransportReportValidCommand(uint32_t id, uint32_t ms)
{
    assert(id == generation && tick - ms <= NAVIGATION_MAX_AGE_MS);
    ++reports;
}
USBStatus_t USBTransportSubmit(const uint8_t *data, size_t size, uint32_t *id)
{
    if (busy) return USB_BUSY;
    sent.assign(data, data + size);
    *id = 1;
    return USB_ACCEPTED;
}

static void Feed(const Bytes &bytes, uint32_t ms)
{
    tick = ms;
    const USBRxBlock_t block{bytes.data(), bytes.size(), ms, ++sequence, generation};
    callbacks.receive(nullptr, &block);
}

template <typename T>
static T Parse(size_t offset, uint8_t expected)
{
    size_t frame_size = 0;
    uint8_t id, length;
    const uint8_t *payload;
    assert(parseFrame(sent.data() + offset, sent.size() - offset, frame_size, id, payload, length)
           == ParseStatus::kOk);
    assert(id == expected && length == sizeof(T) && frame_size == length + 6u);
    T result{};
    std::memcpy(&result, payload, length);
    return result;
}

int main()
{
    assert(NavigationInit() && callbacks.receive);
    NavigationCommand_t cmd{};
    NavigationFeedback_t feedback{};
    assert(!NavigationRead(&cmd) && !NavigationSend(&feedback));
    RobotCmdPayload p{};
    p.time_stamp = 0x5a125a34; // 载荷中也允许出现帧头字节。
    p.vx = 1.25f; p.vy = -0.75f; p.wz = 2.0f;
    const auto first = buildFrame(kIdRobotCmd, &p, sizeof(p));
    for (size_t i = 1; i < first.size(); ++i)
    {
        ++generation;
        Feed({first.begin(), first.begin() + i}, 100);
        assert(!NavigationRead(&cmd));
        Feed({first.begin() + i, first.end()}, 102);
        assert(NavigationRead(&cmd) && cmd.received_ms == 100 && cmd.vx_m_s == p.vx &&
               cmd.vy_m_s == p.vy && cmd.wz_rad_s == p.wz);
    }
    assert(reports == 48);
    for (size_t i = 0; i < first.size(); ++i)
    {
        Bytes bad = first;
        bad[i] ^= 1;
        Feed(bad, 120);
    }
    p.vx = std::numeric_limits<float>::quiet_NaN();
    Feed(buildFrame(kIdRobotCmd, &p, sizeof(p)), 130);
    p.vx = 2.51f;
    Feed(buildFrame(kIdRobotCmd, &p, sizeof(p)), 131);
    Feed(buildFrame(0x02, &p, sizeof(p)), 132);
    Feed(buildFrame(kIdRobotCmd, &p, sizeof(p) - 1), 133);
    assert(reports == 48); // 坏 CRC、错误类型、错误长度、NaN、超限都不能续期。
    tick = 150; assert(NavigationRead(&cmd) && cmd.received_ms == 100);
    tick = 151; assert(!NavigationRead(&cmd));

    const Bytes head(first.begin(), first.begin() + 24), tail(first.begin() + 24, first.end());
    Feed(head, 200); ++sequence; Feed(tail, 201); assert(!NavigationRead(&cmd));
    Feed(head, 210); ++generation; Feed(tail, 211); assert(!NavigationRead(&cmd));
    Feed(head, 220); Feed(tail, 271); assert(!NavigationRead(&cmd));
    p.vx = -0.5f;
    const auto second = buildFrame(kIdRobotCmd, &p, sizeof(p));
    Bytes joined = head; // 坏半帧后紧跟两个好帧，最终只保留新速度。
    joined.insert(joined.end(), first.begin(), first.end());
    joined.insert(joined.end(), second.begin(), second.end());
    Feed(joined, UINT32_MAX - 4);
    tick = 3;
    assert(reports == 50 && NavigationRead(&cmd) && cmd.vx_m_s == p.vx);

    feedback.joint_valid = feedback.motion_valid = 1;
    feedback.pitch_rad = 0.125f; feedback.yaw_rad = -1.57f;
    feedback.vx_m_s = -0.4f; feedback.vy_m_s = 0.8f; feedback.wz_rad_s = -0.3f;
    feedback.joint_ms = 1; feedback.motion_ms = 2;
    assert(NavigationSend(&feedback) && sent.size() == 40);
    const auto joint = Parse<JointStatePayload>(0, kIdJointState);
    const auto motion = Parse<RobotMotionPayload>(18, kIdRobotMotion);
    assert(joint.time_stamp == 1 && joint.pitch == feedback.pitch_rad && joint.yaw == feedback.yaw_rad);
    assert(motion.time_stamp == 2 && motion.vx == feedback.vx_m_s &&
           motion.vy == feedback.vy_m_s && motion.wz == feedback.wz_rad_s);
    feedback.motion_valid = 0;
    assert(NavigationSend(&feedback) && sent.size() == 18);
    feedback.motion_valid = 1; feedback.joint_valid = 0;
    assert(NavigationSend(&feedback) && sent.size() == 22);
    busy = true; assert(!NavigationSend(&feedback));
    busy = false; ++generation;
    assert(!NavigationRead(&cmd) && !NavigationSend(&feedback));
    std::puts("PASS: bridge -> MCU (48 splits, 49 corruptions, gaps, rollover, timeout); MCU -> bridge (0x1D, 0x1E)");
}
