/** @file serial.h
 * @brief 仅供离线互通。给 restar 的串口接口接入内存 USB 主机，无系统串口调用。
 */
#pragma once
#include "usb_peer.h"
#include <atomic>
#include <cstring>
#include <stdexcept>
#include <string>

#define MI_MEMORY_SERIAL 1
namespace serial {
struct Timeout {
    static Timeout simpleTimeout(unsigned) { return {}; }
};

// 只有 Gimbal 自己的读线程和 send 调用这里，其 serial_mutex_ 串行保护 C 端夹具。
class Serial {
public:
    inline static std::atomic<bool> enable{false}, tracked{false};
    inline static bool passive = false;
    inline static std::atomic<unsigned> neutral{0}, commands{0};
    void setTimeout(Timeout) {}
    void setPort(const std::string &name) { named = !name.empty(); }
    void setBaudrate(uint32_t rate) { baud = rate; }
    uint32_t getBaudrate() const { return baud; }
    bool isOpen() const { return open_; }
    void open() {
        if (!named || baud != 921600) throw std::logic_error("check CDC configuration");
        open_ = true; // 只改变标志；配置文件里的设备名不会传给任何系统 API。
        if (passive) PeerDtr(1);
    }
    void close() { open_ = false; }
    size_t read(uint8_t *out, size_t n) {
        if (!open_) return 0;
        if (!left) {
            PeerGimbal(enable.load());
            PeerAdvance(1);
            left = PeerStatus(packet);
        }
        if (n > left) return 0;
        std::memcpy(out, packet + sizeof packet - left, n);
        left -= n;
        return n;
    }
    size_t write(const uint8_t *in, size_t n) {
        if (!open_ || n!=29 || in[0]!='S' || in[1]!='P' || in[2]>1)
            throw std::logic_error("only SP 0/1 accepted by fixture");
        if (in[2]) ++commands; else ++neutral;
        PeerSend(in, n);
        PeerAdvance(2);
        tracked.store(PeerTracking()!=0);
        return n;
    }
private:
    bool named = false, open_ = false;
    uint32_t baud = 0;
    size_t left = 0;
    uint8_t packet[43]{};
};
} // namespace serial
