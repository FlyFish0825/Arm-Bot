// Linux SocketCAN CANFD 传输实现。
#include "hal/socketcan_transport.hpp"

#include "hal/hal_time.hpp"

#if defined(__linux__)
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include <cstring>
#include <utility>
#endif

namespace arm_hal {

#if defined(__linux__)

namespace {

// 功能：把实际数据字节数换算成 CANFD 数据长度码（DLC）。
// 输入：bytes - 数据字节数（0~64，须为合法长度）。输出：对应 DLC。
uint8_t bytesToDlc(uint8_t bytes) {
    for (uint8_t dlc = 0; dlc < 16; ++dlc) {
        if (kCanFdDlcToBytes[dlc] == bytes) {
            return dlc;
        }
    }
    return 15;  // 非标准长度按最大处理（实际不会发生）。
}

// 功能：微秒级睡眠，用于无数据时的轮询间隔。
// 输入：microseconds - 睡眠时长 [us]。输出：无。
void sleepMicros(long microseconds) {
    timespec request{};
    request.tv_sec = microseconds / 1000000L;
    request.tv_nsec = (microseconds % 1000000L) * 1000L;
    nanosleep(&request, nullptr);
}

}  // namespace

// 功能：绑定接口名；不打开套接字。
// 输入：interface_name - 网络接口名。输出：传输实例。
SocketCanFdTransport::SocketCanFdTransport(std::string interface_name)
    : interface_(std::move(interface_name)) {}

// 功能：析构时关闭套接字。
// 输入：无。输出：无。
SocketCanFdTransport::~SocketCanFdTransport() {
    close();
}

// 功能：打开 SocketCAN 原始套接字并启用 CANFD 帧。
// 输入：无。输出：成功返回 true。
bool SocketCanFdTransport::open() {
    close();
    const int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) {
        return false;
    }
    const unsigned int ifindex = if_nametoindex(interface_.c_str());
    if (ifindex == 0) {
        ::close(fd);
        return false;
    }
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = static_cast<int>(ifindex);
    if (::bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
        ::close(fd);
        return false;
    }
    // 打开 CANFD 帧支持：之后 read/write 统一使用 canfd_frame。
    const int enable_fd = 1;
    if (::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_fd, sizeof(enable_fd)) != 0) {
        ::close(fd);
        return false;
    }
    fd_ = fd;
    return true;
}

// 功能：关闭套接字；重复调用安全。
// 输入：无。输出：无。
void SocketCanFdTransport::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

// 功能：查询套接字是否已打开。
// 输入：无。输出：已打开返回 true。
bool SocketCanFdTransport::isOpen() const {
    return fd_ >= 0;
}

// 功能：发送一帧 CANFD/CAN 标准帧。
// 输入：frame - 待发送帧；timeout_us - 未使用。输出：写入成功返回 true。
bool SocketCanFdTransport::send(const CanFdFrame& frame, uint32_t timeout_us) {
    (void)timeout_us;
    if (fd_ < 0) {
        return false;
    }
    canfd_frame raw{};
    raw.can_id = frame.id & CAN_SFF_MASK;  // 仅标准帧 11 位。
    raw.len = kCanFdDlcToBytes[frame.dlc & 0x0F];
    raw.flags = frame.brs ? CANFD_BRS : 0;
    std::memcpy(raw.data, frame.data, raw.len);
    const ssize_t written = ::write(fd_, &raw, CANFD_MTU);
    return written == CANFD_MTU;
}

// 功能：接收一帧报文，严格在超时预算内返回。
// 输入：timeout_us - 等待超时 [us]。输出：收到一帧返回 true；超时或错误返回 false。
bool SocketCanFdTransport::receive(CanFdFrame& frame, uint32_t timeout_us) {
    if (fd_ < 0) {
        return false;
    }
    const uint64_t deadline = steadyNowNs() + static_cast<uint64_t>(timeout_us) * 1000ULL;
    while (true) {
        pollfd descriptor{};
        descriptor.fd = fd_;
        descriptor.events = POLLIN;
        const int ready = ::poll(&descriptor, 1, 0);  // 先零超时探测，保证 us 级精度。
        if (ready > 0) {
            canfd_frame raw{};
            const ssize_t received = ::read(fd_, &raw, CANFD_MTU);
            if (received == CANFD_MTU) {
                frame.id = raw.can_id & CAN_SFF_MASK;
                frame.dlc = bytesToDlc(raw.len);
                frame.is_fd = true;
                frame.brs = (raw.flags & CANFD_BRS) != 0;
                std::memcpy(frame.data, raw.data, raw.len);
                return true;
            }
            if (received == static_cast<ssize_t>(CAN_MTU)) {
                // 经典 CAN 帧：按 8 字节以内处理。
                const can_frame* classic = reinterpret_cast<const can_frame*>(&raw);
                if (classic->can_dlc > 8) {
                    return false;
                }
                frame.id = classic->can_id & CAN_SFF_MASK;
                frame.dlc = bytesToDlc(classic->can_dlc);
                frame.is_fd = false;
                frame.brs = false;
                std::memcpy(frame.data, classic->data, classic->can_dlc);
                return true;
            }
            return false;  // 读取异常。
        }
        if (ready < 0) {
            return false;
        }
        if (steadyNowNs() >= deadline) {
            return false;
        }
        sleepMicros(100);  // 100 us 轮询间隔：精度足够且不烧满 CPU。
    }
}

#else  // 非 Linux 平台：空实现，便于在 Windows 上做编译检查。

// 功能：非 Linux 平台占位实现。
SocketCanFdTransport::SocketCanFdTransport(std::string interface_name)
    : interface_(std::move(interface_name)) {}

SocketCanFdTransport::~SocketCanFdTransport() = default;

bool SocketCanFdTransport::open() {
    return false;
}

void SocketCanFdTransport::close() {}

bool SocketCanFdTransport::isOpen() const {
    return false;
}

bool SocketCanFdTransport::send(const CanFdFrame& frame, uint32_t timeout_us) {
    (void)frame;
    (void)timeout_us;
    return false;
}

bool SocketCanFdTransport::receive(CanFdFrame& frame, uint32_t timeout_us) {
    (void)frame;
    (void)timeout_us;
    return false;
}

#endif

}  // namespace arm_hal
