// Linux SocketCAN CANFD 传输实现。
// 异步接收模式：内部线程持续收帧并写入带时间戳的环形缓存，控制拍按拍取用；
// 未启动异步模式时，receive() 仍以 100 us 粒度轮询套接字，兼容原有同步问答路径。
#include "hal/socketcan_transport.hpp"

#include "hal/hal_time.hpp"

#if defined(__linux__)
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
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

// 功能：析构时停止接收线程并关闭套接字。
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

// 功能：停止接收线程并关闭套接字；重复调用安全。
// 输入：无。输出：无。
void SocketCanFdTransport::close() {
    stopAsyncReceiver();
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

// 功能：从套接字直接读取一帧并打接收时间戳。
// 输入：frame - 输出报文；rx_ns - 输出接收时刻 [ns]。
// 输出：读到完整帧返回 true。
bool SocketCanFdTransport::readSocket(CanFdFrame& frame, uint64_t& rx_ns) {
    canfd_frame raw{};
    const ssize_t received = ::read(fd_, &raw, CANFD_MTU);
    if (received == CANFD_MTU) {
        frame.id = raw.can_id & CAN_SFF_MASK;
        frame.dlc = bytesToDlc(raw.len);
        frame.is_fd = true;
        frame.brs = (raw.flags & CANFD_BRS) != 0;
        std::memcpy(frame.data, raw.data, raw.len);
        rx_ns = steadyNowNs();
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
        rx_ns = steadyNowNs();
        return true;
    }
    return false;  // 读取异常。
}

// 功能：写入环形缓存（写者：收帧线程）；缓存满时丢最新帧并计数。
bool SocketCanFdTransport::pushRx(const CanFdFrame& frame, uint64_t rx_ns) {
    const uint32_t head = rx_head_.load(std::memory_order_relaxed);
    const uint32_t tail = rx_tail_.load(std::memory_order_acquire);
    if (head - tail >= kRxCapacity) {
        rx_dropped_.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    rx_ring_[head & (kRxCapacity - 1)] = RxEntry{frame, rx_ns};
    rx_head_.store(head + 1, std::memory_order_release);
    return true;
}

// 功能：从环形缓存取一帧（读者：实时线程或其他同步调用）。
bool SocketCanFdTransport::popRx(CanFdFrame& frame, uint64_t& rx_ns) {
    const uint32_t tail = rx_tail_.load(std::memory_order_relaxed);
    const uint32_t head = rx_head_.load(std::memory_order_acquire);
    if (tail == head) {
        return false;
    }
    const RxEntry& entry = rx_ring_[tail & (kRxCapacity - 1)];
    frame = entry.frame;
    rx_ns = entry.rx_ns;
    rx_tail_.store(tail + 1, std::memory_order_release);
    return true;
}

// 功能：收帧线程主体：poll 套接字并写入环形缓存。
void SocketCanFdTransport::rxLoop() {
    // 收帧线程设为低于控制线程（40）的实时优先级：控制拍可随时打断收帧，
    // 收帧在控制线程睡眠/等待期间运行，避免高频收帧拖长控制拍。
    sched_param param{};
    param.sched_priority = 39;
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
    const int cpu = rx_cpu_.load(std::memory_order_relaxed);
    if (cpu >= 0) {
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(cpu, &set);
        pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
    }

    while (rx_running_.load(std::memory_order_acquire)) {
        pollfd descriptor{};
        descriptor.fd = fd_;
        descriptor.events = POLLIN;
        if (::poll(&descriptor, 1, 50) <= 0) {
            continue;
        }
        CanFdFrame frame;
        uint64_t rx_ns = 0;
        if (readSocket(frame, rx_ns)) {
            pushRx(frame, rx_ns);
        }
    }
}

// 功能：启动异步接收线程。
// 输入：无。输出：套接字已打开时返回 true。
bool SocketCanFdTransport::startAsyncReceiver() {
    if (rx_running_.load(std::memory_order_acquire)) {
        return true;
    }
    if (fd_ < 0) {
        return false;
    }
    rx_head_.store(0, std::memory_order_relaxed);
    rx_tail_.store(0, std::memory_order_relaxed);
    rx_dropped_.store(0, std::memory_order_relaxed);
    rx_running_.store(true, std::memory_order_release);
    rx_thread_ = std::thread(&SocketCanFdTransport::rxLoop, this);
    return true;
}

// 功能：停止异步接收线程；未启动时调用安全。
void SocketCanFdTransport::stopAsyncReceiver() {
    rx_running_.store(false, std::memory_order_release);
    if (rx_thread_.joinable()) {
        rx_thread_.join();
    }
}

// 功能：接收一帧报文（兼容接口），异步模式下等价于从缓存取帧。
bool SocketCanFdTransport::receive(CanFdFrame& frame, uint32_t timeout_us) {
    uint64_t rx_ns = 0;
    return receiveTimed(frame, rx_ns, timeout_us);
}

// 功能：接收一帧报文并返回接收时刻。
// 输入：timeout_us - 等待超时 [us]。
// 输出：收到一帧返回 true 并写入 frame 与 rx_ns；否则 false。
bool SocketCanFdTransport::receiveTimed(CanFdFrame& frame, uint64_t& rx_ns,
                                        uint32_t timeout_us) {
    if (fd_ < 0) {
        return false;
    }
    const uint64_t deadline = steadyNowNs() + static_cast<uint64_t>(timeout_us) * 1000ULL;

    if (rx_running_.load(std::memory_order_acquire)) {
        // 异步模式：从收帧线程写入的缓存取帧。
        while (true) {
            if (popRx(frame, rx_ns)) {
                return true;
            }
            if (steadyNowNs() >= deadline) {
                return false;
            }
            sleepMicros(100);
        }
    }

    // 同步模式：直接轮询套接字，100 us 粒度保证精度。
    while (true) {
        pollfd descriptor{};
        descriptor.fd = fd_;
        descriptor.events = POLLIN;
        const int ready = ::poll(&descriptor, 1, 0);
        if (ready > 0) {
            return readSocket(frame, rx_ns);
        }
        if (ready < 0) {
            return false;
        }
        if (steadyNowNs() >= deadline) {
            return false;
        }
        sleepMicros(100);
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

bool SocketCanFdTransport::receiveTimed(CanFdFrame& frame, uint64_t& rx_ns,
                                        uint32_t timeout_us) {
    (void)frame;
    (void)rx_ns;
    (void)timeout_us;
    return false;
}

bool SocketCanFdTransport::startAsyncReceiver() {
    return false;
}

void SocketCanFdTransport::stopAsyncReceiver() {}

void SocketCanFdTransport::rxLoop() {}

bool SocketCanFdTransport::readSocket(CanFdFrame& frame, uint64_t& rx_ns) {
    (void)frame;
    (void)rx_ns;
    return false;
}

bool SocketCanFdTransport::pushRx(const CanFdFrame& frame, uint64_t rx_ns) {
    (void)frame;
    (void)rx_ns;
    return false;
}

bool SocketCanFdTransport::popRx(CanFdFrame& frame, uint64_t& rx_ns) {
    (void)frame;
    (void)rx_ns;
    return false;
}

#endif

}  // namespace arm_hal
