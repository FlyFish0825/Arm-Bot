// TG9801 触觉夹爪 Modbus RTU 主站实现（仅 Linux）。
// 所属模块：板端 ABCP 服务的夹爪控制部分；串口 /dev/ttyS4（RS485-1），115200 8N1。
// 帧格式：标准 Modbus RTU，CRC16（反射多项式 0xA001），寄存器地址与数据大端。
// 线程：start() 创建独立线程，10 Hz 全量轮询；设备离线时 1 Hz 轻量探测并自动重开串口。
// 非 Linux 平台编译为空实现，便于在开发机上做语法检查。
#include "gripper_modbus.hpp"

#if defined(__linux__)

#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>

namespace {

constexpr uint8_t kSlave = 1;              // 左夹爪 Modbus 从站地址。
constexpr uint16_t kRegPosition = 0x0008;  // 位置反馈原始值 [0,1000]。
constexpr uint16_t kRegStart = 0x000E;     // 启动位（写 1 表示开始接受运动）。
constexpr uint16_t kRegSpeed = 0x000F;     // 速度原始值 [200,1500]。
constexpr uint16_t kRegTarget = 0x0010;    // 设备内目标位置原始值 [0,1000]。
constexpr uint16_t kRegForce = 0x0012;     // 夹持力 [%]（20..100）。
constexpr uint16_t kRegMode = 0x0023;      // 模式/状态字。
constexpr uint16_t kRegError = 0x002F;     // 设备错误码。

constexpr int kPollPeriodMs = 50;        // 在线轮询周期 [ms]：20 Hz 位置与指令重发。
constexpr int kFullBlockEvery = 2;       // 每 2 拍（约 100 ms）读一次参数块/模式。
constexpr int kOfflineRetryMs = 1000;    // 离线探测周期 [ms]。
constexpr int kResponseTimeoutMs = 200;  // 单帧应答超时 [ms]。
constexpr int kReopenDelayMs = 2000;     // 串口打开失败后的重试间隔 [ms]。
constexpr int kFrameGapMs = 5;           // 相邻 Modbus 事务的最小间隔 [ms]。
constexpr int kWriteTimeoutMs = 200;     // 请求写入超时 [ms]。
constexpr int kMaxFailedPolls = 3;       // 连续失败次数达到后判定离线。
constexpr uint64_t kFreshNs = 500ull * 1000ull * 1000ull;  // 在线判定窗口 [ns]。

// 功能：计算 Modbus RTU 的 CRC16。参数：data/len - 待校验字节。
// 输出：多项式 0xA001 的反射 CRC，发送时低字节在前。
uint16_t crc16(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 1u) ? static_cast<uint16_t>((crc >> 1) ^ 0xA001u)
                             : static_cast<uint16_t>(crc >> 1);
        }
    }
    return crc;
}

// 功能：读取当前单调时钟 [ns]，用于在线判定与状态年龄。
uint64_t steadyNowNs() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}

// 功能：以毫秒超时等待 fd 就绪。返回 >0 就绪，0 超时，<0 错误或中断。
int waitFd(int fd, short events, int timeout_ms) {
    pollfd descriptor{};
    descriptor.fd = fd;
    descriptor.events = events;
    return ::poll(&descriptor, 1, timeout_ms);
}

// 功能：把 len 字节全部写入串口，EAGAIN/EINTR 时重试，超时返回 false。
bool writeAll(int fd, const uint8_t* data, size_t len) {
    size_t sent = 0;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(kWriteTimeoutMs);
    while (sent < len) {
        const auto remain = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now()).count();
        if (remain <= 0 || waitFd(fd, POLLOUT, static_cast<int>(remain)) <= 0) {
            return false;
        }
        const ssize_t n = ::write(fd, data + sent, len - sent);
        if (n > 0) {
            sent += static_cast<size_t>(n);
        } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            return false;
        }
    }
    return true;
}

// 功能：在 timeout_ms 内读满 len 字节；超时、对端关闭或出错返回 false。
bool readExact(int fd, uint8_t* out, size_t len, int timeout_ms) {
    size_t got = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (got < len) {
        const auto remain = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now()).count();
        if (remain <= 0 || waitFd(fd, POLLIN, static_cast<int>(remain)) <= 0) {
            return false;
        }
        const ssize_t n = ::read(fd, out + got, len - got);
        if (n > 0) {
            got += static_cast<size_t>(n);
        } else if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
            return false;
        }
    }
    return true;
}

}  // namespace

Tg9801Gripper::Tg9801Gripper(std::string device, int cpu_affinity)
    : device_(std::move(device)), cpu_affinity_(cpu_affinity) {}

Tg9801Gripper::~Tg9801Gripper() {
    stop();
}

bool Tg9801Gripper::start() {
    if (thread_.joinable()) {
        return false;
    }
    stop_.store(false);
    thread_ = std::thread(&Tg9801Gripper::run, this);
    return thread_.joinable();
}

void Tg9801Gripper::stop() {
    stop_.store(true);
    if (thread_.joinable()) {
        thread_.join();
    }
    closePort();
}

bool Tg9801Gripper::submit(const Command& command) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!thread_.joinable()) {
        return false;
    }
    command_ = command;
    ++command_seq_;
    return true;
}

Tg9801Gripper::State Tg9801Gripper::snapshot(uint64_t now_ns) const {
    State state;
    uint64_t last_ok = 0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        state = state_;
        last_ok = last_ok_ns_;
    }
    if (last_ok == 0 || now_ns < last_ok) {
        state.age_ns = std::numeric_limits<uint64_t>::max();
        state.present = false;
    } else {
        state.age_ns = now_ns - last_ok;
        state.present = state.age_ns < kFreshNs;
    }
    if (!state.present) {
        state.moving = false;
    }
    return state;
}

bool Tg9801Gripper::available() const {
    return snapshot(steadyNowNs()).present;
}

bool Tg9801Gripper::openPort() {
    const int fd = ::open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }
    termios settings{};
    if (::tcgetattr(fd, &settings) != 0) {
        ::close(fd);
        return false;
    }
    ::cfmakeraw(&settings);
    settings.c_cflag |= CLOCAL | CREAD;  // 忽略调制解调器线，保持接收使能。
    settings.c_cflag &= ~CRTSCTS;        // 关闭硬件流控（RS-485 半双工不需要）。
    settings.c_cc[VMIN] = 0;
    settings.c_cc[VTIME] = 0;
    ::cfsetispeed(&settings, B115200);
    ::cfsetospeed(&settings, B115200);
    if (::tcsetattr(fd, TCSANOW, &settings) != 0) {
        ::close(fd);
        return false;
    }
    ::tcflush(fd, TCIOFLUSH);
    fd_ = fd;
    return true;
}

void Tg9801Gripper::closePort() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

bool Tg9801Gripper::transact(const uint8_t* request, size_t request_len, uint8_t* response,
                             size_t response_len) {
    if (fd_ < 0) {
        return false;
    }
    ::tcflush(fd_, TCIFLUSH);  // 丢弃上一帧遗留的迟到字节。
    if (!writeAll(fd_, request, request_len) ||
        !readExact(fd_, response, response_len, kResponseTimeoutMs)) {
        return false;
    }
    const uint16_t expected_crc =
        static_cast<uint16_t>(response[response_len - 2] | (response[response_len - 1] << 8));
    if (crc16(response, response_len - 2) != expected_crc || response[0] != kSlave ||
        (response[1] & 0x80u) != 0) {
        return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(kFrameGapMs));
    return true;
}

bool Tg9801Gripper::readRegisters(uint16_t address, uint16_t count, uint16_t* values) {
    if (count == 0 || count > 8) {
        return false;
    }
    uint8_t request[8];
    request[0] = kSlave;
    request[1] = 0x03;
    request[2] = static_cast<uint8_t>(address >> 8);
    request[3] = static_cast<uint8_t>(address);
    request[4] = static_cast<uint8_t>(count >> 8);
    request[5] = static_cast<uint8_t>(count);
    const uint16_t crc = crc16(request, 6);
    request[6] = static_cast<uint8_t>(crc);
    request[7] = static_cast<uint8_t>(crc >> 8);
    uint8_t response[5 + 2 * 8];
    const size_t response_len = 5 + 2 * static_cast<size_t>(count);
    if (!transact(request, sizeof(request), response, response_len) ||
        response[1] != 0x03 || response[2] != count * 2) {
        return false;
    }
    for (uint16_t i = 0; i < count; ++i) {
        values[i] = static_cast<uint16_t>((response[3 + i * 2] << 8) | response[4 + i * 2]);
    }
    return true;
}

bool Tg9801Gripper::writeRegister(uint16_t address, uint16_t value) {
    uint8_t request[8];
    request[0] = kSlave;
    request[1] = 0x06;
    request[2] = static_cast<uint8_t>(address >> 8);
    request[3] = static_cast<uint8_t>(address);
    request[4] = static_cast<uint8_t>(value >> 8);
    request[5] = static_cast<uint8_t>(value);
    const uint16_t crc = crc16(request, 6);
    request[6] = static_cast<uint8_t>(crc);
    request[7] = static_cast<uint8_t>(crc >> 8);
    uint8_t response[8];
    if (!transact(request, sizeof(request), response, sizeof(response))) {
        return false;
    }
    return response[1] == 0x06 && std::memcmp(response + 2, request + 2, 4) == 0;
}

bool Tg9801Gripper::writeRegisters(uint16_t address, uint16_t count, const uint16_t* values) {
    if (count == 0 || count > 8) {
        return false;
    }
    uint8_t request[9 + 2 * 8];
    request[0] = kSlave;
    request[1] = 0x10;
    request[2] = static_cast<uint8_t>(address >> 8);
    request[3] = static_cast<uint8_t>(address);
    request[4] = static_cast<uint8_t>(count >> 8);
    request[5] = static_cast<uint8_t>(count);
    request[6] = static_cast<uint8_t>(count * 2);
    for (uint16_t i = 0; i < count; ++i) {
        request[7 + i * 2] = static_cast<uint8_t>(values[i] >> 8);
        request[8 + i * 2] = static_cast<uint8_t>(values[i]);
    }
    const size_t request_len = 9 + 2 * static_cast<size_t>(count);
    const uint16_t crc = crc16(request, request_len - 2);
    request[request_len - 2] = static_cast<uint8_t>(crc);
    request[request_len - 1] = static_cast<uint8_t>(crc >> 8);
    uint8_t response[8];
    if (!transact(request, request_len, response, sizeof(response))) {
        return false;
    }
    return response[1] == 0x10 && std::memcmp(response + 2, request + 2, 4) == 0;
}

bool Tg9801Gripper::applyCommand(const Command& command) {
    // 注意：不写 0x000E 启动位——右爪实机验证表明写 1 会触发设备初始化/回零运动，
    // 正常位置控制只需写力度与速度/位置块。
    // 夹持力：0 表示沿用设备上次值；有效范围 [20,100]%。
    if (command.force >= 20.0) {
        const long force_raw = std::lround(std::min(command.force, 100.0));
        if (!writeRegister(kRegForce, static_cast<uint16_t>(force_raw))) {
            return false;
        }
    }
    // 速度原始值：速度 1..100% 线性映射到 [200,1500]。
    const double speed = std::clamp(command.speed, 1.0, 100.0);
    const long speed_raw = std::lround((speed - 1.0) * 1300.0 / 99.0 + 200.0);
    // 位置原始值：开度 0..100% 反向映射到 [1000,0]（0=全开，1000=全闭）。
    const double position = std::clamp(command.position, 0.0, 100.0);
    const long position_raw = std::lround((100.0 - position) * 10.0);
    const uint16_t values[2] = {
        static_cast<uint16_t>(std::clamp(speed_raw, 200l, 1500l)),
        static_cast<uint16_t>(std::clamp(position_raw, 0l, 1000l)),
    };
    return writeRegisters(kRegSpeed, 2, values);
}

void Tg9801Gripper::sleepInterruptible(int timeout_ms) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (!stop_.load() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
}

void Tg9801Gripper::run() {
    // 非实时线程：绑定到上位机通信所在核，避免干扰 CAN 实时控制。
    if (cpu_affinity_ >= 0) {
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(cpu_affinity_, &set);
        pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
    }
    uint32_t cycle = 0;  // 轮询拍计数，用于降低参数块读取频率（每 2 拍一次）。
    while (!stop_.load()) {
        if (fd_ < 0 && !openPort()) {
            sleepInterruptible(kReopenDelayMs);
            continue;
        }

        const bool was_online = online_;
        const bool full = was_online && (cycle % kFullBlockEvery == 0);
        uint16_t position_raw = 0;
        uint16_t block[5] = {};
        uint16_t mode = 0;
        uint16_t error = 0;
        bool ok = readRegisters(kRegPosition, 1, &position_raw);
        if (ok && full) {
            ok = readRegisters(kRegStart, 5, block) && readRegisters(kRegMode, 1, &mode) &&
                 readRegisters(kRegError, 1, &error);
        }

        // 应用最新指令：只在至少读到位置反馈后下发；失败不确认，下一周期重试。
        bool applied_now = false;
        double applied_position = 0.0;
        if (ok) {
            Command command;
            uint64_t seq = 0;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                command = command_;
                seq = command_seq_;
            }
            if (seq != 0 && seq != applied_seq_) {
                if (applyCommand(command)) {
                    {
                        std::lock_guard<std::mutex> lock(mutex_);
                        applied_seq_ = seq;
                    }
                    applied_now = true;
                    applied_position = std::clamp(command.position, 0.0, 100.0);
                    active_command_ = command;
                    has_active_command_ = true;
                } else {
                    ok = false;
                }
            }
            // 周期性重发当前目标：设备约 2.5 s 无指令会自行缓慢闭合。
            if (ok && !applied_now && has_active_command_) {
                if (!applyCommand(active_command_)) {
                    ok = false;
                }
            }
        }

        if (ok) {
            const uint64_t now = steadyNowNs();
            {
                std::lock_guard<std::mutex> lock(mutex_);
                state_.position = std::clamp((1000.0 - position_raw) / 10.0, 0.0, 100.0);
                if (full) {
                    state_.force = static_cast<double>(block[4]);
                    // 0x002F 为「位置启动反馈」（正常值 1），不是错误码；错误位待厂商寄存器表确认。
                    state_.error = 0;
                    (void)mode;
                    (void)error;
                } else if (!was_online) {
                    // 刚恢复通信：参数块尚未读到，先以当前位置作为显示目标。
                    state_.target = state_.position;
                }
                if (applied_now) {
                    // 目标以最近下发值为准（0x0010 回读不是实时目标）。
                    state_.target = applied_position;
                }
                state_.moving = std::abs(state_.target - state_.position) > 1.0;  // 设备到位死区约 ±1%。
                last_ok_ns_ = now;
            }
            online_ = true;
            failures_ = 0;
            ++cycle;
            sleepInterruptible(kPollPeriodMs);
        } else {
            if (++failures_ >= kMaxFailedPolls) {
                online_ = false;
            }
            cycle = 0;
            sleepInterruptible(online_ ? kPollPeriodMs : kOfflineRetryMs);
        }
    }
}

#else  // 非 Linux：空实现，保证开发机可编译检查。

Tg9801Gripper::Tg9801Gripper(std::string device, int cpu_affinity)
    : device_(std::move(device)), cpu_affinity_(cpu_affinity) {}
Tg9801Gripper::~Tg9801Gripper() = default;
bool Tg9801Gripper::start() { return false; }
void Tg9801Gripper::stop() {}
bool Tg9801Gripper::submit(const Command&) { return false; }
Tg9801Gripper::State Tg9801Gripper::snapshot(uint64_t) const { return State{}; }
bool Tg9801Gripper::available() const { return false; }
void Tg9801Gripper::run() {}
bool Tg9801Gripper::openPort() { return false; }
void Tg9801Gripper::closePort() {}
bool Tg9801Gripper::transact(const uint8_t*, size_t, uint8_t*, size_t) { return false; }
bool Tg9801Gripper::readRegisters(uint16_t, uint16_t, uint16_t*) { return false; }
bool Tg9801Gripper::writeRegister(uint16_t, uint16_t) { return false; }
bool Tg9801Gripper::writeRegisters(uint16_t, uint16_t, const uint16_t*) { return false; }
bool Tg9801Gripper::applyCommand(const Command&) { return false; }
void Tg9801Gripper::sleepInterruptible(int) {}

#endif  // __linux__
