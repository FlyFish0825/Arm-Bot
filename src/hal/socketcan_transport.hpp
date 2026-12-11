// Linux SocketCAN CANFD 传输实现：把 AF_CAN 原始套接字封装成 ICanFdTransport。
// 仅 Linux 有效；其他平台编译为空实现（open 返回 false），便于在 Windows 上做编译检查。
// 实时性约定：send 直接写套接字；receive 以 100 us 粒度轮询，严格在超时预算内返回。
#pragma once

#include "hal/can_transport.hpp"

#include <atomic>
#include <cstdint>
#include <string>
#include <thread>

namespace arm_hal {

// SocketCAN CANFD 传输：一个实例对应一个网络接口（can0 / can1）。
// 异步接收模式：内部线程持续收帧并写入带时间戳的环形缓存，实时线程按拍取用；
// 未启动异步模式时，receive() 仍以 100 us 粒度轮询套接字。
class SocketCanFdTransport final : public ICanFdTransport {
public:
    // 功能：绑定接口名；不打开套接字。
    // 输入：interface_name - 网络接口名（如 "can0"）。输出：传输实例。
    explicit SocketCanFdTransport(std::string interface_name);

    // 功能：析构时停止接收线程并关闭套接字。
    // 输入：无。输出：无。
    ~SocketCanFdTransport() override;

    // 功能：打开 SocketCAN 原始套接字并启用 CANFD 帧。
    // 输入：无。输出：成功返回 true。
    bool open() override;

    // 功能：停止接收线程并关闭套接字；重复调用安全。
    // 输入：无。输出：无。
    void close() override;

    // 功能：查询套接字是否已打开。
    // 输入：无。输出：已打开返回 true。
    bool isOpen() const override;

    // 功能：发送一帧 CANFD/CAN 报文（标准帧）。
    // 输入：frame - 待发送帧；timeout_us - 未使用（原始套接字写入不阻塞）。
    // 输出：写入成功返回 true。
    bool send(const CanFdFrame& frame, uint32_t timeout_us) override;

    // 功能：接收一帧报文，严格在 timeout_us 内返回。
    // 输入：timeout_us - 等待超时 [us]。异步模式从缓存取帧，同步模式轮询套接字。
    // 输出：收到一帧返回 true；超时或错误返回 false。
    bool receive(CanFdFrame& frame, uint32_t timeout_us) override;

    // 功能：接收一帧报文并返回接收时刻（异步模式为收帧线程时间戳）。
    // 输入：timeout_us - 等待超时 [us]。
    // 输出：收到一帧返回 true 并写入 frame 与 rx_ns；否则 false。
    bool receiveTimed(CanFdFrame& frame, uint64_t& rx_ns, uint32_t timeout_us) override;

    // 功能：启动异步接收线程。
    // 输入：无。输出：套接字已打开时返回 true。
    bool startAsyncReceiver() override;

    // 功能：停止异步接收线程；未启动时调用安全。
    // 输入：无。输出：无。
    void stopAsyncReceiver() override;

    // 功能：查询绑定的接口名。
    // 输入：无。输出：接口名。
    const std::string& interfaceName() const { return interface_; }

    // 功能：查询异步接收累计丢帧数（缓存满时丢弃最新帧）。
    // 输入：无。输出：丢帧计数。
    uint64_t droppedFrames() const override {
        return rx_dropped_.load(std::memory_order_acquire);
    }

    // 功能：设置收帧线程绑定的 CPU 核。
    // 输入：cpu - 核编号；<0 表示不绑定。
    void setRxCpuAffinity(int cpu) { rx_cpu_.store(cpu, std::memory_order_relaxed); }

private:
    // 缓存条目：一帧报文与收帧时刻。
    struct RxEntry {
        CanFdFrame frame;  // 报文内容。
        uint64_t rx_ns;    // 接收时刻 [ns]，单调时钟。
    };
    static constexpr size_t kRxCapacity = 4096;  // 环形缓存容量（2 的幂）。

    // 功能：收帧线程主体：poll 套接字并写入环形缓存。
    void rxLoop();

    // 功能：从套接字直接读取一帧并打时间戳。
    // 输入：frame - 输出报文；rx_ns - 输出接收时刻。
    // 输出：读到完整帧返回 true。
    bool readSocket(CanFdFrame& frame, uint64_t& rx_ns);

    // 功能：写入环形缓存（写者：收帧线程）；满时丢最新帧并计数。
    bool pushRx(const CanFdFrame& frame, uint64_t rx_ns);

    // 功能：从环形缓存取一帧（读者：实时线程或其他同步调用）。
    bool popRx(CanFdFrame& frame, uint64_t& rx_ns);

    std::string interface_;  // 网络接口名。
    int fd_ = -1;            // 套接字描述符；-1 表示未打开。

    RxEntry rx_ring_[kRxCapacity]{};          // 环形缓存。
    std::atomic<uint32_t> rx_head_{0};        // 写者位置（单调递增）。
    std::atomic<uint32_t> rx_tail_{0};        // 读者位置（单调递增）。
    std::atomic<bool> rx_running_{false};     // 收帧线程运行标志。
    std::atomic<uint64_t> rx_dropped_{0};     // 缓存满丢帧计数。
    std::atomic<int> rx_cpu_{-1};             // 收帧线程绑定核；<0 表示不绑定。
    std::thread rx_thread_;                   // 收帧线程。
};

}  // namespace arm_hal
