// Linux SocketCAN CANFD 传输实现：把 AF_CAN 原始套接字封装成 ICanFdTransport。
// 仅 Linux 有效；其他平台编译为空实现（open 返回 false），便于在 Windows 上做编译检查。
// 实时性约定：send 直接写套接字；receive 以 100 us 粒度轮询，严格在超时预算内返回。
#pragma once

#include "hal/can_transport.hpp"

#include <string>

namespace arm_hal {

// SocketCAN CANFD 传输：一个实例对应一个网络接口（can0 / can1）。
class SocketCanFdTransport final : public ICanFdTransport {
public:
    // 功能：绑定接口名；不打开套接字。
    // 输入：interface_name - 网络接口名（如 "can0"）。输出：传输实例。
    explicit SocketCanFdTransport(std::string interface_name);

    // 功能：析构时关闭套接字。
    // 输入：无。输出：无。
    ~SocketCanFdTransport() override;

    // 功能：打开 SocketCAN 原始套接字并启用 CANFD 帧。
    // 输入：无。输出：成功返回 true。
    bool open() override;

    // 功能：关闭套接字；重复调用安全。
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
    // 输入：timeout_us - 等待超时 [us]。
    // 输出：收到一帧返回 true；超时或错误返回 false。
    bool receive(CanFdFrame& frame, uint32_t timeout_us) override;

    // 功能：查询绑定的接口名。
    // 输入：无。输出：接口名。
    const std::string& interfaceName() const { return interface_; }

private:
    std::string interface_;  // 网络接口名。
    int fd_ = -1;            // 套接字描述符；-1 表示未打开。
};

}  // namespace arm_hal
