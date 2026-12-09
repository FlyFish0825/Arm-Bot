// CANFD 报文结构与传输层抽象接口。
// 传输层只负责“把一帧发出去、把一帧收进来”，不含任何协议语义，
// 因此更换硬件（socketcan、PCAN、厂家 USB-CAN、环回模拟）只需换一个实现类。
// 约定：send/receive 在实时线程内被调用，实现不得分配堆内存、不得阻塞超过给定超时。
#pragma once

#include <cstdint>

namespace arm_hal {

// CANFD 数据长度码（DLC）到实际数据字节数的映射表，下标即 DLC 取值。
inline constexpr uint8_t kCanFdDlcToBytes[16] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

// 单帧 CANFD 报文：标准帧标识符 + 数据长度码 + 最长 64 字节数据域。
struct CanFdFrame {
    uint32_t id = 0;      // 11 位标准帧标识符（0x000~0x7FF），本协议不使用扩展帧。
    uint8_t dlc = 0;      // 数据长度码，取值 0~15，实际字节数见 kCanFdDlcToBytes。
    bool is_fd = true;    // true：按 CANFD 帧发送；false：按经典 CAN 帧发送（最多 8 字节）。
    bool brs = true;      // 数据域是否切换到高速波特率（CANFD 的 BRS 位）。
    uint8_t data[64] = {};  // 数据域，未使用的字节保持为 0。
};

// CANFD 传输层抽象接口：一次 send 对应一帧发送，一次 receive 对应一帧接收。
// 实现类需保证在超时时间内返回，绝不允许无限阻塞实时线程。
class ICanFdTransport {
public:
    virtual ~ICanFdTransport() = default;

    // 功能：建立与 CANFD 硬件的通信链路（打开设备、设置波特率）。
    // 输入：无。
    // 输出：成功返回 true；设备不可用或参数不支持时返回 false。
    virtual bool open() = 0;

    // 功能：关闭通信链路并释放硬件句柄；重复调用应当安全。
    // 输入：无。输出：无。
    virtual void close() = 0;

    // 功能：查询链路当前是否已打开。
    // 输入：无。输出：已打开返回 true。
    virtual bool isOpen() const = 0;

    // 功能：发送一帧报文。
    // 输入：frame - 待发送报文；timeout_us - 发送超时 [us]。
    // 输出：成功写入返回 true；超时或链路错误返回 false。
    virtual bool send(const CanFdFrame& frame, uint32_t timeout_us) = 0;

    // 功能：接收一帧报文，仅返回已经到达的完整帧。
    // 输入：timeout_us - 等待超时 [us]，0 表示立即返回。
    // 输出：成功取到一帧时返回 true 并写入 frame；超时或链路错误返回 false。
    virtual bool receive(CanFdFrame& frame, uint32_t timeout_us) = 0;

    // 功能：丢弃接收缓冲区中已经到达的旧帧，避免周期控制读到上一拍的陈旧反馈。
    // 输入：无。输出：无。默认实现用零超时反复读取，最多丢弃 256 帧以防实现异常时死循环。
    virtual void flushReceive();
};

}  // namespace arm_hal
