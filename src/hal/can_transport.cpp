// CANFD 传输层抽象接口的默认实现：带时间戳接收与接收缓冲区清空。
#include "hal/can_transport.hpp"

#include "hal/hal_time.hpp"

namespace arm_hal {

// 功能：默认的带时间戳接收：调用 receive() 并以返回时刻作为接收时间戳。
// 输入：frame - 收到的报文；rx_ns - 接收时刻 [ns]；timeout_us - 等待超时 [us]。
// 输出：收到一帧返回 true。
bool ICanFdTransport::receiveTimed(CanFdFrame& frame, uint64_t& rx_ns, uint32_t timeout_us) {
    if (!receive(frame, timeout_us)) {
        return false;
    }
    rx_ns = steadyNowNs();
    return true;
}

// 功能：丢弃接收缓冲区中已经到达的旧帧，避免周期控制读到上一拍的陈旧反馈。
// 输入：无。输出：无。最多丢弃 256 帧，防止传输实现异常时在实时线程里死循环。
void ICanFdTransport::flushReceive() {
    CanFdFrame discarded;
    for (int i = 0; i < 256; ++i) {
        if (!receive(discarded, 0)) {
            return;
        }
    }
}

}  // namespace arm_hal
