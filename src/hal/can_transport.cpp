// CANFD 传输层抽象接口的默认实现：接收缓冲区清空。
#include "hal/can_transport.hpp"

namespace arm_hal {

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
