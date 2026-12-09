// HAL 统一类型的非模板辅助实现：驱动返回码的文本化。
#include "hal/hal_types.hpp"

namespace arm_hal {

// 功能：把驱动返回码转成可读文本，便于日志与故障定位。
// 输入：status - 驱动返回码。
// 输出：静态字符串指针，生命周期为整个程序，无需调用方释放。
const char* toString(DriverStatus status) {
    switch (status) {
        case DriverStatus::Ok: return "Ok";
        case DriverStatus::Timeout: return "Timeout";
        case DriverStatus::TransportError: return "TransportError";
        case DriverStatus::ProtocolError: return "ProtocolError";
        case DriverStatus::Rejected: return "Rejected";
        case DriverStatus::Unsupported: return "Unsupported";
        case DriverStatus::NotInitialized: return "NotInitialized";
    }
    return "Unknown";
}

}  // namespace arm_hal
