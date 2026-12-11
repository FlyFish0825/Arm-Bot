// 硬件抽象层（HAL）统一数据类型：关节状态、关节指令、控制模式与驱动返回码。
// 上层实时控制算法只依赖本文件的数据结构，不感知驱动器品牌与通信总线。
// 全部采用 SI 单位：位置 [rad]、速度 [rad/s]、力矩 [N·m]、温度 [℃]、电压 [V]；
// 关节位置与速度均指关节输出端（减速器之后），与驱动器反馈对象一致。
#pragma once

#include <cstdint>

namespace arm_hal {

// 关节控制模式枚举：HAL 层按此字段决定向驱动器下发哪一类伺服指令。
// 驱动器内部已具备电流环/速度环/位置环，HAL 只负责把目标值送进对应闭环。
enum class ControlMode : uint8_t {
    Idle = 0,      // 不下发运动指令，只读取状态；驱动器保持当前位置或处于去使能。
    Position = 1,  // 位置伺服：驱动器位置环跟踪目标位置 [rad]。
    Velocity = 2,  // 速度伺服：驱动器速度环跟踪目标速度 [rad/s]。
    Torque = 3     // 力矩伺服：驱动器电流环按目标力矩 [N·m] 输出电流。
};

// 驱动器接口调用结果枚举：所有接口统一返回它，避免用布尔值掩盖失败原因。
enum class DriverStatus : uint8_t {
    Ok = 0,          // 调用成功。
    Timeout,         // 在约定时间内没有收到应答帧。
    TransportError,  // 通信链路本身发送或接收失败（断线、总线错误等）。
    ProtocolError,   // 收到应答但内容不符合协议（ID 不符、长度错误、CMD_ERR）。
    Rejected,        // 驱动器拒绝执行（写失败、处于急停锁定、模式不匹配等）。
    Unsupported,     // 驱动器不支持该功能（例如没有配置力矩常数时的力矩指令）。
    NotInitialized   // 尚未成功初始化。
};

// 功能：把驱动返回码转成可读文本，便于日志与故障定位。
// 输入：status - 驱动返回码。
// 输出：静态字符串指针，生命周期为整个程序，无需调用方释放。
const char* toString(DriverStatus status);

// 单个关节的瞬时状态快照：由 HAL 统一填充，上层控制算法只读消费。
// 时间戳统一取自单调时钟（steady clock），用于数据新鲜度判断与多关节时间对齐。
struct JointState {
    double position = 0.0;         // 关节输出端实测位置 [rad]。
    double velocity = 0.0;         // 关节输出端实测角速度 [rad/s]。
    double torque = 0.0;           // 由驱动电流折算的关节输出端力矩 [N·m]（无力矩常数时恒为 0）。
    double temperature = 0.0;      // 驱动器系统温度 [℃]。
    double voltage = 0.0;          // 驱动器系统电压 [V]。
    bool enabled = false;          // 驱动器当前是否处于使能状态。
    bool fault = false;            // 是否存在故障（fault_code 非 0）。
    bool valid = false;            // 本拍数据是否有效：通信成功且解析成功时置 true。
    ControlMode mode = ControlMode::Idle;  // 驱动器当前实际工作模式。
    uint16_t fault_code = 0;       // 驱动器原始错误码（位定义随品牌，见具体驱动头文件）。
    uint64_t timestamp_ns = 0;     // 数据采样时刻 [ns]，单调时钟起点为进程启动。
    // 连续未收到预期反馈的拍数 [拍]：收到新反馈时清零，由 HAL 维护；L1 只统计事实，
    // 是否因此采取保护动作由上层决定。
    uint32_t missed_cycles = 0;
};

// 单个关节的控制指令：由上层控制算法填写，HAL 负责限幅、有效性检查与下发。
// 只有与 mode 对应的那个目标值会被下发，其余字段仅作记录。
struct JointCommand {
    double position = 0.0;         // 目标位置 [rad]，仅 mode == Position 时生效。
    double velocity = 0.0;         // 目标角速度 [rad/s]，仅 mode == Velocity 时生效。
    double torque = 0.0;           // 目标力矩 [N·m]，仅 mode == Torque 时生效。
    ControlMode mode = ControlMode::Position;  // 本拍期望的控制模式。
    bool valid = false;            // false 表示本拍不下发该关节指令（由 HAL 按安全策略处理）。
    uint64_t timestamp_ns = 0;     // 指令生成时刻 [ns]，用于指令超时保护。
};

}  // namespace arm_hal
