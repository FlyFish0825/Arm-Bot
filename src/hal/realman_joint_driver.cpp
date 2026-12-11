// 睿尔曼关节 CANFD 驱动实现：协议打包/解析、单位换算与统一接口适配。
#include "hal/realman_joint_driver.hpp"

#include "hal/hal_time.hpp"

#include <chrono>
#include <cmath>
#include <thread>

namespace arm_hal {

namespace {

// ---- 单位换算常量 ----
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;              // 角度 [°] → 弧度 [rad]。
constexpr double kRadToDeg = 180.0 / kPi;              // 弧度 [rad] → 角度 [°]。
constexpr double kRpmToRadPerSec = 2.0 * kPi / 60.0;   // 转速 [RPM] → 角速度 [rad/s]。
constexpr double kRadPerSecToRpm = 60.0 / (2.0 * kPi); // 角速度 [rad/s] → 转速 [RPM]。

constexpr double kPositionUnitDeg = 1.0e-4;      // 位置寄存器分辨率：0.0001°/LSB。
constexpr double kFeedbackSpeedUnitRpm = 0.02;   // 反馈速度分辨率：0.02 RPM/LSB。
constexpr double kTargetSpeedUnitRpm = 0.002;    // 目标速度分辨率：0.002 RPM/LSB。
constexpr double kVoltageUnitV = 0.01;           // 电压寄存器分辨率：0.01 V/LSB。
constexpr double kTemperatureUnitC = 0.1;        // 温度寄存器分辨率：0.1 ℃/LSB。

// 协议要求的最小指令间隔：去使能后 5 ms、存 Flash 后 50 ms。
constexpr uint64_t kDisableGuardNs = 5ULL * 1000ULL * 1000ULL;
constexpr uint64_t kFlashGuardNs = 50ULL * 1000ULL * 1000ULL;

// 伺服反馈帧与状态反馈帧的最小数据长度 [字节]。
constexpr uint8_t kFeedbackFrameBytes = 16;

// 功能：把数据字节数换算成不小于它的最小 CANFD 数据长度码。
// 输入：bytes - 数据域字节数（0~64）。输出：对应的 DLC（0~15）。
uint8_t dlcForBytes(uint8_t bytes) {
    for (uint8_t dlc = 0; dlc < 16; ++dlc) {
        if (kCanFdDlcToBytes[dlc] >= bytes) {
            return dlc;
        }
    }
    return 15;
}

// 功能：按低位在先的约定读取 16 位无符号整数。
// 输入：p - 数据域指针（至少 2 字节）。输出：解析出的数值。
uint16_t readUint16Le(const uint8_t* p) {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

// 功能：按低位在先的约定读取 32 位有符号整数。
// 输入：p - 数据域指针（至少 4 字节）。输出：解析出的数值。
int32_t readInt32Le(const uint8_t* p) {
    const uint32_t raw = static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
                         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
    return static_cast<int32_t>(raw);
}

// 功能：按低位在先的约定写入 16 位无符号整数。
// 输入：p - 数据域指针（至少 2 字节）；value - 待写入数值。输出：无。
void writeUint16Le(uint8_t* p, uint16_t value) {
    p[0] = static_cast<uint8_t>(value & 0xFF);
    p[1] = static_cast<uint8_t>((value >> 8) & 0xFF);
}

// 功能：按低位在先的约定写入 32 位有符号整数。
// 输入：p - 数据域指针（至少 4 字节）；value - 待写入数值。输出：无。
void writeInt32Le(uint8_t* p, int32_t value) {
    const uint32_t raw = static_cast<uint32_t>(value);
    p[0] = static_cast<uint8_t>(raw & 0xFF);
    p[1] = static_cast<uint8_t>((raw >> 8) & 0xFF);
    p[2] = static_cast<uint8_t>((raw >> 16) & 0xFF);
    p[3] = static_cast<uint8_t>((raw >> 24) & 0xFF);
}

// 功能：把浮点目标值四舍五入并限制在 32 位有符号整数范围内。
// 输入：value - 待转换的原始量（已换算成寄存器单位）。输出：可直接写入寄存器的 32 位整数。
int32_t clampToInt32(double value) {
    if (value >= 2147483647.0) {
        return INT32_MAX;
    }
    if (value <= -2147483648.0) {
        return INT32_MIN;
    }
    return static_cast<int32_t>(std::llround(value));
}

// 功能：把两个 16 位寄存器组合成 32 位有符号整数（低位寄存器在前）。
// 输入：regs - 连续两个寄存器的值。输出：组合后的 32 位整数。
int32_t regsToInt32(const uint16_t* regs) {
    return static_cast<int32_t>(static_cast<uint32_t>(regs[0]) | (static_cast<uint32_t>(regs[1]) << 16));
}

// 功能：把 32 位有符号整数拆成两个 16 位寄存器（低位寄存器在前）。
// 输入：value - 待拆分数值；regs - 输出数组（至少 2 个元素）。输出：无。
void int32ToRegs(int32_t value, uint16_t* regs) {
    const uint32_t raw = static_cast<uint32_t>(value);
    regs[0] = static_cast<uint16_t>(raw & 0xFFFF);
    regs[1] = static_cast<uint16_t>((raw >> 16) & 0xFFFF);
}

// 功能：位置寄存器原始值 → 关节输出端位置。
// 输入：raw - 寄存器原始值（单位 0.0001°）。输出：位置 [rad]。
double positionRawToRad(int32_t raw) {
    return static_cast<double>(raw) * kPositionUnitDeg * kDegToRad;
}

// 功能：关节输出端位置 → 位置寄存器原始值。
// 输入：position_rad - 目标位置 [rad]。输出：寄存器原始值（单位 0.0001°）。
int32_t radToPositionRaw(double position_rad) {
    return clampToInt32(position_rad * kRadToDeg / kPositionUnitDeg);
}

// 功能：反馈速度寄存器原始值 → 关节输出端角速度。
// 输入：raw - 寄存器原始值（单位 0.02 RPM）。输出：角速度 [rad/s]。
double feedbackSpeedRawToRadPerSec(int32_t raw) {
    return static_cast<double>(raw) * kFeedbackSpeedUnitRpm * kRpmToRadPerSec;
}

// 功能：关节输出端角速度 → 目标速度寄存器原始值。
// 输入：velocity_rad_s - 目标角速度 [rad/s]。输出：寄存器原始值（单位 0.002 RPM）。
int32_t radPerSecToTargetSpeedRaw(double velocity_rad_s) {
    return clampToInt32(velocity_rad_s * kRadPerSecToRpm / kTargetSpeedUnitRpm);
}

// 功能：电流寄存器原始值 → 关节输出端力矩。
// 输入：raw - 寄存器原始值；unit_a - 电流寄存器单位 [A]；torque_constant - 力矩常数 [N·m/A]。
// 输出：力矩 [N·m]；力矩常数 <= 0 时返回 0。
double currentRawToTorque(int32_t raw, double unit_a, double torque_constant) {
    if (torque_constant <= 0.0) {
        return 0.0;
    }
    return static_cast<double>(raw) * unit_a * torque_constant;
}

// 功能：关节输出端力矩 → 目标电流寄存器原始值。
// 输入：torque_nm - 目标力矩 [N·m]；unit_a - 电流寄存器单位 [A]；torque_constant - 力矩常数 [N·m/A]。
// 输出：寄存器原始值（单位由 unit_a 决定）。
int32_t torqueToCurrentRaw(double torque_nm, double unit_a, double torque_constant) {
    return clampToInt32(torque_nm / (torque_constant * unit_a));
}

// 功能：解析伺服反馈帧（ID+0x500，16 字节）。
// 输入：frame - 反馈帧；current_unit_a - 电流寄存器单位 [A]；torque_constant - 力矩常数 [N·m/A]。
// 输出：state - 写入电流折算力矩/速度/位置/使能/故障；数据长度不足时返回 false。
bool parseServoFeedback(const CanFdFrame& frame, double current_unit_a, double torque_constant,
                        JointState& state) {
    if (kCanFdDlcToBytes[frame.dlc & 0x0F] < kFeedbackFrameBytes) {
        return false;
    }
    state.torque = currentRawToTorque(readInt32Le(&frame.data[0]), current_unit_a, torque_constant);
    state.velocity = feedbackSpeedRawToRadPerSec(readInt32Le(&frame.data[4]));
    state.position = positionRawToRad(readInt32Le(&frame.data[8]));
    state.enabled = readUint16Le(&frame.data[12]) != 0;
    state.fault_code = readUint16Le(&frame.data[14]);
    state.fault = state.fault_code != 0;
    return true;
}

// 功能：解析关节状态反馈帧（ID+0x700，16 字节）。
// 输入：frame - 反馈帧；current_unit_a - 电流寄存器单位 [A]；torque_constant - 力矩常数 [N·m/A]。
// 输出：state - 写入故障/电压/温度/使能/位置/电流折算力矩；长度不足时返回 false。
bool parseStateFeedback(const CanFdFrame& frame, double current_unit_a, double torque_constant,
                        JointState& state) {
    if (kCanFdDlcToBytes[frame.dlc & 0x0F] < kFeedbackFrameBytes) {
        return false;
    }
    state.fault_code = readUint16Le(&frame.data[0]);
    state.fault = state.fault_code != 0;
    state.voltage = static_cast<double>(readUint16Le(&frame.data[2])) * kVoltageUnitV;
    state.temperature = static_cast<double>(readUint16Le(&frame.data[4])) * kTemperatureUnitC;
    state.enabled = frame.data[6] != 0;  // D6 使能状态；D7 抱闸状态本层不消费。
    state.position = positionRawToRad(readInt32Le(&frame.data[8]));
    state.torque = currentRawToTorque(readInt32Le(&frame.data[12]), current_unit_a, torque_constant);
    return true;
}

// 功能：把内存控制表的工作模式原始值映射成 HAL 控制模式。
// 输入：raw - 寄存器 0x30 的值（0 开环 / 1 电流 / 2 速度 / 3 位置）。
// 输出：对应的 HAL 模式；开环模式统一映射为 Idle（本层不提供开环控制）。
ControlMode modeFromRegister(uint16_t raw) {
    switch (raw) {
        case 1: return ControlMode::Torque;
        case 2: return ControlMode::Velocity;
        case 3: return ControlMode::Position;
        default: return ControlMode::Idle;
    }
}

// 功能：把 HAL 控制模式映射成内存控制表的工作模式原始值。
// 输入：mode - HAL 模式。输出：寄存器 0x30 的值；Idle 返回位置模式，避免误入开环。
uint16_t registerFromMode(ControlMode mode) {
    switch (mode) {
        case ControlMode::Torque: return 1;
        case ControlMode::Velocity: return 2;
        case ControlMode::Position: return 3;
        case ControlMode::Idle: return 3;
    }
    return 3;
}

}  // namespace

// 功能：绑定传输链路与关节配置；不建立通信，通信在 initialize() 中建立。
// 输入：transport - CANFD 传输实现；config - 关节配置。
// 输出：未初始化的驱动实例。
RealManJointDriver::RealManJointDriver(ICanFdTransport& transport, const RealManJointConfig& config)
    : transport_(transport), config_(config) {}

// 功能：析构驱动实例；不关闭共享传输链路（链路所有权属于创建它的调用方）。
// 输入：无。输出：无。
RealManJointDriver::~RealManJointDriver() = default;

// 功能：建立与关节模块的通信并校验身份。
// 输入：无。
// 输出：Ok 表示通信正常、ID 与型号校验通过；链路打不开返回 TransportError；
//       ID 不符或型号不符分别返回 ProtocolError / Rejected。
DriverStatus RealManJointDriver::initialize() {
    if (!transport_.isOpen() && !transport_.open()) {
        return DriverStatus::TransportError;
    }

    uint16_t values[2] = {};

    // 1) 读驱动器 ID 并与配置核对：总线是共享的，ID 不符说明应答来自别的模块。
    DriverStatus status = readRegisters(realman_reg::kSysId, 1, values);
    if (status != DriverStatus::Ok) {
        return status;
    }
    if (values[0] != config_.joint_id) {
        return DriverStatus::ProtocolError;
    }

    // 2) 读型号与固件版本（0x02、0x03 连续两个寄存器）。
    status = readRegisters(realman_reg::kSysModelType, 2, values);
    if (status != DriverStatus::Ok) {
        return status;
    }
    model_type_ = values[0];
    firmware_version_ = values[1];
    if (config_.expected_model_type >= 0 &&
        model_type_ != static_cast<uint16_t>(config_.expected_model_type)) {
        return DriverStatus::Rejected;
    }

    // 3) IAP 在线更新标志位清零：协议要求初始化阶段必须执行，否则模块可能停留在升级态。
    const uint16_t iap_off = 0;
    status = writeRegisters(realman_reg::kIapFlag, &iap_off, 1);
    if (status != DriverStatus::Ok) {
        return status;
    }

    // 4) 读当前工作模式、故障码与使能状态，建立本地缓存。
    status = readRegisters(realman_reg::kTagWorkMode, 1, values);
    if (status != DriverStatus::Ok) {
        return status;
    }
    mode_ = modeFromRegister(values[0]);

    status = readRegisters(realman_reg::kSysError, 1, values);
    if (status != DriverStatus::Ok) {
        return status;
    }
    fault_code_ = values[0];

    status = readRegisters(realman_reg::kSysEnableDriver, 1, values);
    if (status != DriverStatus::Ok) {
        return status;
    }
    enabled_ = values[0] != 0;

    initialized_ = true;
    estopped_ = false;
    return DriverStatus::Ok;
}

// 功能：使能电机；若存在故障先尝试清除，再确认工作模式后写使能标志并回读确认。
// 输入：无。
// 输出：Ok 表示驱动器已确认使能；故障无法清除或回读未使能时返回 Rejected。
DriverStatus RealManJointDriver::enable() {
    if (!initialized_) {
        return DriverStatus::NotInitialized;
    }

    // 存在故障时先清错；协议要求清错后切到位置伺服模式再使能。
    uint16_t fault = 0;
    DriverStatus status = readFault(fault);
    if (status != DriverStatus::Ok) {
        return status;
    }
    if (fault != 0) {
        status = resetFault();
        if (status != DriverStatus::Ok) {
            return status;
        }
        status = readFault(fault);
        if (status != DriverStatus::Ok) {
            return status;
        }
        if (fault != 0) {
            return DriverStatus::Rejected;
        }
        mode_ = ControlMode::Idle;  // 强制后续重新切到位置模式。
    }

    if (mode_ == ControlMode::Idle) {
        status = setMode(ControlMode::Position);
        if (status != DriverStatus::Ok) {
            return status;
        }
    }

    const uint16_t enable_flag = 1;
    status = writeRegisters(realman_reg::kSysEnableDriver, &enable_flag, 1);
    if (status != DriverStatus::Ok) {
        return status;
    }

    // 回读确认：驱动器使能状态异步生效，写完立即读可能仍为 0，最多轮询约 50 ms。
    for (int attempt = 0; attempt < 10; ++attempt) {
        uint16_t readback = 0;
        status = readRegisters(realman_reg::kSysEnableDriver, 1, &readback);
        if (status != DriverStatus::Ok) {
            return status;
        }
        if (readback != 0) {
            enabled_ = true;
            estopped_ = false;
            return DriverStatus::Ok;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return DriverStatus::Rejected;
}

// 功能：关闭电机输出；只发不等，随后保持 5 ms 协议 guard。
// 输入：无。输出：Ok 表示去使能帧已写入总线；TransportError 表示发送失败。
DriverStatus RealManJointDriver::disable() {
    if (!initialized_) {
        return DriverStatus::NotInitialized;
    }
    const DriverStatus status = sendWriteNoReply(realman_reg::kSysEnableDriver, 0);
    enabled_ = false;
    guard_until_ns_ = steadyNowNs() + kDisableGuardNs;
    return status;
}

// 功能：主动查询一次完整关节状态（状态查询帧 + 速度寄存器补读）。
// 输入：无。输出：state - 完整状态；返回值 - Ok / Timeout / TransportError / ProtocolError。
DriverStatus RealManJointDriver::readState(JointState& state) {
    state.valid = false;
    if (!initialized_) {
        return DriverStatus::NotInitialized;
    }
    return queryState(state);
}

// 功能：写目标位置寄存器（0x36/0x37），由驱动器位置环跟踪。
// 输入：position_rad - 目标位置 [rad]。输出：Ok / Rejected / Timeout 等。
DriverStatus RealManJointDriver::setPosition(double position_rad) {
    if (!initialized_) {
        return DriverStatus::NotInitialized;
    }
    if (estopped_ || !std::isfinite(position_rad)) {
        return DriverStatus::Rejected;
    }
    if (mode_ != ControlMode::Position) {
        const DriverStatus status = setMode(ControlMode::Position);
        if (status != DriverStatus::Ok) {
            return status;
        }
    }
    uint16_t regs[2] = {};
    int32ToRegs(radToPositionRaw(position_rad), regs);
    return writeRegisters(realman_reg::kTagPositionL, regs, 2);
}

// 功能：写目标速度寄存器（0x34/0x35），由驱动器速度环跟踪。
// 输入：velocity_rad_s - 目标角速度 [rad/s]。输出：Ok / Rejected / Timeout 等。
DriverStatus RealManJointDriver::setVelocity(double velocity_rad_s) {
    if (!initialized_) {
        return DriverStatus::NotInitialized;
    }
    if (estopped_ || !std::isfinite(velocity_rad_s)) {
        return DriverStatus::Rejected;
    }
    if (mode_ != ControlMode::Velocity) {
        const DriverStatus status = setMode(ControlMode::Velocity);
        if (status != DriverStatus::Ok) {
            return status;
        }
    }
    uint16_t regs[2] = {};
    int32ToRegs(radPerSecToTargetSpeedRaw(velocity_rad_s), regs);
    return writeRegisters(realman_reg::kTagSpeedL, regs, 2);
}

// 功能：写目标电流寄存器（0x32/0x33），由驱动器电流环输出。
// 输入：torque_nm - 目标力矩 [N·m]。输出：未配置力矩常数时返回 Unsupported。
DriverStatus RealManJointDriver::setTorque(double torque_nm) {
    if (!initialized_) {
        return DriverStatus::NotInitialized;
    }
    if (config_.torque_constant <= 0.0) {
        return DriverStatus::Unsupported;
    }
    if (estopped_ || !std::isfinite(torque_nm)) {
        return DriverStatus::Rejected;
    }
    if (mode_ != ControlMode::Torque) {
        const DriverStatus status = setMode(ControlMode::Torque);
        if (status != DriverStatus::Ok) {
            return status;
        }
    }
    uint16_t regs[2] = {};
    int32ToRegs(torqueToCurrentRaw(torque_nm, config_.current_unit_a, config_.torque_constant), regs);
    return writeRegisters(realman_reg::kTagCurrentL, regs, 2);
}

// 功能：读取驱动器错误代码寄存器（0x04）。
// 输入：无。输出：fault_code - 16 位错误码；返回值 - Ok / Timeout 等。
DriverStatus RealManJointDriver::readFault(uint16_t& fault_code) {
    if (!initialized_) {
        return DriverStatus::NotInitialized;
    }
    uint16_t value = 0;
    const DriverStatus status = readRegisters(realman_reg::kSysError, 1, &value);
    if (status == DriverStatus::Ok) {
        fault_code = value;
        fault_code_ = value;
    }
    return status;
}

// 功能：写清除错误标志（0x0F=1），尝试清除当前错误。
// 输入：无。输出：Ok 表示驱动器已接受清除请求（错误是否真正消失需再读错误码确认）。
DriverStatus RealManJointDriver::resetFault() {
    if (!initialized_) {
        return DriverStatus::NotInitialized;
    }
    const uint16_t clear_flag = 1;
    return writeRegisters(realman_reg::kSysClearError, &clear_flag, 1);
}

// 功能：紧急停止：只发不等，立即去使能并锁定运动指令，直到重新 enable()。
// 输入：无。输出：Ok 表示停止帧已写入总线；即使发送失败也保持锁定。
DriverStatus RealManJointDriver::emergencyStop() {
    if (!initialized_) {
        return DriverStatus::NotInitialized;
    }
    const DriverStatus status = sendWriteNoReply(realman_reg::kSysEnableDriver, 0);
    estopped_ = true;
    enabled_ = false;
    guard_until_ns_ = steadyNowNs() + kDisableGuardNs;
    return status;
}

// 功能：周期伺服一问一答：下发一帧伺服指令并取回同一拍的状态反馈。
// 输入：command - 本拍指令（mode 决定下发位置/速度/力矩；valid 为 false 时只查询状态）。
// 输出：feedback - 本拍反馈状态；返回值 - Ok / Unsupported / Timeout / ProtocolError 等。
DriverStatus RealManJointDriver::exchange(const JointCommand& command, JointState& feedback) {
    feedback.valid = false;
    if (!initialized_) {
        return DriverStatus::NotInitialized;
    }

    // 只有驱动器已使能、未急停、指令有效且模式为运动模式时才允许下发运动指令；
    // 其余情况一律退化为只读查询，避免去使能状态下误发伺服帧造成意外运动。
    const bool motion_allowed = command.valid && enabled_ && !estopped_ && command.mode != ControlMode::Idle;

    DriverStatus status = DriverStatus::Ok;
    if (!motion_allowed) {
        status = queryState(feedback);
    } else {
        // 伺服帧类型必须与驱动器工作模式寄存器一致：模式不符时先写 0x30 再发伺服帧，
        // 否则模块会按旧模式解析指令，反馈中的模式信息也会与实际下发的不一致。
        if (mode_ != command.mode) {
            status = setMode(command.mode);
            if (status != DriverStatus::Ok) {
                return status;
            }
        }
        switch (command.mode) {
            case ControlMode::Position:
                status = servoRoundTrip(realman_frame::kPositionServoOffset,
                                        radToPositionRaw(command.position), feedback);
                break;
            case ControlMode::Velocity:
                status = servoRoundTrip(realman_frame::kVelocityServoOffset,
                                        radPerSecToTargetSpeedRaw(command.velocity), feedback);
                break;
            case ControlMode::Torque:
                if (config_.torque_constant <= 0.0) {
                    return DriverStatus::Unsupported;
                }
                status = servoRoundTrip(realman_frame::kCurrentServoOffset,
                                        torqueToCurrentRaw(command.torque, config_.current_unit_a,
                                                           config_.torque_constant),
                                        feedback);
                break;
            case ControlMode::Idle:
                status = queryState(feedback);
                break;
        }
    }
    return status;
}

// 功能：非阻塞下发一帧指令，发送后立即返回，不等待反馈。
// 输入：command - 本拍关节指令。
// 输出：Ok 表示指令帧已写入总线；TransportError 表示发送失败。
// 说明：需要切换工作模式时先同步写一次模式寄存器（仅模式切换拍阻塞）。
DriverStatus RealManJointDriver::sendCommand(const JointCommand& command, bool* sent_motion) {
    if (sent_motion != nullptr) {
        *sent_motion = false;
    }
    if (!initialized_) {
        return DriverStatus::NotInitialized;
    }

    // 未使能、急停、指令无效或模式为 Idle 时改发状态查询帧，避免去使能状态下误发伺服帧。
    bool motion_allowed = command.valid && enabled_ && !estopped_ && command.mode != ControlMode::Idle;
    if (motion_allowed && command.mode == ControlMode::Torque && config_.torque_constant <= 0.0) {
        motion_allowed = false;  // 不支持力矩指令时降级为状态查询。
    }

    // 实时路径不同步切换模式：模式必须在循环停止时通过 setMode() 预设；
    // 指令模式与驱动器当前模式不符时降级为状态查询，由上层通过诊断发现。
    if (motion_allowed && mode_ != command.mode) {
        motion_allowed = false;
    }

    // 协议 guard 期（去使能/急停后 5 ms）内不发任何帧：直接跳过，绝不阻塞等待。
    // 该情形只出现在未使能状态，上层只读查询的漏帧计数不会触发安全事件。
    if (steadyNowNs() < guard_until_ns_) {
        return DriverStatus::Ok;
    }

    CanFdFrame request;
    if (!motion_allowed) {
        request.id = config_.joint_id + realman_frame::kStateQueryOffset;
        request.dlc = 0;
    } else {
        int32_t target = 0;
        uint32_t offset = realman_frame::kPositionServoOffset;
        switch (command.mode) {
            case ControlMode::Position:
                target = radToPositionRaw(command.position);
                offset = realman_frame::kPositionServoOffset;
                break;
            case ControlMode::Velocity:
                target = radPerSecToTargetSpeedRaw(command.velocity);
                offset = realman_frame::kVelocityServoOffset;
                break;
            case ControlMode::Torque:
                target = torqueToCurrentRaw(command.torque, config_.current_unit_a,
                                            config_.torque_constant);
                offset = realman_frame::kCurrentServoOffset;
                break;
            case ControlMode::Idle:
                break;
        }
        request.id = config_.joint_id + offset;
        request.dlc = 4;
        writeInt32Le(request.data, target);
    }

    if (sent_motion != nullptr) {
        *sent_motion = motion_allowed;  // 告知上层本拍应等待伺服反馈还是状态反馈。
    }
    return transport_.send(request, config_.reply_timeout_us) ? DriverStatus::Ok
                                                              : DriverStatus::TransportError;
}

// 功能：解析一帧属于本关节的反馈帧。
// 输入：frame - 总线上收到的一帧。
// 输出：Servo/State 表示属于本关节且解析成功并写入 feedback；None 表示与本关节无关。
// 说明：状态反馈帧（ID+0x700）不含速度，速度填 0。
FeedbackKind RealManJointDriver::parseFeedback(const CanFdFrame& frame, JointState& feedback) {
    if (!initialized_) {
        return FeedbackKind::None;
    }
    const uint32_t servo_id = config_.joint_id + realman_frame::kServoFeedbackOffset;
    const uint32_t state_id = config_.joint_id + realman_frame::kStateFeedbackOffset;

    JointState parsed;
    FeedbackKind kind = FeedbackKind::None;
    if (frame.id == servo_id) {
        if (!parseServoFeedback(frame, config_.current_unit_a, config_.torque_constant, parsed)) {
            return FeedbackKind::None;
        }
        parsed.temperature = temperature_c_;
        parsed.voltage = voltage_v_;
        kind = FeedbackKind::Servo;
    } else if (frame.id == state_id) {
        if (!parseStateFeedback(frame, config_.current_unit_a, config_.torque_constant, parsed)) {
            return FeedbackKind::None;
        }
        parsed.velocity = 0.0;  // 状态帧不含速度。
        temperature_c_ = parsed.temperature;
        voltage_v_ = parsed.voltage;
        kind = FeedbackKind::State;
    } else {
        return FeedbackKind::None;
    }

    parsed.mode = mode_;
    enabled_ = parsed.enabled;
    fault_code_ = parsed.fault_code;
    parsed.timestamp_ns = steadyNowNs();
    parsed.valid = true;
    feedback = parsed;
    return kind;
}

// 功能：暴露本驱动使用的传输链路，供上层做统一收帧。
// 输入：无。输出：传输链路指针。
ICanFdTransport* RealManJointDriver::transport() {
    return &transport_;
}

// 功能：查询一次诊断数据（温度、电压），同步等待应答；仅用于非实时路径。
// 输入：无。输出：state - 写入温度、电压与故障等状态帧字段；返回值 - Ok / Timeout 等。
// 说明：状态反馈帧不含速度，velocity 填 0。
DriverStatus RealManJointDriver::queryDiagnostics(JointState& state) {
    state.valid = false;
    if (!initialized_) {
        return DriverStatus::NotInitialized;
    }

    CanFdFrame request;
    request.id = config_.joint_id + realman_frame::kStateQueryOffset;
    request.dlc = 0;

    CanFdFrame reply;
    const DriverStatus status =
        transact(request, config_.joint_id + realman_frame::kStateFeedbackOffset, reply);
    if (status != DriverStatus::Ok) {
        return status;
    }
    if (parseFeedback(reply, state) == FeedbackKind::None) {
        return DriverStatus::ProtocolError;
    }
    state.velocity = 0.0;
    return DriverStatus::Ok;
}

// 功能：异步发起一次诊断查询：只发送状态查询帧，不等待应答。
// 输入：无。输出：Ok 表示查询帧已写入总线（guard 期内跳过时也返回 Ok）。
// 说明：应答由实时线程的接收循环按 FeedbackKind::State 吸收；guard 期内直接跳过，
//       绝不为了等 guard 结束而阻塞控制拍。
DriverStatus RealManJointDriver::sendDiagnosticsQuery() {
    if (!initialized_) {
        return DriverStatus::NotInitialized;
    }
    if (steadyNowNs() < guard_until_ns_) {
        return DriverStatus::Ok;
    }
    CanFdFrame request;
    request.id = config_.joint_id + realman_frame::kStateQueryOffset;
    request.dlc = 0;
    return transport_.send(request, config_.reply_timeout_us) ? DriverStatus::Ok
                                                              : DriverStatus::TransportError;
}

// 功能：查询最近一次已知的驱动器工作模式。
// 输入：无。输出：HAL 控制模式。
ControlMode RealManJointDriver::mode() const {
    return mode_;
}

// 功能：查询本驱动实例绑定的模块 ID。
// 输入：无。输出：模块 ID。
uint8_t RealManJointDriver::jointId() const {
    return config_.joint_id;
}

// 功能：设置等待应答帧的超时时间。
// 输入：timeout_us - 应答超时 [us]；传 0 时保持当前配置不变。输出：无。
void RealManJointDriver::setReplyTimeoutUs(uint32_t timeout_us) {
    if (timeout_us > 0) {
        config_.reply_timeout_us = timeout_us;
    }
}

// 功能：在非实时路径上刷新温度、电压等慢变量。
// 输入：无。输出：state - 完整关节状态；返回值 - Ok / Timeout / ProtocolError 等。
DriverStatus RealManJointDriver::refreshDiagnostics(JointState& state) {
    state.valid = false;
    if (!initialized_) {
        return DriverStatus::NotInitialized;
    }
    return queryState(state);
}

// 功能：切换驱动器工作模式；Idle 不写寄存器（避免误入开环），只表示本层不下发运动指令。
// 输入：mode - 目标模式。输出：Ok 表示驱动器已确认切换。
DriverStatus RealManJointDriver::setMode(ControlMode mode) {
    if (!initialized_) {
        return DriverStatus::NotInitialized;
    }
    if (mode == ControlMode::Idle) {
        return DriverStatus::Ok;
    }
    const uint16_t raw = registerFromMode(mode);
    const DriverStatus status = writeRegisters(realman_reg::kTagWorkMode, &raw, 1);
    if (status == DriverStatus::Ok) {
        mode_ = mode;
    }
    return status;
}

// 功能：查询驱动器支持的控制模式（本地判断，不产生通信）。
// 输入：mode - 待查询模式。
// 输出：Idle/位置/速度恒支持；力矩模式要求配置了正力矩常数。
bool RealManJointDriver::supportsMode(ControlMode mode) const {
    switch (mode) {
        case ControlMode::Idle:
        case ControlMode::Position:
        case ControlMode::Velocity:
            return true;
        case ControlMode::Torque:
            return config_.torque_constant > 0.0;
    }
    return false;
}

// 功能：把当前位置设为关节零点（0x0E=1）。
// 输入：无。输出：Ok 表示驱动器已接受请求。
DriverStatus RealManJointDriver::setZeroPosition() {
    if (!initialized_) {
        return DriverStatus::NotInitialized;
    }
    const uint16_t set_zero = 1;
    return writeRegisters(realman_reg::kSysSetZeroPos, &set_zero, 1);
}

// 功能：把 RAM 控制表写入 Flash（0x0C=1）；协议要求去使能状态下执行，之后等待 50 ms。
// 输入：无。输出：Ok 表示驱动器已接受请求。
DriverStatus RealManJointDriver::saveToFlash() {
    if (!initialized_) {
        return DriverStatus::NotInitialized;
    }
    const uint16_t save_flag = 1;
    const DriverStatus status = writeRegisters(realman_reg::kSysSaveToFlash, &save_flag, 1);
    guard_until_ns_ = steadyNowNs() + kFlashGuardNs;
    return status;
}

// 功能：读内存控制表中从 index 起的 count 个 16 位寄存器。
// 输入：index - 起始索引；count - 寄存器个数（1~31）；values - 输出数组。
// 输出：Ok 时写入 values；应答长度或回显不符时返回 ProtocolError。
DriverStatus RealManJointDriver::readRegisters(uint8_t index, uint8_t count, uint16_t* values) {
    if (values == nullptr || count == 0 || count > 31) {
        return DriverStatus::ProtocolError;
    }

    CanFdFrame request;
    request.id = config_.joint_id;
    request.dlc = 3;
    request.data[0] = realman_frame::kCmdRead;
    request.data[1] = index;
    request.data[2] = count;

    CanFdFrame reply;
    const DriverStatus status =
        transact(request, config_.joint_id + realman_frame::kReplyOffset, reply);
    if (status != DriverStatus::Ok) {
        return status;
    }

    const uint8_t length = kCanFdDlcToBytes[reply.dlc & 0x0F];
    if (length < static_cast<uint8_t>(2 + 2 * count)) {
        return DriverStatus::ProtocolError;
    }
    // 应答必须回显指令类型与索引；指令类型不符说明收到的是 CMD_ERR 等异常应答。
    if (reply.data[0] != realman_frame::kCmdRead || reply.data[1] != index) {
        return DriverStatus::ProtocolError;
    }
    for (uint8_t i = 0; i < count; ++i) {
        values[i] = readUint16Le(&reply.data[2 + 2 * i]);
    }
    return DriverStatus::Ok;
}

// 功能：写内存控制表中从 index 起的 count 个 16 位寄存器。
// 输入：index - 起始索引；values - 待写入数据；count - 寄存器个数（1~31）。
// 输出：Ok 表示驱动器返回成功标志；返回失败标志时为 Rejected；格式不符为 ProtocolError。
DriverStatus RealManJointDriver::writeRegisters(uint8_t index, const uint16_t* values, uint8_t count) {
    if (values == nullptr || count == 0 || count > 31) {
        return DriverStatus::ProtocolError;
    }

    CanFdFrame request;
    request.id = config_.joint_id;
    request.dlc = dlcForBytes(static_cast<uint8_t>(2 + 2 * count));
    request.data[0] = realman_frame::kCmdWrite;
    request.data[1] = index;
    for (uint8_t i = 0; i < count; ++i) {
        writeUint16Le(&request.data[2 + 2 * i], values[i]);
    }

    CanFdFrame reply;
    const DriverStatus status =
        transact(request, config_.joint_id + realman_frame::kReplyOffset, reply);
    if (status != DriverStatus::Ok) {
        return status;
    }

    const uint8_t length = kCanFdDlcToBytes[reply.dlc & 0x0F];
    if (length < 3) {
        return DriverStatus::ProtocolError;
    }
    if (reply.data[0] != realman_frame::kCmdWrite || reply.data[1] != index) {
        return DriverStatus::ProtocolError;
    }
    return reply.data[2] == realman_frame::kWriteSuccess ? DriverStatus::Ok : DriverStatus::Rejected;
}

// 功能：查询初始化阶段读到的驱动器型号。
// 输入：无。输出：内存控制表 0x02 的原始值。
uint16_t RealManJointDriver::modelType() const {
    return model_type_;
}

// 功能：查询初始化阶段读到的固件版本。
// 输入：无。输出：内存控制表 0x03 的原始值。
uint16_t RealManJointDriver::firmwareVersion() const {
    return firmware_version_;
}

// 功能：查询驱动是否已完成初始化。
// 输入：无。输出：已完成返回 true。
bool RealManJointDriver::isInitialized() const {
    return initialized_;
}

// 功能：查询最近一次反馈中的使能状态。
// 输入：无。输出：驱动器处于使能状态返回 true。
bool RealManJointDriver::isEnabled() const {
    return enabled_;
}

// 功能：发送一帧请求并等待指定 ID 的应答帧，期间丢弃总线上其他模块的报文。
// 输入：request - 待发送帧；expected_id - 期望应答帧 ID。
// 输出：reply - 收到的应答帧；返回值 - Ok / Timeout / TransportError。
DriverStatus RealManJointDriver::transact(const CanFdFrame& request, uint32_t expected_id,
                                          CanFdFrame& reply) {
    waitGuardTime();

    if (!transport_.send(request, config_.reply_timeout_us)) {
        return DriverStatus::TransportError;
    }

    const uint64_t deadline = steadyNowNs() + static_cast<uint64_t>(config_.reply_timeout_us) * 1000ULL;
    while (true) {
        const uint64_t now = steadyNowNs();
        if (now >= deadline) {
            return DriverStatus::Timeout;
        }
        // 至少给 1 us，避免把剩余时间截断成 0 造成零超时忙等。
        const uint32_t remain_us = static_cast<uint32_t>((deadline - now) / 1000ULL) + 1;
        if (!transport_.receive(reply, remain_us)) {
            return transport_.isOpen() ? DriverStatus::Timeout : DriverStatus::TransportError;
        }
        if (reply.id == expected_id) {
            // 寄存器读写应答共用 ID+0x100：校验命令字与索引，跳过之前
            // fire-and-forget 去使能/急停写入尚未被读取的旧应答帧。
            if (expected_id == config_.joint_id + realman_frame::kReplyOffset) {
                const uint8_t length = kCanFdDlcToBytes[reply.dlc & 0x0F];
                if (length < 2 || reply.data[0] != request.data[0] ||
                    reply.data[1] != request.data[1]) {
                    continue;  // 旧应答或异常帧：丢弃后继续等待。
                }
            }
            return DriverStatus::Ok;
        }
        // 总线上其他模块的报文：直接丢弃后继续等待本模块的应答。
    }
}

// 功能：发送状态查询帧（ID+0x600）并解析状态反馈帧（ID+0x700），再补读速度寄存器。
// 输入：无。输出：state - 完整关节状态；返回值 - Ok / Timeout / TransportError / ProtocolError。
DriverStatus RealManJointDriver::queryState(JointState& state) {
    CanFdFrame request;
    request.id = config_.joint_id + realman_frame::kStateQueryOffset;
    request.dlc = 0;

    CanFdFrame reply;
    DriverStatus status =
        transact(request, config_.joint_id + realman_frame::kStateFeedbackOffset, reply);
    if (status != DriverStatus::Ok) {
        return status;
    }
    if (!parseStateFeedback(reply, config_.current_unit_a, config_.torque_constant, state)) {
        return DriverStatus::ProtocolError;
    }

    // 状态反馈帧不含速度，再读速度寄存器（0x12/0x13）。
    uint16_t speed_regs[2] = {};
    status = readRegisters(realman_reg::kCurSpeedL, 2, speed_regs);
    if (status != DriverStatus::Ok) {
        return status;
    }
    state.velocity = feedbackSpeedRawToRadPerSec(regsToInt32(speed_regs));

    temperature_c_ = state.temperature;
    voltage_v_ = state.voltage;
    enabled_ = state.enabled;
    fault_code_ = state.fault_code;
    state.mode = mode_;
    state.timestamp_ns = steadyNowNs();
    state.valid = true;
    return DriverStatus::Ok;
}

// 功能：发送一帧伺服指令并解析伺服反馈帧（ID+0x500）。
// 输入：offset - 伺服指令帧 ID 偏移；target - 目标原始值（已换算成寄存器单位）。
// 输出：feedback - 本拍反馈状态；返回值 - Ok / Timeout / TransportError / ProtocolError。
DriverStatus RealManJointDriver::servoRoundTrip(uint32_t offset, int32_t target, JointState& feedback) {
    CanFdFrame request;
    request.id = config_.joint_id + offset;
    request.dlc = 4;
    writeInt32Le(request.data, target);

    CanFdFrame reply;
    const DriverStatus status =
        transact(request, config_.joint_id + realman_frame::kServoFeedbackOffset, reply);
    if (status != DriverStatus::Ok) {
        return status;
    }
    if (!parseServoFeedback(reply, config_.current_unit_a, config_.torque_constant, feedback)) {
        return DriverStatus::ProtocolError;
    }

    // 伺服反馈帧只含电流/速度/位置/使能/错误，温度与电压沿用缓存值。
    feedback.temperature = temperature_c_;
    feedback.voltage = voltage_v_;
    feedback.mode = mode_;
    enabled_ = feedback.enabled;
    fault_code_ = feedback.fault_code;
    feedback.timestamp_ns = steadyNowNs();
    feedback.valid = true;
    return DriverStatus::Ok;
}

// 功能：发送一帧写寄存器请求但不等待应答（实时安全路径专用）。
// 输入：index - 寄存器索引；value - 16 位写入值。
// 输出：Ok 表示帧已写入总线；TransportError 表示发送失败。
DriverStatus RealManJointDriver::sendWriteNoReply(uint8_t index, uint16_t value) {
    CanFdFrame request;
    request.id = config_.joint_id;
    request.dlc = dlcForBytes(4);  // [CMD_WRITE, index, valueL, valueH]
    request.data[0] = realman_frame::kCmdWrite;
    request.data[1] = index;
    writeUint16Le(&request.data[2], value);
    return transport_.send(request, config_.reply_timeout_us) ? DriverStatus::Ok
                                                              : DriverStatus::TransportError;
}

// 功能：等待协议要求的最小指令间隔（去使能后 5 ms、存 Flash 后 50 ms）。
// 输入：无。输出：无；仅在间隔不足时阻塞补足剩余时间。
// 说明：仅供非实时路径（transact/使能/模式切换）使用，实时发送路径不得调用。
void RealManJointDriver::waitGuardTime() {
    const uint64_t now = steadyNowNs();
    if (guard_until_ns_ > now) {
        std::this_thread::sleep_for(std::chrono::nanoseconds(guard_until_ns_ - now));
    }
}

}  // namespace arm_hal
