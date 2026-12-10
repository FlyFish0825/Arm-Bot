// 睿尔曼关节模块环回模拟传输实现：按协议处理指令帧并生成应答帧。
#include "realman_loopback_transport.hpp"

#include "hal/realman_joint_driver.hpp"

#include <chrono>
#include <thread>

namespace hal_test {

namespace {

using arm_hal::CanFdFrame;
using arm_hal::kCanFdDlcToBytes;
using arm_hal::realman_frame::kCmdRead;
using arm_hal::realman_frame::kCmdWrite;
using arm_hal::realman_frame::kReplyOffset;
using arm_hal::realman_frame::kServoFeedbackOffset;
using arm_hal::realman_frame::kStateFeedbackOffset;
using arm_hal::realman_reg::kCurCurrentL;
using arm_hal::realman_reg::kCurPositionL;
using arm_hal::realman_reg::kCurSpeedL;
using arm_hal::realman_reg::kSysClearError;
using arm_hal::realman_reg::kSysEnableDriver;
using arm_hal::realman_reg::kSysEnableOnPower;
using arm_hal::realman_reg::kSysError;
using arm_hal::realman_reg::kSysFwVersion;
using arm_hal::realman_reg::kSysId;
using arm_hal::realman_reg::kSysModelType;
using arm_hal::realman_reg::kSysReductionRatio;
using arm_hal::realman_reg::kSysSaveToFlash;
using arm_hal::realman_reg::kSysSetZeroPos;
using arm_hal::realman_reg::kSysTemp;
using arm_hal::realman_reg::kSysVoltage;
using arm_hal::realman_reg::kTagCurrentL;
using arm_hal::realman_reg::kTagPositionL;
using arm_hal::realman_reg::kTagSpeedL;
using arm_hal::realman_reg::kTagWorkMode;

// 模拟模块的默认型号与固件版本：关节 30（0x03）、固件 1.2（0x0102）。
constexpr uint16_t kDefaultModelType = 0x03;
constexpr uint16_t kDefaultFirmware = 0x0102;

// 模拟模块的默认系统电压（0.01 V）与温度（0.1 ℃）：48.00 V、35.0 ℃。
constexpr uint16_t kDefaultVoltage = 4800;
constexpr uint16_t kDefaultTemperature = 350;

// 位置环每拍（1 ms）向目标收敛的比例。
constexpr int32_t kPositionFollowDivisor = 5;

// 功能：把数据字节数换算成不小于它的最小 CANFD 数据长度码。
// 输入：bytes - 数据域字节数。输出：对应的 DLC。
uint8_t dlcForBytes(uint8_t bytes) {
    for (uint8_t dlc = 0; dlc < 16; ++dlc) {
        if (kCanFdDlcToBytes[dlc] >= bytes) {
            return dlc;
        }
    }
    return 15;
}

// 功能：按低位在先读取 16 位无符号整数。
// 输入：p - 数据指针。输出：解析出的数值。
uint16_t readUint16Le(const uint8_t* p) {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

// 功能：按低位在先读取 32 位有符号整数。
// 输入：p - 数据指针。输出：解析出的数值。
int32_t readInt32Le(const uint8_t* p) {
    const uint32_t raw = static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
                         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
    return static_cast<int32_t>(raw);
}

// 功能：按低位在先写入 16 位无符号整数。
// 输入：p - 数据指针；value - 待写入数值。输出：无。
void writeUint16Le(uint8_t* p, uint16_t value) {
    p[0] = static_cast<uint8_t>(value & 0xFF);
    p[1] = static_cast<uint8_t>((value >> 8) & 0xFF);
}

// 功能：按低位在先写入 32 位有符号整数。
// 输入：p - 数据指针；value - 待写入数值。输出：无。
void writeInt32Le(uint8_t* p, int32_t value) {
    const uint32_t raw = static_cast<uint32_t>(value);
    p[0] = static_cast<uint8_t>(raw & 0xFF);
    p[1] = static_cast<uint8_t>((raw >> 8) & 0xFF);
    p[2] = static_cast<uint8_t>((raw >> 16) & 0xFF);
    p[3] = static_cast<uint8_t>((raw >> 24) & 0xFF);
}

// 功能：把两个 16 位寄存器组合成 32 位有符号整数（低位寄存器在前）。
// 输入：regs - 连续两个寄存器。输出：组合后的 32 位整数。
int32_t regsToInt32(const uint16_t* regs) {
    return static_cast<int32_t>(static_cast<uint32_t>(regs[0]) | (static_cast<uint32_t>(regs[1]) << 16));
}

// 功能：把 32 位有符号整数按低位在先拆成两个 16 位寄存器值。
// 输入：value - 待拆分数值；index - 0 取低 16 位，1 取高 16 位。输出：对应寄存器值。
uint16_t int32ToReg(int32_t value, int index) {
    const uint32_t raw = static_cast<uint32_t>(value);
    return static_cast<uint16_t>((raw >> (16 * index)) & 0xFFFF);
}

}  // namespace

// 功能：构造一条包含若干关节模块的模拟总线，并按协议默认值初始化各模块寄存器。
// 输入：joint_ids - 模拟的模块 ID 列表。
// 输出：未打开的模拟传输实例。
RealManLoopbackTransport::RealManLoopbackTransport(const std::vector<uint8_t>& joint_ids) {
    for (uint8_t id : joint_ids) {
        if (id >= kMaxModules) {
            continue;
        }
        SimulatedModule& module = modules_[id];
        module.registers[kSysId] = id;
        module.registers[kSysModelType] = kDefaultModelType;
        module.registers[kSysFwVersion] = kDefaultFirmware;
        module.registers[kSysVoltage] = kDefaultVoltage;
        module.registers[kSysTemp] = kDefaultTemperature;
        module.registers[kSysReductionRatio] = 100;
        module.registers[kSysEnableDriver] = 0;    // 上电默认未使能。
        module.registers[kSysEnableOnPower] = 1;
        module.registers[kTagWorkMode] = 3;        // 默认位置模式。
        present_[id] = true;
    }
}

// 功能：打开模拟总线。
// 输入：无。输出：成功返回 true。
bool RealManLoopbackTransport::open() {
    std::lock_guard<std::mutex> lock(mutex_);
    open_ = true;
    return true;
}

// 功能：关闭模拟总线并清空接收队列。
// 输入：无。输出：无。
void RealManLoopbackTransport::close() {
    std::lock_guard<std::mutex> lock(mutex_);
    open_ = false;
    reply_head_ = 0;
    reply_tail_ = 0;
    reply_count_ = 0;
}

// 功能：查询模拟总线是否已打开。
// 输入：无。输出：已打开返回 true。
bool RealManLoopbackTransport::isOpen() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return open_;
}

// 功能：处理一帧指令并生成对应应答帧。
// 输入：frame - 指令帧；timeout_us - 未使用（模拟处理为即时完成）。
// 输出：总线已打开返回 true；未打开返回 false。
bool RealManLoopbackTransport::send(const CanFdFrame& frame, uint32_t timeout_us) {
    (void)timeout_us;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!open_) {
        return false;
    }
    ++sent_frames_;
    handleFrame(frame);
    return true;
}

// 功能：从接收队列取一帧应答；队列为空时最多等待 timeout_us。
// 输入：timeout_us - 等待超时 [us]。
// 输出：成功取到一帧返回 true 并写入 frame；超时或总线未打开返回 false。
// 说明：等待用自旋轮询而不是条件变量，避免 Windows 15.6 ms 定时器粒度把几百微秒的超时拖成十几毫秒。
bool RealManLoopbackTransport::receive(CanFdFrame& frame, uint32_t timeout_us) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!open_) {
        return false;
    }
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::microseconds(timeout_us);
    while (reply_count_ == 0 && std::chrono::steady_clock::now() < deadline) {
        lock.unlock();
        std::this_thread::yield();
        lock.lock();
    }
    if (reply_count_ == 0) {
        return false;
    }
    frame = replies_[reply_head_];
    reply_head_ = (reply_head_ + 1) % kReplyQueueSize;
    --reply_count_;
    return true;
}

// 功能：控制是否丢弃全部应答帧。
// 输入：drop - true 表示不生成任何应答。输出：无。
void RealManLoopbackTransport::setDropResponses(bool drop) {
    std::lock_guard<std::mutex> lock(mutex_);
    drop_responses_ = drop;
}

// 功能：只丢弃诊断状态应答帧（ID+0x700），伺服反馈照常返回。
// 输入：drop - true 表示不生成状态反馈应答。输出：无。
void RealManLoopbackTransport::setDropStateFeedback(bool drop) {
    std::lock_guard<std::mutex> lock(mutex_);
    drop_state_feedback_ = drop;
}

// 功能：给指定模块注入故障码。
// 输入：joint_id - 模块 ID；fault_code - 16 位错误码。输出：无。
void RealManLoopbackTransport::setFaultCode(uint8_t joint_id, uint16_t fault_code) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (joint_id < kMaxModules && present_[joint_id]) {
        modules_[joint_id].registers[kSysError] = fault_code;
        persistent_fault_[joint_id] = false;
    }
}

// 功能：注入不可清除的故障码：写清除错误标志也不会清零。
// 输入：joint_id - 模块 ID；fault_code - 16 位错误码。输出：无。
void RealManLoopbackTransport::setPersistentFault(uint8_t joint_id, uint16_t fault_code) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (joint_id < kMaxModules && present_[joint_id]) {
        modules_[joint_id].registers[kSysError] = fault_code;
        persistent_fault_[joint_id] = true;
    }
}

// 功能：读取指定模块最近一次收到的伺服指令目标原始值。
// 输入：joint_id - 模块 ID。输出：目标原始值；模块不存在时返回 0。
int32_t RealManLoopbackTransport::lastServoTargetRaw(uint8_t joint_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (joint_id >= kMaxModules || !present_[joint_id]) {
        return 0;
    }
    return last_servo_target_[joint_id];
}

// 功能：直接设置指定模块的当前位置原始值。
// 输入：joint_id - 模块 ID；position_raw - 位置原始值（0.0001°）。输出：无。
void RealManLoopbackTransport::setPositionRaw(uint8_t joint_id, int32_t position_raw) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (joint_id < kMaxModules && present_[joint_id]) {
        modules_[joint_id].position_raw = position_raw;
        modules_[joint_id].target_position_raw = position_raw;
    }
}

// 功能：直接写指定模块的内存控制表寄存器。
// 输入：joint_id - 模块 ID；index - 寄存器索引；value - 寄存器值。输出：无。
void RealManLoopbackTransport::setRegister(uint8_t joint_id, uint8_t index, uint16_t value) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (joint_id < kMaxModules && present_[joint_id] && index < 0x92) {
        modules_[joint_id].registers[index] = value;
    }
}

// 功能：读取指定模块的内存控制表寄存器。
// 输入：joint_id - 模块 ID；index - 寄存器索引。输出：寄存器值；模块不存在时返回 0。
uint16_t RealManLoopbackTransport::registerValue(uint8_t joint_id, uint8_t index) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (joint_id >= kMaxModules || !present_[joint_id] || index >= 0x92) {
        return 0;
    }
    return modules_[joint_id].registers[index];
}

// 功能：读取指定模块的当前位置原始值。
// 输入：joint_id - 模块 ID。输出：位置原始值（0.0001°）；模块不存在时返回 0。
int32_t RealManLoopbackTransport::positionRaw(uint8_t joint_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (joint_id >= kMaxModules || !present_[joint_id]) {
        return 0;
    }
    return modules_[joint_id].position_raw;
}

// 功能：查询接收队列中尚未取走的应答帧数量。
// 输入：无。输出：待取应答帧数。
size_t RealManLoopbackTransport::pendingResponses() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return reply_count_;
}

// 功能：查询累计收到的指令帧数量。
// 输入：无。输出：指令帧计数。
size_t RealManLoopbackTransport::sentFrameCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sent_frames_;
}

// 功能：按协议分发一帧指令并生成应答。
// 输入：frame - 指令帧。输出：无。
void RealManLoopbackTransport::handleFrame(const CanFdFrame& frame) {
    const uint32_t id = frame.id;

    // 先判定带固定偏移的伺服指令帧与状态查询帧：这些 ID 低位与模块 ID 相同，必须优先匹配。
    if (id >= 0x200 && id < 0x300) {
        handleServo(static_cast<uint8_t>(id - 0x200), 0x200, frame);
        return;
    }
    if (id >= 0x300 && id < 0x400) {
        handleServo(static_cast<uint8_t>(id - 0x300), 0x300, frame);
        return;
    }
    if (id >= 0x400 && id < 0x500) {
        handleServo(static_cast<uint8_t>(id - 0x400), 0x400, frame);
        return;
    }
    if (id >= 0x600 && id < 0x700) {
        handleStateQuery(static_cast<uint8_t>(id - 0x600));
        return;
    }

    // 读写指令帧直接以模块 ID（0x01~0x1E）作为 CAN-ID。
    if (id >= kMaxModules || !present_[id]) {
        return;
    }
    const uint8_t length = kCanFdDlcToBytes[frame.dlc & 0x0F];
    if (length < 2) {
        return;
    }
    if (frame.data[0] == kCmdRead) {
        handleRead(static_cast<uint8_t>(id), frame);
    } else if (frame.data[0] == kCmdWrite) {
        handleWrite(static_cast<uint8_t>(id), frame);
    }
}

// 功能：处理内存控制表读指令并生成应答帧。
// 输入：module_id - 模块 ID；frame - 指令帧。输出：无。
void RealManLoopbackTransport::handleRead(uint8_t module_id, const CanFdFrame& frame) {
    SimulatedModule& module = modules_[module_id];
    const uint8_t index = frame.data[1];
    const uint8_t count = frame.data[2];
    if (count == 0 || static_cast<int>(index) + count > 0x92) {
        return;
    }

    CanFdFrame reply;
    reply.id = module_id + kReplyOffset;
    reply.dlc = dlcForBytes(static_cast<uint8_t>(2 + 2 * count));
    reply.data[0] = kCmdRead;
    reply.data[1] = index;
    for (uint8_t i = 0; i < count; ++i) {
        // 当前位置/速度/电流寄存器返回仿真值，其余返回控制表内容。
        const uint8_t reg = static_cast<uint8_t>(index + i);
        uint16_t value = module.registers[reg];
        if (reg == kCurPositionL || reg == kCurPositionL + 1) {
            value = int32ToReg(module.position_raw, reg - kCurPositionL);
        } else if (reg == kCurSpeedL || reg == kCurSpeedL + 1) {
            value = int32ToReg(module.speed_raw, reg - kCurSpeedL);
        } else if (reg == kCurCurrentL || reg == kCurCurrentL + 1) {
            value = int32ToReg(module.current_raw, reg - kCurCurrentL);
        }
        writeUint16Le(&reply.data[2 + 2 * i], value);
    }
    pushReply(reply);
}

// 功能：处理内存控制表写指令并生成应答帧。
// 输入：module_id - 模块 ID；frame - 指令帧。输出：无。
void RealManLoopbackTransport::handleWrite(uint8_t module_id, const CanFdFrame& frame) {
    SimulatedModule& module = modules_[module_id];
    const uint8_t index = frame.data[1];
    const uint8_t length = kCanFdDlcToBytes[frame.dlc & 0x0F];
    const uint8_t count = static_cast<uint8_t>((length - 2) / 2);
    if (count == 0 || static_cast<int>(index) + count > 0x92) {
        return;
    }

    for (uint8_t i = 0; i < count; ++i) {
        module.registers[index + i] = readUint16Le(&frame.data[2 + 2 * i]);
    }

    // 目标值寄存器写入后同步到仿真目标量。
    if (index == kTagPositionL && count >= 2) {
        module.target_position_raw = regsToInt32(&module.registers[kTagPositionL]);
    } else if (index == kTagSpeedL && count >= 2) {
        module.target_speed_raw = regsToInt32(&module.registers[kTagSpeedL]);
    } else if (index == kTagCurrentL && count >= 2) {
        module.target_current_raw = regsToInt32(&module.registers[kTagCurrentL]);
    }

    // 标志类寄存器按协议自动清零，并执行对应动作。
    if (index == kSysClearError) {
        if (!persistent_fault_[module_id]) {
            module.registers[kSysError] = 0;
        }
        module.registers[kSysClearError] = 0;
    } else if (index == kSysSetZeroPos) {
        module.position_raw = 0;
        module.target_position_raw = 0;
        module.registers[kSysSetZeroPos] = 0;
    } else if (index == kSysSaveToFlash) {
        module.registers[kSysSaveToFlash] = 0;
    }

    CanFdFrame reply;
    reply.id = module_id + kReplyOffset;
    reply.dlc = 3;
    reply.data[0] = kCmdWrite;
    reply.data[1] = index;
    reply.data[2] = 0x01;  // 写成功标志。
    pushReply(reply);
}

// 功能：处理伺服指令帧，推进一次运动仿真并生成伺服反馈帧。
// 输入：module_id - 模块 ID；offset - 指令帧 ID 偏移；frame - 指令帧。输出：无。
void RealManLoopbackTransport::handleServo(uint8_t module_id, uint32_t offset,
                                           const CanFdFrame& frame) {
    if (module_id >= kMaxModules || !present_[module_id]) {
        return;
    }
    if (kCanFdDlcToBytes[frame.dlc & 0x0F] < 4) {
        return;  // 伺服指令帧固定 4 字节目标值，长度不足时不应答。
    }
    SimulatedModule& module = modules_[module_id];
    const int32_t target = readInt32Le(frame.data);
    last_servo_target_[module_id] = target;
    if (offset == 0x200) {
        module.target_position_raw = target;
    } else if (offset == 0x300) {
        module.target_speed_raw = target;
    } else if (offset == 0x400) {
        module.target_current_raw = target;
    }
    stepSimulation(module);

    CanFdFrame reply;
    reply.id = module_id + kServoFeedbackOffset;
    reply.dlc = 11;  // 16 字节数据域。
    writeInt32Le(&reply.data[0], module.current_raw);   // D0~D3 当前电流。
    writeInt32Le(&reply.data[4], module.speed_raw);     // D4~D7 当前速度。
    writeInt32Le(&reply.data[8], module.position_raw);  // D8~D11 当前位置。
    writeUint16Le(&reply.data[12], module.registers[kSysEnableDriver]);  // D12~D13 使能状态。
    writeUint16Le(&reply.data[14], module.registers[kSysError]);         // D14~D15 错误代码。
    pushReply(reply);
}

// 功能：处理状态查询指令并生成状态反馈帧。
// 输入：module_id - 模块 ID。输出：无。
void RealManLoopbackTransport::handleStateQuery(uint8_t module_id) {
    if (module_id >= kMaxModules || !present_[module_id]) {
        return;
    }
    if (drop_state_feedback_) {
        return;  // 模拟诊断应答丢失。
    }
    const SimulatedModule& module = modules_[module_id];

    CanFdFrame reply;
    reply.id = module_id + kStateFeedbackOffset;
    reply.dlc = 11;  // 16 字节数据域。
    writeUint16Le(&reply.data[0], module.registers[kSysError]);    // D0~D1 错误代码。
    writeUint16Le(&reply.data[2], module.registers[kSysVoltage]);  // D2~D3 系统电压。
    writeUint16Le(&reply.data[4], module.registers[kSysTemp]);     // D4~D5 系统温度。
    reply.data[6] = module.registers[kSysEnableDriver] != 0 ? 1 : 0;  // D6 使能状态。
    reply.data[7] = module.registers[kSysEnableDriver] != 0 ? 0 : 1;  // D7 抱闸状态（去使能时抱闸）。
    writeInt32Le(&reply.data[8], module.position_raw);             // D8~D11 当前位置。
    writeInt32Le(&reply.data[12], module.current_raw);             // D12~D15 当前电流。
    pushReply(reply);
}

// 功能：推进一个 1 ms 控制周期的运动仿真（位置跟随、速度与电流反馈）。
// 输入：module - 模块状态。输出：无。
void RealManLoopbackTransport::stepSimulation(SimulatedModule& module) {
    const int32_t previous = module.position_raw;
    if (module.registers[kSysEnableDriver] != 0) {
        switch (module.registers[kTagWorkMode]) {
            case 3:  // 位置模式：每拍向目标位置收敛 20%。
                module.position_raw += (module.target_position_raw - module.position_raw) /
                                       kPositionFollowDivisor;
                break;
            case 2:  // 速度模式：按目标速度积分（0.002 RPM/LSB → 0.0001°/ms）。
                module.position_raw += static_cast<int32_t>(module.target_speed_raw * 0.12);
                break;
            case 1:  // 电流模式：按目标电流比例推进位置。
                module.position_raw += module.target_current_raw / 10;
                break;
            default:
                break;
        }
    }

    // 位置增量（0.0001°/ms）换算成反馈速度原始值（0.02 RPM/LSB）：增量 / 1.2。
    const int32_t delta = module.position_raw - previous;
    module.speed_raw = static_cast<int32_t>(delta / 1.2);

    // 电流反馈：电流模式直接跟随目标电流，其余模式与位置误差成正比。
    if (module.registers[kTagWorkMode] == 1) {
        module.current_raw = module.target_current_raw;
    } else {
        module.current_raw = (module.target_position_raw - module.position_raw) / 10;
    }
}

// 功能：把一帧应答放进接收队列（丢弃开关打开时不入队）。
// 输入：frame - 应答帧。输出：无；队列满时丢弃最旧的应答帧。
void RealManLoopbackTransport::pushReply(const CanFdFrame& frame) {
    if (drop_responses_) {
        return;
    }
    if (reply_count_ == kReplyQueueSize) {
        reply_head_ = (reply_head_ + 1) % kReplyQueueSize;
        --reply_count_;
    }
    replies_[reply_tail_] = frame;
    reply_tail_ = (reply_tail_ + 1) % kReplyQueueSize;
    ++reply_count_;
}

}  // namespace hal_test
