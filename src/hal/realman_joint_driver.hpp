// 睿尔曼（RealMan）关节模块 CANFD 驱动：把 CANFD 协议封装成统一的 IJointDriver 接口。
// 协议要点：问答式通信，指令帧 CAN-ID = 模块 ID，应答帧 CAN-ID = 模块 ID + 0x100；
// 读写通过模块内部“内存控制表”完成，基本单位为 2 字节有符号整数，所有多字节数据低位在前；
// 周期伺服使用 ID+0x200（位置）/ID+0x300（速度）/ID+0x400（电流）指令帧，
// 模块统一以 ID+0x500 的 16 字节反馈帧回应；状态查询使用 ID+0x600，回应 ID+0x700。
// 本文件把协议原始单位统一换算成 SI 单位（rad、rad/s、N·m、℃、V）后对外提供。
#pragma once

#include "hal/can_transport.hpp"
#include "hal/joint_driver.hpp"

#include <cstdint>

namespace arm_hal {

// 内存控制表索引（协议寄存器地址）。
namespace realman_reg {
inline constexpr uint8_t kSysId = 0x01;              // 驱动器 ID（改后需断电重启）。
inline constexpr uint8_t kSysModelType = 0x02;       // 驱动器型号（0x02=关节10，0x03=关节30，0x04=关节60…）。
inline constexpr uint8_t kSysFwVersion = 0x03;       // 固件版本，如 0x0102 表示 1.2。
inline constexpr uint8_t kSysError = 0x04;           // 错误代码（16 位，每位一种错误）。
inline constexpr uint8_t kSysVoltage = 0x05;         // 系统电压，单位 0.01 V。
inline constexpr uint8_t kSysTemp = 0x06;            // 系统温度，单位 0.1 ℃。
inline constexpr uint8_t kSysReductionRatio = 0x07;  // 模块减速比。
inline constexpr uint8_t kSysEnableDriver = 0x0A;    // 驱动器使能标志，1 使能 / 0 禁使能。
inline constexpr uint8_t kSysEnableOnPower = 0x0B;   // 上电自动使能标志。
inline constexpr uint8_t kSysSaveToFlash = 0x0C;     // 保存控制表到 Flash 标志（写 1 触发）。
inline constexpr uint8_t kSysSetZeroPos = 0x0E;      // 将当前位置设为零点标志（写 1 触发）。
inline constexpr uint8_t kSysClearError = 0x0F;      // 清除错误标志（写 1 触发）。
inline constexpr uint8_t kCurCurrentL = 0x10;        // 当前电流低 16 位（0x10/0x11 组成 32 位）。
inline constexpr uint8_t kCurSpeedL = 0x12;          // 当前速度低 16 位（0x12/0x13 组成 32 位）。
inline constexpr uint8_t kCurPositionL = 0x14;       // 当前位置低 16 位（0x14/0x15 组成 32 位）。
inline constexpr uint8_t kTagWorkMode = 0x30;        // 工作模式：0 开环 / 1 电流 / 2 速度 / 3 位置。
inline constexpr uint8_t kTagOpenPwm = 0x31;         // 开环模式占空比（0~100）。
inline constexpr uint8_t kTagCurrentL = 0x32;        // 目标电流低 16 位（0x32/0x33 组成 32 位）。
inline constexpr uint8_t kTagSpeedL = 0x34;          // 目标速度低 16 位（0x34/0x35 组成 32 位）。
inline constexpr uint8_t kTagPositionL = 0x36;       // 目标位置低 16 位（0x36/0x37 组成 32 位）。
inline constexpr uint8_t kIapFlag = 0x49;            // IAP 在线更新标志位，0 不更新 / 1 更新。
inline constexpr uint8_t kError = 0x78;              // 错误代码（与 0x04 同义）。
}  // namespace realman_reg

// 驱动器错误码位定义（16 位，置 1 表示对应错误发生）。
namespace realman_fault {
inline constexpr uint16_t kFocFrequencyHigh = 0x0001;    // FOC 频率过高。
inline constexpr uint16_t kOverVoltage = 0x0002;         // 过压。
inline constexpr uint16_t kUnderVoltage = 0x0004;        // 欠压。
inline constexpr uint16_t kOverTemperature = 0x0008;     // 过温。
inline constexpr uint16_t kStartupFailure = 0x0010;      // 启动过程失败（FOC 启动出错）。
inline constexpr uint16_t kEncoderError = 0x0020;        // 编码器错误。
inline constexpr uint16_t kOverCurrent = 0x0040;         // 过流。
inline constexpr uint16_t kSoftwareError = 0x0080;       // 软硬件不匹配 / 电流检测错误。
inline constexpr uint16_t kTemperatureSensorError = 0x0100;  // 温度传感器出错。
inline constexpr uint16_t kPositionLimit = 0x0200;       // 位置超限。
inline constexpr uint16_t kIllegalId = 0x0400;           // 关节 ID 非法。
inline constexpr uint16_t kTrackingError = 0x0800;       // 位置跟踪误差超限。
inline constexpr uint16_t kCurrentSensorError = 0x1000;  // 上电时电流传感器检测错误。
inline constexpr uint16_t kBrakeFailure = 0x2000;        // 抱闸失败。
inline constexpr uint16_t kPositionStep = 0x4000;        // 位置指令阶跃（目标与当前相差大于 10°）。
inline constexpr uint16_t kMultiTurnLoss = 0x8000;       // 多圈丢数。
}  // namespace realman_fault

// 帧 ID 偏移与指令码定义。
namespace realman_frame {
inline constexpr uint32_t kReplyOffset = 0x100;           // 读写指令的应答帧 ID 偏移。
inline constexpr uint32_t kPositionServoOffset = 0x200;  // 位置伺服指令帧 ID 偏移。
inline constexpr uint32_t kVelocityServoOffset = 0x300;  // 速度伺服指令帧 ID 偏移。
inline constexpr uint32_t kCurrentServoOffset = 0x400;   // 电流伺服指令帧 ID 偏移。
inline constexpr uint32_t kServoFeedbackOffset = 0x500;  // 伺服反馈帧 ID 偏移（16 字节）。
inline constexpr uint32_t kStateQueryOffset = 0x600;     // 关节状态查询指令帧 ID 偏移（0 字节）。
inline constexpr uint32_t kStateFeedbackOffset = 0x700;  // 关节状态反馈帧 ID 偏移（16 字节）。
inline constexpr uint8_t kCmdRead = 0x01;                // 读内存控制表。
inline constexpr uint8_t kCmdWrite = 0x02;               // 写内存控制表。
inline constexpr uint8_t kWriteSuccess = 0x01;           // 写应答中的成功标志。
}  // namespace realman_frame

// 单个睿尔曼关节驱动的配置参数。
struct RealManJointConfig {
    uint8_t joint_id = 1;               // 模块 ID，合法范围 0x01~0x1E（0x00 为广播，ID0 固定给接口板）。
    double torque_constant = 0.0;       // 关节输出端力矩常数 [N·m/A]；<= 0 表示该关节不支持力矩指令。
    double current_unit_a = 0.001;      // 电流寄存器单位 [A]：10/30 关节为 1 mA，60 关节为 2 mA。
    uint32_t reply_timeout_us = 500;    // 等待应答帧的超时 [us]；必须小于实时控制周期，否则单次超时就会吃掉整拍。
    int32_t expected_model_type = -1;   // 期望的驱动器型号（内存表 0x02）；< 0 表示不校验。
    // 说明：温度与电压不在伺服反馈帧里，为避免在 1 kHz 伺服路径上引入额外两次通信，
    // 周期伺服不再补查；需要时在非实时路径调用 refreshDiagnostics() 或 readState()。
};

// 睿尔曼关节模块驱动实现（单关节）。
// 线程约束：所有接口都在同一线程（实时线程）内调用，非线程安全；
// 实时性：除协议规定的等待时间外不阻塞，不分配堆内存。
class RealManJointDriver final : public IJointDriver {
public:
    // 功能：绑定一条 CANFD 传输链路与一个关节模块；不接管传输链路的所有权。
    // 输入：transport - 已打开或可打开的 CANFD 传输实现（多关节可共用同一条链路）；
    //       config    - 关节 ID、力矩常数、超时等配置。
    // 输出：未初始化的驱动实例，调用 initialize() 成功后才能使用其余接口。
    explicit RealManJointDriver(ICanFdTransport& transport, const RealManJointConfig& config);

    ~RealManJointDriver() override;

    // ---- IJointDriver 统一接口 ----
    DriverStatus initialize() override;                                    // 建立通信并校验 ID/型号。
    DriverStatus enable() override;                                        // 清错、必要时切模式后使能。
    DriverStatus disable() override;                                       // 去使能（协议要求后续指令等待 5 ms）。
    DriverStatus readState(JointState& state) override;                    // 主动查询完整状态。
    DriverStatus setPosition(double position_rad) override;                // 写目标位置寄存器（位置模式）。
    DriverStatus setVelocity(double velocity_rad_s) override;              // 写目标速度寄存器（速度模式）。
    DriverStatus setTorque(double torque_nm) override;                     // 写目标电流寄存器（电流模式）。
    DriverStatus setMode(ControlMode mode) override;                       // 显式切换工作模式（同步写 0x30）。
    bool supportsMode(ControlMode mode) const override;                    // 模式能力查询（本地判断）。
    DriverStatus readFault(uint16_t& fault_code) override;                 // 读错误代码寄存器。
    DriverStatus resetFault() override;                                    // 写清除错误标志。
    DriverStatus emergencyStop() override;                                 // 立即去使能并锁定运动指令。
    DriverStatus exchange(const JointCommand& command, JointState& feedback) override;  // 周期伺服一问一答。
    DriverStatus sendCommand(const JointCommand& command,
                             bool* sent_motion = nullptr) override;                        // 非阻塞下发。
    FeedbackKind parseFeedback(const CanFdFrame& frame, JointState& feedback) override;  // 解析本关节反馈帧。
    ICanFdTransport* transport() override;                                             // 暴露传输链路。
    DriverStatus queryDiagnostics(JointState& state) override;                         // 同步诊断查询。
    DriverStatus sendDiagnosticsQuery() override;                                      // 异步诊断查询。
    ControlMode mode() const override;                                     // 最近一次已知的驱动器工作模式。
    uint8_t jointId() const override;                                      // 本实例绑定的模块 ID。
    void setReplyTimeoutUs(uint32_t timeout_us) override;                  // 设置应答超时。

    // ---- 睿尔曼扩展接口 ----

    // 功能：把当前位置设为关节零点（数据写入 Flash，下次上电生效）。
    // 输入：无。输出：Ok 表示驱动器已接受请求。
    DriverStatus setZeroPosition();

    // 功能：把 RAM 中的控制表写入 Flash 断电保存；协议要求在去使能状态下执行，且之后等待 50 ms。
    // 输入：无。输出：Ok 表示驱动器已接受请求。
    DriverStatus saveToFlash();

    // 功能：在非实时路径上刷新温度、电压等慢变量（一次状态查询 + 一次速度寄存器读取）。
    // 输入：无。输出：state - 完整关节状态；返回值 - Ok / Timeout / ProtocolError 等。
    // 说明：不要在 1 kHz 伺服路径上调用，实时循环内请使用 exchange()。
    DriverStatus refreshDiagnostics(JointState& state);

    // 功能：读内存控制表中从 index 起的 count 个 16 位寄存器。
    // 输入：index - 起始索引；count - 寄存器个数（1~31）；values - 调用方提供的输出数组。
    // 输出：Ok 时写入 values；长度或内容不符协议时返回 ProtocolError。
    DriverStatus readRegisters(uint8_t index, uint8_t count, uint16_t* values);

    // 功能：写内存控制表中从 index 起的 count 个 16 位寄存器。
    // 输入：index - 起始索引；values - 待写入数据；count - 寄存器个数（1~31）。
    // 输出：Ok 表示驱动器返回成功标志；驱动器返回失败标志时返回 Rejected。
    DriverStatus writeRegisters(uint8_t index, const uint16_t* values, uint8_t count);

    // 功能：查询初始化阶段读到的驱动器型号。
    // 输入：无。输出：内存控制表 0x02 的原始值；未初始化时为 0。
    uint16_t modelType() const;

    // 功能：查询初始化阶段读到的固件版本。
    // 输入：无。输出：内存控制表 0x03 的原始值（如 0x0102 表示 1.2）；未初始化时为 0。
    uint16_t firmwareVersion() const;

    // 功能：查询驱动是否已完成初始化。
    // 输入：无。输出：已完成返回 true。
    bool isInitialized() const;

    // 功能：查询最近一次反馈中的使能状态。
    // 输入：无。输出：驱动器处于使能状态返回 true。
    bool isEnabled() const;

private:
    // 功能：发送一帧请求并等待指定 ID 的应答帧，丢弃总线上其他模块的报文。
    // 输入：request - 待发送帧；expected_id - 期望应答帧 ID。
    // 输出：reply - 收到的应答帧；返回值 - Ok / Timeout / TransportError。
    DriverStatus transact(const CanFdFrame& request, uint32_t expected_id, CanFdFrame& reply);

    // 功能：发送状态查询帧（ID+0x600）并解析状态反馈帧（ID+0x700），再补读速度寄存器。
    // 输入：无。输出：state - 完整关节状态；返回值 - Ok / Timeout / TransportError / ProtocolError。
    DriverStatus queryState(JointState& state);

    // 功能：发送一帧伺服指令并解析伺服反馈帧（ID+0x500）。
    // 输入：offset - 伺服指令帧 ID 偏移（0x200/0x300/0x400）；target - 目标原始值。
    // 输出：feedback - 本拍反馈状态；返回值 - Ok / Timeout / TransportError / ProtocolError。
    DriverStatus servoRoundTrip(uint32_t offset, int32_t target, JointState& feedback);

    // 功能：发送一帧写寄存器请求但不等待应答（实时安全路径专用）。
    // 输入：index - 寄存器索引；value - 16 位写入值。
    // 输出：Ok 表示帧已写入总线；TransportError 表示发送失败。
    // 说明：去使能/急停使用本接口，保证实时拍内不等待驱动器应答。
    DriverStatus sendWriteNoReply(uint8_t index, uint16_t value);

    // 功能：等待协议要求的最小指令间隔（去使能后 5 ms、存 Flash 后 50 ms）。
    // 输入：无。输出：无；仅在距离上次动作不足间隔时阻塞补足剩余时间。
    void waitGuardTime();

    ICanFdTransport& transport_;         // 共享的 CANFD 传输链路（不持有所有权）。
    RealManJointConfig config_;          // 本关节的配置参数。
    bool initialized_ = false;           // initialize() 是否已成功完成。
    bool estopped_ = false;              // 是否处于急停锁定状态（锁定期间拒绝一切运动指令）。
    bool enabled_ = false;               // 最近一次反馈中的使能状态。
    ControlMode mode_ = ControlMode::Position;  // 最近一次已知的驱动器工作模式。
    uint16_t model_type_ = 0;            // 初始化时读到的驱动器型号。
    uint16_t firmware_version_ = 0;      // 初始化时读到的固件版本。
    uint16_t fault_code_ = 0;            // 最近一次读到的错误代码。
    double temperature_c_ = 0.0;         // 温度缓存 [℃]，伺服反馈帧不含温度，需靠状态帧刷新。
    double voltage_v_ = 0.0;             // 电压缓存 [V]，同上。
    uint64_t guard_until_ns_ = 0;        // 协议等待截止时刻 [ns]，单调时钟。
};

}  // namespace arm_hal
