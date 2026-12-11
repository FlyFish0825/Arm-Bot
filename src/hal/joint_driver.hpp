// 单关节驱动器抽象接口（硬件抽象层的品牌无关边界）。
// 任何品牌的关节驱动器只要实现本接口，上层统一状态/指令结构与实时循环都不需要修改。
// 约定：所有接口都可能被实时线程调用，实现不得分配堆内存、不得无限阻塞。
#pragma once

#include "hal/can_transport.hpp"
#include "hal/hal_types.hpp"

#include <cstdint>

namespace arm_hal {

// 反馈帧类型：区分伺服反馈与诊断（状态）反馈，供上层决定是否结束等待。
enum class FeedbackKind : uint8_t {
    None = 0,  // 帧不属于本关节或内容非法。
    Servo,     // 伺服反馈帧（含位置/速度/电流）。
    State      // 诊断/状态反馈帧（含温度/电压，速度字段无效）。
};

// 单关节驱动器接口：阶段一的完整驱动能力 + 阶段二统一状态/指令 + 阶段三周期伺服往返。
// 实时性约束：除 initialize() 外，所有方法都在实时线程内调用，必须在有限时间内返回。
class IJointDriver {
public:
    virtual ~IJointDriver() = default;

    // 功能：建立与驱动器的通信并校验身份（ID、型号），成功后才能调用其余接口。
    // 输入：无。
    // 输出：DriverStatus::Ok 表示通信正常且身份校验通过；其余为失败原因。
    virtual DriverStatus initialize() = 0;

    // 功能：使能电机（驱动器内部闭环开始工作）。
    // 输入：无。
    // 输出：Ok 表示驱动器已确认使能；存在未清除故障时内部会先尝试复位再使能。
    // 约束：内部包含清错、切模式与回读确认，可能阻塞数十毫秒（实测约 50 ms 上限），
    //       只允许在实时循环停止时调用，不得进入控制拍。
    virtual DriverStatus enable() = 0;

    // 功能：关闭电机输出（去使能），关节靠抱闸或自由状态停住。
    // 输入：无。
    // 输出：Ok 表示去使能帧已写入总线；TransportError 表示发送失败。
    // 说明：写寄存器后立即返回，不等待应答（安全路径优先速度）；
    //       实现随后保持至少 5 ms 的协议 guard，期间发送接口跳过而不阻塞。
    virtual DriverStatus disable() = 0;

    // 功能：主动查询一次关节完整状态（非周期场景使用，周期场景请用 exchange()）。
    // 输入：无。
    // 输出：state - 成功时写入位置/速度/力矩/温度/电压/使能/故障与采样时间戳，并置 valid；
    //       返回值 - Ok / Timeout / TransportError / ProtocolError / NotInitialized。
    virtual DriverStatus readState(JointState& state) = 0;

    // 功能：下发目标位置，由驱动器位置环跟踪（非周期场景使用）。
    // 输入：position_rad - 目标位置 [rad]，关节输出端。
    // 输出：Ok 表示指令已被驱动器接受；模式不匹配或急停锁定时返回 Rejected。
    virtual DriverStatus setPosition(double position_rad) = 0;

    // 功能：下发目标速度，由驱动器速度环跟踪（非周期场景使用）。
    // 输入：velocity_rad_s - 目标角速度 [rad/s]，关节输出端。
    // 输出：Ok 表示指令已被驱动器接受；模式不匹配或急停锁定时返回 Rejected。
    virtual DriverStatus setVelocity(double velocity_rad_s) = 0;

    // 功能：下发目标力矩，由驱动器电流环输出（非周期场景使用）。
    // 输入：torque_nm - 目标力矩 [N·m]，关节输出端。
    // 输出：Ok 表示指令已被驱动器接受；驱动器不支持力矩指令时返回 Unsupported。
    virtual DriverStatus setTorque(double torque_nm) = 0;

    // ---- 工作模式管理：实时循环停止时由 HAL 统一设置驱动器闭环类型 ----

    // 功能：显式切换驱动器工作模式（同步写模式寄存器并等待应答）。
    // 输入：mode - 目标模式；Idle 表示不再下发运动指令，不改变驱动器当前闭环。
    // 输出：Ok 表示驱动器已确认切换；NotInitialized/Timeout/TransportError/ProtocolError/Rejected
    //       为失败原因。
    // 约束：本接口会同步等待写应答，只允许在实时控制循环停止时调用；
    //       循环运行期间的模式切换由伺服指令按 JointCommand.mode 自动完成，
    //       周期反馈接收始终走异步缓存零超时取帧，不得阻塞控制拍。
    virtual DriverStatus setMode(ControlMode mode) = 0;

    // 功能：查询驱动器是否支持指定控制模式，供上层在选定控制方式前做能力检查。
    // 输入：mode - 待查询模式。
    // 输出：支持返回 true；位置/速度模式对伺服驱动器应恒为 true，力矩模式取决于是否配置力矩常数。
    // 说明：只读本地配置，不产生任何通信，可在任意线程调用。
    virtual bool supportsMode(ControlMode mode) const = 0;

    // 功能：读取驱动器当前故障码。
    // 输入：无。
    // 输出：fault_code - 原始错误码（位定义见具体驱动实现）；返回值 - Ok 表示读取成功。
    virtual DriverStatus readFault(uint16_t& fault_code) = 0;

    // 功能：复位驱动器故障（清除可恢复错误）。
    // 输入：无。输出：Ok 表示驱动器已确认清除请求。
    virtual DriverStatus resetFault() = 0;

    // 功能：紧急停止：立即切断电机输出并锁定，后续运动指令一律被拒绝，直到重新 enable()。
    // 输入：无。输出：Ok 表示停止帧已写入总线；TransportError 表示发送失败。
    // 说明：立即返回、不等待应答；即使送达失败也保持本地锁定，避免继续运动。
    virtual DriverStatus emergencyStop() = 0;

    // 功能：周期伺服往返：下发一帧指令并取回同一拍的状态反馈，供实时循环使用。
    // 输入：command - 本拍关节指令（按 mode 字段选择下发位置/速度/力矩，valid 为 false 时只查询）。
    // 输出：feedback - 成功时写入本拍反馈状态并置 valid 与时间戳；
    //       返回值 - Ok / Timeout / TransportError / ProtocolError / NotInitialized。
    virtual DriverStatus exchange(const JointCommand& command, JointState& feedback) = 0;

    // ---- 批量异步通道：先全部下发，再由上层统一收帧并按 ID 分发 ----

    // 功能：非阻塞下发一帧指令，发送后立即返回，不等待任何应答。
    // 输入：command - 本拍关节指令；valid 为 false 或关节未使能时改发状态查询帧。
    // 输出：sent_motion - 可选输出：true 表示本拍发出的是伺服帧（等伺服反馈），
    //       false 表示发出的是状态查询帧（等状态反馈）；返回值 - Ok 表示已写入总线。
    // 约束：本接口绝不同步切换工作模式、绝不等待应答；指令模式与驱动器当前模式不符时
    //       降级为状态查询。工作模式必须通过 setMode() 在实时循环停止时预设。
    virtual DriverStatus sendCommand(const JointCommand& command, bool* sent_motion = nullptr) = 0;

    // 功能：解析一帧属于本关节的反馈帧。
    // 输入：frame - 总线上收到的一帧。
    // 输出：返回 Servo/State 表示属于本关节且已写入 feedback（含时间戳与 valid）；
    //       None 表示帧不属于本关节或内容非法，feedback 保持不变。
    virtual FeedbackKind parseFeedback(const CanFdFrame& frame, JointState& feedback) = 0;

    // 功能：暴露本驱动使用的传输链路，供上层做统一收帧。
    // 输入：无。输出：传输链路指针；驱动不暴露链路时返回 nullptr。
    virtual ICanFdTransport* transport() = 0;

    // ---- 诊断通道：实时线程是驱动对象的唯一调用者 ----

    // 功能：查询一次诊断数据（温度、电压等慢变量），同步等待应答。
    // 输入：无。输出：state - 温度/电压/时间戳；返回值 - Ok / Timeout 等。
    // 说明：仅用于非实时路径（实时循环必须停止）；实时循环运行期间禁止调用。
    virtual DriverStatus queryDiagnostics(JointState& state) = 0;

    // 功能：异步发起一次诊断查询：只发送查询帧，不等待应答。
    // 输入：无。输出：Ok 表示查询帧已写入总线（guard 期内跳过时也返回 Ok）；
    //       TransportError 表示发送失败。
    // 说明：应答由实时线程的接收循环按帧类型吸收；guard 期内直接跳过，不阻塞控制拍。
    virtual DriverStatus sendDiagnosticsQuery() = 0;

    // 功能：查询驱动器当前实际工作模式。
    // 输入：无。输出：驱动器反馈的工作模式（通信异常时返回最近一次已知值）。
    virtual ControlMode mode() const = 0;

    // 功能：查询本驱动实例绑定的关节编号。
    // 输入：无。输出：关节编号（总线上的模块 ID）。
    virtual uint8_t jointId() const = 0;

    // 功能：设置等待应答帧的超时时间，用于保证单次通信等待不超过实时控制周期。
    // 输入：timeout_us - 应答超时 [us]（0 表示沿用驱动自身默认值）。输出：无。
    virtual void setReplyTimeoutUs(uint32_t timeout_us) = 0;
};

}  // namespace arm_hal
