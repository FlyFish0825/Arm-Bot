// 机械臂硬件抽象层（HAL）门面类：把“单关节驱动 + 统一状态/指令接口 + 实时控制循环”
// 三个阶段封装成一个类。上层实时控制算法只通过本类访问硬件，不感知驱动器品牌与通信总线。
//
// 单拍控制流程（与实时循环一一对应）：
//   读取上一拍反馈 → 检查数据有效性 → 控制计算 → 检查安全约束 → 下发并取回本拍反馈 → 发布快照。
// 实时线程内不分配堆内存、不阻塞等待锁（锁竞争时沿用上一拍数据）。
#pragma once

#include "hal/joint_driver.hpp"
#include "hal/realtime_loop.hpp"
#include "hal/triple_buffer.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>

namespace arm_hal {

// HAL 支持的最大关节数：全部状态与指令缓冲都按该上限静态分配，实时线程内不分配堆内存。
inline constexpr size_t kMaxHalJoints = 16;

// 指令超时或指令数值非法时的处理策略。
enum class CommandTimeoutPolicy : uint8_t {
    Hold = 0,  // 沿用上一拍有效指令（适合短时丢包）。
    Stop = 1   // 判定为安全事件，全部关节去使能并进入只读监测模式。
};

// HAL 安全状态机：只有 Ready 状态允许下发运动指令，其余状态一律只读监测。
// 状态迁移：
//   Uninitialized --initializeAll()--> Idle --enableAll()--> Ready
//   Ready --disableAll()--> Idle
//   Ready --通信超时/驱动器故障/状态过期/指令异常--> Fault
//   任意状态 --emergencyStopAll()--> EmergencyStop
//   Fault / EmergencyStop --clearSafetyTrip()--> Idle
enum class SafetyState : uint8_t {
    Uninitialized = 0,  // 尚未初始化驱动，禁止任何指令。
    Idle,               // 已初始化但未使能，只读监测。
    Ready,              // 已使能且无安全事件，允许下发运动指令。
    Fault,              // 通信超时、驱动器故障、状态过期或指令异常，已全部去使能。
    EmergencyStop       // 急停锁定，已全部去使能，需显式解除。
};

// 安全事件原因：记录触发 Fault/急停的首个原因，供 L3 故障处理与 L4 遥测使用。
// 说明：HAL 原本只给出“是否故障”，本枚举把已有的检测分支显式化，不新增任何检测逻辑。
enum class TripReason : uint8_t {
    None = 0,             // 未发生安全事件（或已解除）。
    EmergencyStop,        // 外部急停请求。
    DriveFault,           // 驱动器反馈故障位。
    CommunicationTimeout, // 单关节连续通信失败超过阈值。
    StateStale,           // 反馈数据年龄超过配置上限。
    CommandExpired,       // 指令超时且策略为 Stop。
    CommandInvalid        // 指令含 NaN/Inf 且策略为 Stop。
};

// 安全事件信息：原因、触发关节与发生时刻。
// joint 为触发事件的关节下标；急停等非单关节事件为 kMaxHalJoints。
struct TripInfo {
    TripReason reason = TripReason::None;  // 事件原因。
    size_t joint = kMaxHalJoints;          // 触发关节下标。
    uint64_t timestamp_ns = 0;             // 事件发生时刻 [ns]，单调时钟。
};

// 功能：把安全事件原因转成可读文本，便于日志与遥测显示。
// 输入：reason - 安全事件原因。
// 输出：静态字符串指针，生命周期为整个程序，无需调用方释放。
const char* toString(TripReason reason);

// 单个关节的安全限幅，用于在指令下发前做最后一道约束。
struct JointLimits {
    double position_min = -3.14159265358979323846;  // 允许下发的最小位置 [rad]。
    double position_max = 3.14159265358979323846;   // 允许下发的最大位置 [rad]。
    double max_velocity = 3.0;                      // 允许下发的最大角速度幅值 [rad/s]。
    double max_acceleration = 0.0;                  // 允许的最大角加速度幅值 [rad/s²]，同时作为可保证的制动减速度；<= 0 表示不限制。
    // 从“检测到需要制动”到“驱动器开始减速”的最坏延迟 [s]：计算 + 通信 + 驱动器响应，不含状态数据年龄；
    // 制动约束实际使用的 T = 本值 + 实测状态年龄（now − 反馈时间戳），不会重复计算已测行程。
    double control_delay_s = 0.0;
    double braking_margin = 0.0;                    // 制动安全余量 [rad]，从可用行程中扣除。
    double max_torque = 0.0;                        // 允许下发的最大力矩幅值 [N·m]；<= 0 表示不限制。
};

// 单个关节的通信耗时统计：用于定位拖慢控制周期的关节。
struct JointCommStats {
    uint64_t last_ns = 0;   // 最近一次通信（exchange）耗时 [ns]。
    uint64_t max_ns = 0;    // 历史最大通信耗时 [ns]。
    uint64_t total_ns = 0;  // 通信耗时累计值 [ns]，用于求平均。
    uint64_t count = 0;     // 通信次数。
};

// 机械臂硬件抽象层配置。
struct ArmHalConfig {
    double period_s = 0.001;              // 初始控制周期 [s]，1 kHz 对应 0.001；运行中可用 setPeriod() 修改。
    int thread_priority = 0;              // 实时线程优先级；<= 0 表示不调整。
    int control_cpu = -1;                 // Linux：实时控制线程绑定的 CPU 核；-1 表示不绑定。
    bool elevate_process_priority = false;  // Windows 下是否提升进程优先级类。
    uint32_t max_comm_failures = 3;       // 单关节连续通信失败上限，超过判定为通信超时。
    // 是否启用批量异步通道：先向全部关节下发指令帧，再统一收帧并按 ID 分发。
    // 要求所有驱动暴露同一条传输链路；不满足时自动退回逐关节同步一问一答。
    bool batch_feedback = true;
    // 是否启用异步管线：传输层收帧线程常开，拍起点取走全部已到反馈（t 收），
    // 本拍计算并下发（t+1 用），不再在控制拍内等待应答。要求传输实现支持异步接收。
    bool pipeline_feedback = false;
    // 单关节单次通信的应答超时 [us]；构造时下发到各驱动，必须小于控制周期，
    // 否则单个关节超时就会吃掉整拍。0 表示沿用驱动自身默认值。
    uint32_t exchange_timeout_us = 500;
    // 是否有异步管线下的轴间发送错峰 [us]：0 表示同拍集中发送。
    // 多轴同拍集中查询会在关节端形成突发，实测错峰约 140 us 可消除应答丢失。
    uint32_t send_stagger_us = 0;
    uint64_t state_max_age_ns = 0;        // 状态数据最大允许年龄 [ns]；0 表示不检查。
    uint64_t command_timeout_ns = 0;      // 指令超时阈值 [ns]；0 表示关闭指令超时保护。
    CommandTimeoutPolicy timeout_policy = CommandTimeoutPolicy::Hold;  // 指令异常时的处理策略。
    // 诊断轮询间隔 [拍]：> 0 时每隔该拍数发起一次诊断查询（轮流选一个关节）。
    // 查询只发送不等待，应答由批量接收循环顺带吸收，不占用控制周期的等待预算；
    // 未启用批量通道时诊断轮询不生效；0 表示关闭。
    uint32_t diagnostics_interval_cycles = 0;
    JointLimits limits[kMaxHalJoints];   // 各关节安全限幅，下标与关节序号一致。
};

// 周期控制回调：每拍在实时线程内调用一次。
// 输入：user - 回调上下文；states - 各关节最新状态（只读）；count - 关节数。
// 输出：commands - 回调需填写本拍各关节指令（valid 为 false 表示本拍不下发运动指令）。
// 约束：回调在实时线程内执行，不得分配堆内存、不得阻塞。
using ArmControlCallback = void (*)(void* user, const JointState* states, JointCommand* commands,
                                    size_t count);

// 数据接收完成回调：本拍全部关节数据接收阶段结束后、发布快照前，在实时线程内调用一次。
// 输入：user - 回调上下文；states - 本拍各关节最新反馈（未收到反馈的关节 valid 为 false）；
//       count - 关节数。
// 输出：无。
// 约束：与周期控制回调相同——不得分配堆内存、不得阻塞；不得修改 states。
using ArmFeedbackCallback = void (*)(void* user, const JointState* states, size_t count);

// ---- 帧级数据契约：L2/L3 与 L1 之间的非阻塞接口 ----

// 非阻塞提交的统一返回码。
enum class SubmitResult : uint8_t {
    Accepted = 0,     // 已受理：指令帧写入 mailbox，或请求入队/立即执行成功。
    ReplacedPending,  // 已受理，但上一帧尚未被实时线程取走，被本帧替换（计入 dropped_commands）。
    QueueFull,        // 请求队列已满，本次提交被丢弃；调用方可稍后重试。
    NotRunning,       // 实时循环未运行，指令 mailbox 不接受提交。
    Invalid           // 序号非法、已过期、数值非法或当前安全状态不允许。
};

// 整机指令帧：按 jointCount() 有效的关节作为整体提交，避免左右臂指令来自不同控制拍。
// 约束：sequence 从 1 开始单调递增；deadline_ns 为 0 表示不检查有效期。
struct CommandFrame {
    uint64_t sequence = 0;               // 指令序号，每帧递增；0 视为非法。
    uint64_t timestamp_ns = 0;           // 生成时刻 [ns]，单调时钟。
    uint64_t deadline_ns = 0;            // 失效时刻 [ns]；到点后不再下发，0 表示不检查。
    JointCommand joints[kMaxHalJoints];  // 各关节指令；索引与 jointCount() 一致。
};

// 反馈帧：一次读取拿到整机一致快照与每关节漏帧统计。
struct FeedbackFrame {
    uint64_t snapshot_sequence = 0;       // 快照序号，每发布一次 +1。
    uint16_t valid_mask = 0;              // bit i = 关节 i 最近一次反馈有效（最多 16 轴）。
    uint64_t timestamp_ns = 0;            // 快照发布时刻 [ns]，单调时钟。
    JointState joints[kMaxHalJoints];     // 各关节状态（含 missed_cycles）。
};

// 通信诊断聚合：L1 只记录事实，不判断严重程度；是否降级/停机由 L3 决定。
struct IoDiagnostics {
    uint64_t tx_frames = 0;         // 累计发送尝试帧数（伺服/查询/寄存器写）。
    uint64_t rx_frames = 0;         // 累计解析成功的反馈帧数。
    uint64_t tx_errors = 0;         // 发送失败次数（传输错误、协议错误等）。
    uint64_t rx_timeouts = 0;       // 预期反馈未到达次数（按关节拍累计）。
    uint64_t crc_errors = 0;        // 应用层 CRC 错误数；睿尔曼协议无应用 CRC，恒为 0。
    uint64_t sequence_gaps = 0;     // 指令帧序号缺口累计。
    uint64_t dropped_commands = 0;  // 尚未被取走即被新帧替换的指令帧数。
    uint64_t expired_commands = 0;  // 因 deadline 过期被丢弃的指令帧数。
    uint64_t mode_mismatch_commands = 0;  // 指令模式与驱动器模式不符而降级为查询的关节拍数。
    uint64_t last_tx_sequence = 0;  // 最近一次实际进入下发流程的指令序号。
    uint64_t last_ack_sequence = 0; // 驱动协议确认序号；当前协议无确认，恒为 0。
    uint32_t consecutive_misses = 0;  // 读取时全部关节中的最大连续漏帧拍数。
    uint64_t rx_dropped_frames = 0;   // 传输层环形缓存丢帧数（扩展字段）。
};

// 硬件管理请求类型：L3 通过非阻塞队列提交，实时线程每拍最多执行一条。
enum class HardwareRequestKind : uint8_t {
    Enable = 0,   // 使能全部关节（仅 Idle 状态可执行；执行拍会同步等待驱动器应答）。
    Disable,      // 去使能全部关节（任意状态可执行）。
    ResetFault,   // 复位驱动器故障（仅 Idle/Fault 状态可执行）。
    SetMode       // 切换全部驱动器工作模式（仅非 Ready 状态可执行）。
};

// 单条硬件管理请求；kind 为 SetMode 时 mode 生效，其余类型忽略 mode。
struct HardwareRequest {
    HardwareRequestKind kind = HardwareRequestKind::Disable;  // 请求类型。
    ControlMode mode = ControlMode::Position;                 // 目标工作模式（仅 SetMode）。
};

// HAL 对外统一快照：一次读取同时拿到关节状态、通信统计、安全状态与发布时刻，
// 供 L4 遥测与 L3 状态机做一致性判断，避免分别调用多个接口时字段来自不同拍。
// 约束：结构体按 kMaxHalJoints 定长，只在非实时线程读取（三缓冲无锁拷贝）。
struct HalSnapshot {
    JointState states[kMaxHalJoints];         // 各关节最新状态（含 missed_cycles）。
    JointCommStats comm[kMaxHalJoints];       // 各关节通信耗时统计。
    SafetyState safety = SafetyState::Uninitialized;  // 快照发布时的安全状态。
    uint64_t timestamp_ns = 0;                // 快照发布时刻 [ns]，单调时钟。
    uint64_t snapshot_sequence = 0;           // 快照序号，每发布一次 +1。
};

// 机械臂硬件抽象层：统一管理多个关节驱动并提供 1 kHz 级实时控制循环。
class ArmHal {
public:
    // 本类支持的最大关节数。
    static constexpr size_t kMaxJoints = kMaxHalJoints;

    // 功能：构造 HAL 并绑定关节驱动数组；不接管驱动对象的所有权。
    // 输入：config - 周期、安全阈值与限幅配置；
    //       drivers - 关节驱动指针数组（元素不得为空）；count - 关节数（1~kMaxJoints）。
    // 输出：未初始化的 HAL 实例；参数非法时抛出 std::invalid_argument。
    ArmHal(const ArmHalConfig& config, IJointDriver* const* drivers, size_t count);

    // 功能：析构 HAL；若实时循环仍在运行则先停止（不改变驱动器使能状态）。
    // 输入：无。输出：无。
    ~ArmHal();

    // ---- 阶段一/二：统一驱动与统一状态指令接口 ----

    // 功能：查询参与统一管理的关节数。
    // 输入：无。输出：关节数。
    size_t jointCount() const;

    // 功能：按序号取回关节驱动指针，便于单关节调试。
    // 输入：index - 关节序号（0~jointCount()-1）。输出：驱动指针；越界返回 nullptr。
    IJointDriver* driver(size_t index) const;

    // 功能：初始化全部关节驱动（建立通信、校验身份）；实时循环运行时不得调用。
    // 输入：无。输出：全部成功返回 Ok 并进入 Idle 状态；否则返回第一个失败关节的错误码。
    DriverStatus initializeAll();

    // 功能：使能全部关节；实时循环运行时不得调用。
    // 输入：无。
    // 输出：全部成功返回 Ok 并进入 Ready 状态；任一关节失败时对全部关节执行去使能回滚，
    //       返回失败关节的错误码，失败关节序号可用 lastFailedJoint() 查询。
    DriverStatus enableAll();

    // 功能：去使能全部关节（不停实时循环）；可在任意线程调用。
    // 输入：无。
    // 输出：实时循环运行时只登记请求并返回 Ok，由实时线程在下一拍统一执行；
    //       未运行时直接执行并返回第一个失败关节的错误码。
    DriverStatus disableAll();

    // 功能：复位全部关节的驱动器故障；实时循环运行时不得调用。
    // 输入：无。输出：全部成功返回 Ok；否则返回第一个失败关节的错误码。
    DriverStatus resetFaultAll();

    // 功能：逐关节主动查询状态（非周期场景；实时循环运行时返回 Rejected）。
    // 输入：无。输出：states - 长度至少 jointCount() 的数组；返回第一个失败关节的错误码。
    DriverStatus readAll(JointState* states);

    // 功能：逐关节下发一帧指令并取回反馈（非周期场景；实时循环运行时返回 Rejected）。
    // 输入：commands - 长度至少 jointCount() 的指令数组。
    // 输出：feedback - 可为空；非空时写入各关节反馈；返回第一个失败关节的错误码。
    DriverStatus writeAll(const JointCommand* commands, JointState* feedback);

    // 功能：主动刷新一次诊断数据（温度、电压），非实时路径专用；实时循环运行时返回 Rejected。
    // 输入：无。输出：states - 可为空，非空时写入各关节诊断状态；返回第一个失败关节的错误码。
    // 说明：实时循环运行时诊断由实时线程按 diagnostics_interval_cycles 轮询并通过快照发布，
    //       非实时线程只能读取快照，不得直接操作驱动对象。
    DriverStatus refreshDiagnostics(JointState* states);

    // 功能：紧急停止全部关节；可在任意线程调用，实时循环运行时由下一拍执行。
    // 输入：无。输出：无。
    void emergencyStopAll();

    // ---- 阶段三：实时控制循环 ----

    // 功能：启动实时循环；启动前先预读一次各关节状态，避免首拍回调拿到全无效数据。
    // 输入：callback - 周期控制回调（可为空，为空时需配合 setExternalCommands 使用）；
    //       user - 回调上下文指针。
    // 输出：成功返回 true；无关节或线程创建失败返回 false。
    bool start(ArmControlCallback callback, void* user);

    // 功能：由外部时钟推进一次同步控制，复用周期回调、限幅和故障处理。
    // 输入：callback、user 为本拍回调和上下文；调用者独占 HAL，首拍前须 readAll。
    // 输出：执行一拍返回 true；实时线程运行、管线或外部指令模式、未就绪时拒绝。
    bool stepOnce(ArmControlCallback callback, void* user);

    // 功能：停止实时循环并等待线程退出；不改变驱动器使能状态。
    // 输入：无。输出：无。
    void stop();

    // 功能：查询实时循环是否正在运行。
    // 输入：无。输出：运行中返回 true。
    bool running() const;

    // 功能：运行时修改控制周期（频率），下一拍生效；批量/同步通信与安全约束同步使用新周期。
    // 输入：period_s - 新周期 [s]，须为有限正数；小于 100 us 时按 100 us 处理。
    // 输出：成功返回 true；参数非法返回 false 并保持原周期。
    bool setPeriod(double period_s);

    // 功能：查询当前控制周期。
    // 输入：无。输出：周期 [s]。
    double period() const;

    // 功能：注册“本拍全部关节数据接收完成”回调；在 start() 之前设置。
    // 输入：callback - 回调函数（可为空表示注销）；user - 回调上下文指针。
    // 输出：无。
    // 说明：回调在实时线程内、全部关节反馈接收完成后调用一次，
    //       可通过各关节 valid 字段判断本拍是否收到该关节反馈。
    void setFeedbackCallback(ArmFeedbackCallback callback, void* user);

    // 功能：由外部线程注入本拍指令（回调为空或需要外部轨迹时使用）。
    // 输入：commands - 指令数组；count - 指令个数（不足 jointCount() 的部分保持不变）。
    // 输出：无；指令时间戳为 0 时由本函数按当前时刻补齐。
    void setExternalCommands(const JointCommand* commands, size_t count);

    // 功能：选择指令来源：true 使用外部注入指令，false 使用周期回调计算指令。
    // 输入：enable - 是否使用外部指令。输出：无。
    void useExternalCommands(bool enable);

    // 功能：读取实时循环统计（周期抖动、超时次数、执行耗时）。
    // 输入：无。输出：统计快照。
    RealtimeLoop::Stats stats() const;

    // 功能：读取指定关节的通信耗时统计，用于定位拖慢控制周期的关节。
    // 输入：index - 关节序号。输出：通信耗时统计；越界返回全零统计。
    JointCommStats commStats(size_t index) const;

    // 功能：查询最近一次 enableAll() 失败的关节序号。
    // 输入：无。输出：失败关节序号；没有失败记录时返回 kMaxJoints。
    size_t lastFailedJoint() const;

    // 功能：读取最近一次发布的关节状态快照（可在任意线程调用）。
    // 输入：无。输出：states - 长度至少 jointCount() 的数组；返回是否成功取得快照。
    bool copyStates(JointState* states) const;

    // 功能：查询是否已触发安全事件（通信超时、驱动器故障、状态过期、指令异常或急停）。
    // 输入：无。输出：处于 Fault 或 EmergencyStop 状态返回 true。
    bool safetyTripped() const;

    // 功能：查询安全状态机当前状态。
    // 输入：无。输出：SafetyState 枚举值。
    SafetyState safetyState() const;

    // 功能：解除安全事件锁定，状态回到 Idle，并清除最近一次安全事件信息。
    // 输入：无。输出：无。
    void clearSafetyTrip();

    // ---- 模式管理与能力查询（面向 L2/L3 的稳定接口） ----

    // 功能：查询单个关节驱动是否支持指定控制模式。
    // 输入：index - 关节序号；mode - 待查询模式。
    // 输出：支持返回 true；序号越界或驱动不支持返回 false。只读本地配置，不产生通信。
    bool supportsMode(size_t index, ControlMode mode) const;

    // 功能：查询全部关节是否都支持指定控制模式（上层选模式前的统一能力检查）。
    // 输入：mode - 待查询模式。输出：全部支持返回 true。只读本地配置，不产生通信。
    bool supportsModeAll(ControlMode mode) const;

    // 功能：显式切换全部关节的驱动器工作模式（同步写模式寄存器并等待应答）。
    // 输入：mode - 目标模式；Idle 只表示不再下发运动指令，不改变驱动器当前闭环。
    // 输出：全部成功返回 Ok；任一关节不支持该模式时返回 Unsupported 且不写任何寄存器；
    //       否则返回第一个失败关节的错误码（已成功的关节保持新模式）。
    // 约束：同步等待应答会阻塞，只允许在实时控制循环停止时调用；
    //       循环运行中返回 Rejected，此时模式切换由伺服指令按 JointCommand.mode 自动完成，
    //       周期反馈接收始终保持异步缓存零超时取帧，不阻塞控制拍。
    DriverStatus setModeAll(ControlMode mode);

    // ---- 诊断与快照补充 ----

    // 功能：读取最近一次安全事件的原因、触发关节与发生时刻。
    // 输入：无。输出：事件信息；从未发生或已解除时 reason 为 None。
    TripInfo tripInfo() const;

    // 功能：读取统一快照（关节状态 + 通信统计 + 安全状态 + 发布时刻）。
    // 输入：无。输出：snapshot - 快照副本；成功返回 true。实时线程不参与，读取无锁无等待。
    bool copySnapshot(HalSnapshot& snapshot) const;

    // 功能：查询各传输链路累计丢帧数之和（异步接收缓存溢出等）。
    // 输入：无。输出：丢帧计数；传输层不支持统计时为 0。只读原子计数，不阻塞。
    uint64_t rxDroppedFrames() const;

    // ---- 帧级非阻塞接口（面向 L2/L3 的稳定入口） ----

    // 功能：非阻塞提交整机指令帧（单槽 mailbox，最新值优先）。
    // 输入：frame - 指令帧；sequence 必须单调递增且非 0，deadline_ns 为 0 时不做有效期检查。
    // 输出：Accepted 已受理；ReplacedPending 已受理且替换了尚未取走的旧帧；
    //       NotRunning 循环未运行；Invalid 序号/数值非法或提交时已过期。
    // 说明：本接口只写三缓冲快照并更新原子计数，不等待实时线程、不触碰驱动对象。
    SubmitResult submitCommandFrame(const CommandFrame& frame);

    // 功能：非阻塞读取最新反馈帧（含 valid_mask、snapshot_sequence 与每关节 missed_cycles）。
    // 输入：无。输出：frame - 反馈帧副本；成功返回 true。读取为三缓冲拷贝，无等待。
    bool readFeedbackFrame(FeedbackFrame& frame) const;

    // 功能：非阻塞读取通信诊断聚合（发送/接收/超时/丢帧/过期/序号缺口等）。
    // 输入：无。输出：诊断快照；只读原子计数，不等待实时线程。
    IoDiagnostics ioDiagnostics() const;

    // 功能：非阻塞提交硬件管理请求（使能/去使能/清障/切模式）。
    // 输入：request - 请求内容。
    // 输出：Accepted 已入队或已同步执行；QueueFull 队列已满；Invalid 当前状态不允许。
    // 说明：实时循环运行时只接受非阻塞的 Disable 请求（进入有界 FIFO，一拍最多执行一条）；
    //       Enable/ResetFault/SetMode 会同步等待驱动器应答，只在循环停止时直接同步执行，
    //       运行中提交返回 Invalid。这样 500 Hz 控制拍内绝不等待硬件通信。
    SubmitResult trySubmitRequest(const HardwareRequest& request);

    // 功能：查询最近一次硬件管理请求的执行结果。
    // 输入：无。输出：DriverStatus；从未执行过时返回 Ok。
    DriverStatus lastRequestStatus() const;

    // 功能：查询最近一次硬件管理请求的类型。
    // 输入：无。输出：请求类型；从未执行过时返回 Disable。
    HardwareRequestKind lastRequestKind() const;

private:
    // 功能：实时循环入口，适配 RealtimeLoop 的回调签名。
    // 输入：user - 本 HAL 实例指针。输出：无。
    static void loopEntry(void* user);

    // 功能：单拍控制流程：安全请求 → 有效性检查 → 控制计算 → 安全约束 → 下发并取回反馈。
    // 输入：callback、user 为当拍控制函数与上下文，允许空回调。输出：无。
    void cycleStep(ArmControlCallback callback, void* user);

    // 功能：对全部关节执行去使能、记录安全事件并把安全状态置为 Fault。
    // 输入：reason - 事件原因；joint - 触发关节下标（非单关节事件传 kMaxJoints）。
    // 输出：无。已有未解除的事件时保留最早记录。
    void tripSafety(TripReason reason, size_t joint);

    // 功能：记录安全事件信息（只保留首次记录）。
    // 输入：reason - 事件原因；joint - 触发关节下标。输出：无。
    void recordTrip(TripReason reason, size_t joint);

    // 功能：使能全部关节的实现体（不做实时循环运行检查，供外部线程与实时请求共用）。
    // 输入：无。输出：全部成功返回 Ok 并进入 Ready；失败时全部回滚去使能。
    DriverStatus enableAllImpl();

    // 功能：复位全部关节故障的实现体（不做实时循环运行检查）。
    // 输入：无。输出：全部成功返回 Ok；否则返回第一个失败关节的错误码。
    DriverStatus resetFaultAllImpl();

    // 功能：从请求 FIFO 取出并执行一条硬件管理请求（实时线程在拍起点调用）。
    // 输入：无。输出：无；执行结果写入 last_request_status_，失败不影响安全状态。
    // 说明：队列中只允许非阻塞请求（当前为 Disable），任何需要等应答的请求都不得入队。
    void applyOneRequest();

    // 功能：对单条指令做超时检查、数值检查与限幅。
    // 输入：index - 关节序号；state - 该关节最新反馈状态；now - 本拍时刻 [ns]。
    // 输出：无；指令被修正或按策略触发安全事件。
    void applyCommandSafety(size_t index, const JointState& state, uint64_t now);

    // 功能：把实时线程内的状态快照发布给外部线程（三缓冲，无锁无等待）。
    // 输入：无。输出：无。
    void publishStates();

    // 功能：异步发起一个关节的诊断查询（只发不等）。
    // 输入：无。输出：无；应答由本拍或后续拍的接收循环吸收。
    void triggerOneDiagnosticsQuery();

    // 功能：批量异步通道：先向全部关节下发指令帧，再按传输链路分组统一收帧。
    // 输入：无。输出：无；未收到反馈的关节记为一次通信失败。
    void exchangeBatch();

    // 功能：异步管线取帧：本拍开始前取走全部已到达反馈，更新 states_ 与新鲜度。
    // 输入：无。输出：无；本拍无新反馈的关节记为一次通信失败。
    void drainPipeline();

    // 功能：异步管线下发：按本拍指令向全部关节发帧，不等待应答。
    // 输入：tick_start - 本拍起点 [ns]，用于按槽位错峰发送。
    // 输出：无。
    void sendPipeline(uint64_t tick_start);

    // 功能：逐关节同步一问一答（批量通道不可用时的退路）。
    // 输入：无。输出：无。
    void exchangeSequential();

    ArmHalConfig config_;                 // HAL 配置（构造后不再修改）。
    size_t joint_count_ = 0;              // 参与统一管理的关节数。
    IJointDriver* drivers_[kMaxJoints] = {};  // 关节驱动指针（不持有所有权）。
    RealtimeLoop loop_;                   // 固定周期实时调度器。
    bool batch_enabled_ = false;          // 批量异步通道是否可用（构造时判定）。

    // 按传输链路分组的批量收包结构：同一链路内的应答可以重叠返回。
    struct BatchGroup {
        ICanFdTransport* transport = nullptr;  // 该组的传输链路。
        size_t count = 0;                      // 组内关节数。
        uint8_t members[kMaxJoints] = {};      // 组内关节下标。
    };
    BatchGroup batch_groups_[kMaxJoints];      // 分组表（最多每关节单独一组）。
    size_t batch_group_count_ = 0;             // 分组数。
    bool pipeline_active_ = false;             // 异步管线是否已启用（传输支持异步接收）。
    uint32_t cycle_index_ = 0;                 // 管线拍计数，每拍 +1。
    uint32_t fresh_tick_[kMaxJoints] = {};     // 各关节最近一次收到反馈的拍号。
    bool expect_state_[kMaxJoints] = {};       // 最近一次向各关节发出的是状态查询帧。

    ArmControlCallback callback_ = nullptr;  // 周期控制回调。
    void* callback_user_ = nullptr;          // 回调上下文。
    ArmFeedbackCallback feedback_callback_ = nullptr;  // 数据接收完成回调。
    void* feedback_user_ = nullptr;                    // 数据接收完成回调上下文。

    // 实时线程私有数据：循环外不得直接访问。
    JointState states_[kMaxJoints];          // 各关节最新反馈状态。
    JointCommand commands_[kMaxJoints];      // 本拍待下发指令。
    JointCommand last_valid_commands_[kMaxJoints];  // 各关节上一拍有效指令。
    uint32_t comm_failures_[kMaxJoints] = {};  // 各关节连续通信失败计数。
    JointCommStats comm_stats_[kMaxJoints];   // 各关节通信耗时统计。
    double prev_velocity_[kMaxJoints] = {};   // 各关节上一拍下发的速度指令 [rad/s]，用于加速度限幅。
    bool has_prev_velocity_[kMaxJoints] = {}; // 各关节是否已有上一拍速度指令。

    std::atomic<SafetyState> safety_state_{SafetyState::Uninitialized};  // 安全状态机当前状态。
    std::atomic<uint8_t> trip_reason_{static_cast<uint8_t>(TripReason::None)};  // 安全事件原因。
    std::atomic<size_t> trip_joint_{kMaxJoints};        // 安全事件触发关节下标。
    std::atomic<uint64_t> trip_time_ns_{0};             // 安全事件发生时刻 [ns]。
    std::atomic<bool> estop_requested_{false};  // 外部线程请求急停。
    std::atomic<bool> disable_requested_{false};  // 外部线程请求去使能。
    std::atomic<bool> external_enabled_{false};  // 是否使用外部注入指令。
    std::atomic<size_t> last_failed_joint_{kMaxJoints};  // 最近一次 enableAll() 失败的关节序号。

    // ---- 帧级接口计数（提交线程与实时线程共享，全部原子操作） ----
    std::atomic<uint64_t> pending_sequence_{0};  // 已发布但未被实时线程取走的指令序号；0 表示无。
    uint64_t external_sequence_ = 0;             // setExternalCommands 的写者私有序号。
    std::atomic<uint64_t> last_submitted_sequence_{0};  // 最近提交的指令序号。
    std::atomic<uint64_t> last_tx_sequence_{0};         // 最近进入下发流程的指令序号。
    std::atomic<uint64_t> tx_frames_{0};          // 累计发送尝试帧数。
    std::atomic<uint64_t> rx_frames_{0};          // 累计解析成功的反馈帧数。
    std::atomic<uint64_t> tx_errors_{0};          // 发送失败次数。
    std::atomic<uint64_t> rx_timeouts_{0};        // 预期反馈未到达次数（按关节拍累计）。
    std::atomic<uint64_t> protocol_errors_{0};    // 协议错误次数。
    std::atomic<uint64_t> dropped_commands_{0};   // 被新帧替换的指令帧数。
    std::atomic<uint64_t> expired_commands_{0};   // 过期丢弃的指令帧数。
    std::atomic<uint64_t> mode_mismatch_commands_{0};  // 模式不符降级为查询的关节拍数。
    std::atomic<uint64_t> sequence_gaps_{0};      // 指令序号缺口累计。
    uint64_t published_sequence_ = 0;             // 实时线程私有：快照序号。

    // ---- 硬件管理请求 FIFO（SPSC 有界队列，实时线程每拍最多执行一条） ----
    static constexpr size_t kRequestCapacity = 16;  // 队列容量（2 的幂）。
    HardwareRequest requests_[kRequestCapacity];    // 请求存储。
    std::atomic<uint32_t> request_head_{0};         // 写者位置（单调递增）。
    std::atomic<uint32_t> request_tail_{0};         // 读者位置（单调递增）。
    std::atomic<uint8_t> last_request_kind_{
        static_cast<uint8_t>(HardwareRequestKind::Disable)};  // 最近执行请求类型。
    std::atomic<uint8_t> last_request_status_{
        static_cast<uint8_t>(DriverStatus::Ok)};              // 最近请求执行结果。
    uint32_t diagnostics_counter_ = 0;   // 诊断轮询计数（实时线程私有）。
    size_t diagnostics_joint_ = 0;       // 下一个要刷新诊断的关节序号（实时线程私有）。

    // 对外发布的状态与通信统计快照：实时线程是唯一写者，非实时线程读。
    struct PublishedSnapshot {
        JointState states[kMaxJoints];    // 各关节状态（含 missed_cycles）。
        JointCommStats comm[kMaxJoints];  // 各关节通信耗时统计。
        SafetyState safety = SafetyState::Uninitialized;  // 发布时的安全状态。
        uint64_t timestamp_ns = 0;        // 快照发布时刻 [ns]。
        uint64_t sequence = 0;            // 快照序号，每发布一次 +1。
    };
    // 外部注入指令快照：非实时线程是唯一写者，实时线程读。
    struct CommandSnapshot {
        uint64_t sequence = 0;             // 指令序号（0 表示未注入过）。
        uint64_t deadline_ns = 0;          // 失效时刻 [ns]；0 表示不检查。
        JointCommand commands[kMaxJoints]; // 各关节指令。
    };

    mutable TripleBuffer<PublishedSnapshot> published_;  // 状态快照（无锁三缓冲）。
    TripleBuffer<CommandSnapshot> external_snapshot_;    // 外部指令快照（无锁三缓冲）。
    mutable std::mutex reader_mutex_;      // 仅串行化非实时读侧的多读者，实时线程从不获取。
    JointCommand external_cache_[kMaxJoints];  // 写者私有：保证未提供的关节保持上一次指令。
};

}  // namespace arm_hal
