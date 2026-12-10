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
    bool elevate_process_priority = false;  // Windows 下是否提升进程优先级类。
    uint32_t max_comm_failures = 3;       // 单关节连续通信失败上限，超过判定为通信超时。
    // 是否启用批量异步通道：先向全部关节下发指令帧，再统一收帧并按 ID 分发。
    // 要求所有驱动暴露同一条传输链路；不满足时自动退回逐关节同步一问一答。
    bool batch_feedback = true;
    // 单关节单次通信的应答超时 [us]；构造时下发到各驱动，必须小于控制周期，
    // 否则单个关节超时就会吃掉整拍。0 表示沿用驱动自身默认值。
    uint32_t exchange_timeout_us = 500;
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

    // 功能：解除安全事件锁定，状态回到 Idle；调用方需在解除后重新使能关节。
    // 输入：无。输出：无。
    void clearSafetyTrip();

private:
    // 功能：实时循环入口，适配 RealtimeLoop 的回调签名。
    // 输入：user - 本 HAL 实例指针。输出：无。
    static void loopEntry(void* user);

    // 功能：单拍控制流程：安全请求 → 有效性检查 → 控制计算 → 安全约束 → 下发并取回反馈。
    // 输入：无。输出：无。
    void cycleStep();

    // 功能：对全部关节执行去使能并把安全状态置为 Fault。
    // 输入：无。输出：无。
    void tripSafety();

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
    std::atomic<bool> estop_requested_{false};  // 外部线程请求急停。
    std::atomic<bool> disable_requested_{false};  // 外部线程请求去使能。
    std::atomic<bool> external_enabled_{false};  // 是否使用外部注入指令。
    std::atomic<size_t> last_failed_joint_{kMaxJoints};  // 最近一次 enableAll() 失败的关节序号。
    uint32_t diagnostics_counter_ = 0;   // 诊断轮询计数（实时线程私有）。
    size_t diagnostics_joint_ = 0;       // 下一个要刷新诊断的关节序号（实时线程私有）。

    // 对外发布的状态与通信统计快照：实时线程是唯一写者，非实时线程读。
    struct PublishedSnapshot {
        JointState states[kMaxJoints];    // 各关节状态。
        JointCommStats comm[kMaxJoints];  // 各关节通信耗时统计。
    };
    // 外部注入指令快照：非实时线程是唯一写者，实时线程读。
    struct CommandSnapshot {
        JointCommand commands[kMaxJoints];  // 各关节指令。
    };

    mutable TripleBuffer<PublishedSnapshot> published_;  // 状态快照（无锁三缓冲）。
    TripleBuffer<CommandSnapshot> external_snapshot_;    // 外部指令快照（无锁三缓冲）。
    mutable std::mutex reader_mutex_;      // 仅串行化非实时读侧的多读者，实时线程从不获取。
    JointCommand external_cache_[kMaxJoints];  // 写者私有：保证未提供的关节保持上一次指令。
};

}  // namespace arm_hal
