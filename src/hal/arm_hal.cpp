// 机械臂硬件抽象层（HAL）门面类实现：统一读写、安全约束与实时循环单拍流程。
#include "hal/arm_hal.hpp"

#include "hal/hal_time.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace arm_hal {

namespace {

// 功能：判断指令中的三个目标值是否都是有限数（NaN/Inf 一律视为非法指令）。
// 输入：command - 待检查指令。输出：全部有限返回 true。
bool isCommandFinite(const JointCommand& command) {
    return std::isfinite(command.position) && std::isfinite(command.velocity) &&
           std::isfinite(command.torque);
}

// 功能：把数值限制在 [-limit, limit] 内；limit <= 0 表示不限制。
// 输入：value - 待限制数值；limit - 幅值上限。输出：限制后的数值。
double clampSymmetric(double value, double limit) {
    if (limit <= 0.0) {
        return value;
    }
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

// 功能：从 HAL 配置生成实时循环配置。
// 输入：config - HAL 配置。输出：对应的实时循环配置。
RealtimeLoop::Config makeLoopConfig(const ArmHalConfig& config) {
    RealtimeLoop::Config loop_config;
    loop_config.period_s = config.period_s;
    loop_config.thread_priority = config.thread_priority;
    loop_config.elevate_process_priority = config.elevate_process_priority;
    return loop_config;
}

}  // namespace

// 功能：构造 HAL 并绑定关节驱动数组；不接管驱动对象的所有权。
// 输入：config - HAL 配置；drivers - 关节驱动指针数组；count - 关节数。
// 输出：未初始化的 HAL 实例；参数非法时抛出 std::invalid_argument。
ArmHal::ArmHal(const ArmHalConfig& config, IJointDriver* const* drivers, size_t count)
    : config_(config), joint_count_(count), loop_(makeLoopConfig(config)) {
    if (drivers == nullptr || count == 0 || count > kMaxJoints) {
        throw std::invalid_argument("ArmHal: drivers must be non-null and count within 1..kMaxJoints");
    }
    for (size_t i = 0; i < count; ++i) {
        if (drivers[i] == nullptr) {
            throw std::invalid_argument("ArmHal: driver pointer must not be null");
        }
        drivers_[i] = drivers[i];
        // 把单次通信超时压到控制周期以内，避免一个关节超时吃掉整拍。
        if (config_.exchange_timeout_us > 0) {
            drivers_[i]->setReplyTimeoutUs(config_.exchange_timeout_us);
        }
    }

    // 批量异步通道：按传输链路分组；同一链路内的关节应答可以重叠返回。
    // 要求每个驱动都暴露传输链路，否则退回逐关节同步问答。
    if (config_.batch_feedback) {
        bool usable = true;
        for (size_t i = 0; i < count && usable; ++i) {
            usable = drivers_[i]->transport() != nullptr;
        }
        if (usable) {
            for (size_t i = 0; i < count; ++i) {
                ICanFdTransport* transport = drivers_[i]->transport();
                size_t group = 0;
                while (group < batch_group_count_ &&
                       batch_groups_[group].transport != transport) {
                    ++group;
                }
                if (group == batch_group_count_) {
                    batch_groups_[group].transport = transport;
                    batch_groups_[group].count = 0;
                    ++batch_group_count_;
                }
                batch_groups_[group].members[batch_groups_[group].count++] = static_cast<uint8_t>(i);
            }
            batch_enabled_ = true;
        }
    }
}

// 功能：析构 HAL；若实时循环仍在运行则先停止（不改变驱动器使能状态）。
// 输入：无。输出：无。
ArmHal::~ArmHal() {
    stop();
}

// 功能：查询参与统一管理的关节数。
// 输入：无。输出：关节数。
size_t ArmHal::jointCount() const {
    return joint_count_;
}

// 功能：按序号取回关节驱动指针，便于单关节调试。
// 输入：index - 关节序号。输出：驱动指针；越界返回 nullptr。
IJointDriver* ArmHal::driver(size_t index) const {
    return index < joint_count_ ? drivers_[index] : nullptr;
}

// 功能：初始化全部关节驱动（建立通信、校验身份）；实时循环运行时不得调用。
// 输入：无。输出：全部成功返回 Ok 并进入 Idle 状态；否则返回第一个失败关节的错误码。
DriverStatus ArmHal::initializeAll() {
    if (loop_.running()) {
        return DriverStatus::Rejected;  // 驱动对象由实时线程独占，需先停止循环。
    }
    DriverStatus first_error = DriverStatus::Ok;
    for (size_t i = 0; i < joint_count_; ++i) {
        const DriverStatus status = drivers_[i]->initialize();
        if (status != DriverStatus::Ok && first_error == DriverStatus::Ok) {
            first_error = status;
        }
    }
    if (first_error == DriverStatus::Ok) {
        safety_state_.store(SafetyState::Idle, std::memory_order_release);
    }
    return first_error;
}

// 功能：使能全部关节；实时循环运行时不得调用。
// 输入：无。
// 输出：全部成功返回 Ok 并进入 Ready 状态；任一关节失败时对全部关节回滚去使能并返回错误码。
DriverStatus ArmHal::enableAll() {
    if (loop_.running()) {
        return DriverStatus::Rejected;  // 驱动对象由实时线程独占，需先停止循环。
    }
    const SafetyState state = safety_state_.load(std::memory_order_acquire);
    if (state == SafetyState::Uninitialized) {
        return DriverStatus::NotInitialized;
    }
    if (state == SafetyState::Fault || state == SafetyState::EmergencyStop) {
        return DriverStatus::Rejected;  // 必须先 clearSafetyTrip() 解除锁定。
    }

    DriverStatus first_error = DriverStatus::Ok;
    size_t failed_joint = kMaxJoints;
    for (size_t i = 0; i < joint_count_; ++i) {
        const DriverStatus status = drivers_[i]->enable();
        if (status != DriverStatus::Ok) {
            first_error = status;
            failed_joint = i;
            break;
        }
    }

    if (first_error != DriverStatus::Ok) {
        // 回滚：已经使能的关节必须全部去使能，避免部分电机带电而安全状态却不是 Ready。
        for (size_t i = 0; i < joint_count_; ++i) {
            drivers_[i]->disable();
        }
        last_failed_joint_.store(failed_joint, std::memory_order_release);
        safety_state_.store(SafetyState::Idle, std::memory_order_release);
        return first_error;
    }

    last_failed_joint_.store(kMaxJoints, std::memory_order_release);
    safety_state_.store(SafetyState::Ready, std::memory_order_release);
    return DriverStatus::Ok;
}

// 功能：去使能全部关节（不停实时循环）；可在任意线程调用。
// 输入：无。
// 输出：实时循环运行时只登记请求并返回 Ok，由实时线程下一拍执行；否则直接执行。
DriverStatus ArmHal::disableAll() {
    if (loop_.running()) {
        // 驱动对象由实时线程独占，外部线程不能直接调用驱动接口。
        disable_requested_.store(true, std::memory_order_release);
        return DriverStatus::Ok;
    }
    DriverStatus first_error = DriverStatus::Ok;
    for (size_t i = 0; i < joint_count_; ++i) {
        const DriverStatus status = drivers_[i]->disable();
        if (status != DriverStatus::Ok && first_error == DriverStatus::Ok) {
            first_error = status;
        }
    }
    if (safety_state_.load(std::memory_order_acquire) == SafetyState::Ready) {
        safety_state_.store(SafetyState::Idle, std::memory_order_release);
    }
    return first_error;
}

// 功能：复位全部关节的驱动器故障；实时循环运行时不得调用。
// 输入：无。输出：全部成功返回 Ok；否则返回第一个失败关节的错误码。
DriverStatus ArmHal::resetFaultAll() {
    if (loop_.running()) {
        return DriverStatus::Rejected;  // 驱动对象由实时线程独占，需先停止循环。
    }
    DriverStatus first_error = DriverStatus::Ok;
    for (size_t i = 0; i < joint_count_; ++i) {
        const DriverStatus status = drivers_[i]->resetFault();
        if (status != DriverStatus::Ok && first_error == DriverStatus::Ok) {
            first_error = status;
        }
    }
    return first_error;
}

// 功能：逐关节主动查询状态（非周期场景；实时循环运行时返回 Rejected）。
// 输入：无。输出：states - 各关节状态；返回第一个失败关节的错误码。
DriverStatus ArmHal::readAll(JointState* states) {
    if (loop_.running()) {
        return DriverStatus::Rejected;  // 驱动对象由实时线程独占。
    }
    DriverStatus first_error = DriverStatus::Ok;
    for (size_t i = 0; i < joint_count_; ++i) {
        JointState state;
        const DriverStatus status = drivers_[i]->readState(state);
        if (status != DriverStatus::Ok && first_error == DriverStatus::Ok) {
            first_error = status;
        }
        states_[i] = state;
        if (states != nullptr) {
            states[i] = state;
        }
    }
    publishStates();
    return first_error;
}

// 功能：逐关节下发一帧指令并取回反馈（非周期场景；实时循环运行时返回 Rejected）。
// 输入：commands - 各关节指令。
// 输出：feedback - 可为空；返回第一个失败关节的错误码。
DriverStatus ArmHal::writeAll(const JointCommand* commands, JointState* feedback) {
    if (loop_.running()) {
        return DriverStatus::Rejected;  // 驱动对象由实时线程独占。
    }
    DriverStatus first_error = DriverStatus::Ok;
    for (size_t i = 0; i < joint_count_; ++i) {
        JointState state;
        DriverStatus status = drivers_[i]->exchange(commands[i], state);
        if (status == DriverStatus::Unsupported) {
            // 驱动器不支持该类指令（例如未配置力矩常数）：退化为只读查询。
            const JointCommand idle;
            status = drivers_[i]->exchange(idle, state);
        }
        if (status != DriverStatus::Ok && first_error == DriverStatus::Ok) {
            first_error = status;
        }
        states_[i] = state;
        if (feedback != nullptr) {
            feedback[i] = state;
        }
    }
    publishStates();
    return first_error;
}

// 功能：主动刷新一次诊断数据（温度、电压），非实时路径专用；实时循环运行时返回 Rejected。
// 输入：无。输出：states - 可为空，非空时写入各关节诊断状态；返回第一个失败关节的错误码。
DriverStatus ArmHal::refreshDiagnostics(JointState* states) {
    if (loop_.running()) {
        return DriverStatus::Rejected;  // 实时线程是驱动对象的唯一调用者。
    }
    DriverStatus first_error = DriverStatus::Ok;
    for (size_t i = 0; i < joint_count_; ++i) {
        JointState state;
        const DriverStatus status = drivers_[i]->queryDiagnostics(state);
        if (status != DriverStatus::Ok && first_error == DriverStatus::Ok) {
            first_error = status;
        }
        if (states != nullptr) {
            states[i] = state;
        }
    }
    return first_error;
}

// 功能：紧急停止全部关节；可在任意线程调用，实时循环运行时由下一拍执行。
// 输入：无。输出：无；执行后安全状态进入 EmergencyStop。
void ArmHal::emergencyStopAll() {
    if (loop_.running()) {
        // 实时线程独占驱动对象，外部线程只置请求标志，由下一拍执行急停。
        estop_requested_.store(true, std::memory_order_release);
        return;
    }
    for (size_t i = 0; i < joint_count_; ++i) {
        drivers_[i]->emergencyStop();
    }
    safety_state_.store(SafetyState::EmergencyStop, std::memory_order_release);
}

// 功能：启动实时循环；启动前先预读一次各关节状态。
// 输入：callback - 周期控制回调（可为空）；user - 回调上下文指针。
// 输出：成功返回 true；无关节或线程创建失败返回 false。
bool ArmHal::start(ArmControlCallback callback, void* user) {
    if (joint_count_ == 0) {
        return false;
    }
    callback_ = callback;
    callback_user_ = user;

    // 预读一次状态，避免首拍回调拿到全无效数据；同时清空指令、失败计数与速度历史。
    for (size_t i = 0; i < joint_count_; ++i) {
        states_[i] = JointState();
        commands_[i] = JointCommand();
        last_valid_commands_[i] = JointCommand();
        comm_failures_[i] = 0;
        prev_velocity_[i] = 0.0;
        has_prev_velocity_[i] = false;
        if (drivers_[i]->readState(states_[i]) != DriverStatus::Ok) {
            states_[i].valid = false;
        }
    }
    publishStates();

    return loop_.start(&ArmHal::loopEntry, this);
}

// 功能：停止实时循环并等待线程退出；不改变驱动器使能状态。
// 输入：无。输出：无。
void ArmHal::stop() {
    loop_.stop();
}

// 功能：查询实时循环是否正在运行。
// 输入：无。输出：运行中返回 true。
bool ArmHal::running() const {
    return loop_.running();
}

// 功能：运行时修改控制周期（频率），下一拍生效。
// 输入：period_s - 新周期 [s]。输出：成功返回 true；参数非法返回 false。
bool ArmHal::setPeriod(double period_s) {
    return loop_.setPeriod(period_s);
}

// 功能：查询当前控制周期。
// 输入：无。输出：周期 [s]。
double ArmHal::period() const {
    return loop_.period();
}

// 功能：注册“本拍全部关节数据接收完成”回调；在 start() 之前设置。
// 输入：callback - 回调函数（可为空表示注销）；user - 回调上下文指针。输出：无。
void ArmHal::setFeedbackCallback(ArmFeedbackCallback callback, void* user) {
    feedback_callback_ = callback;
    feedback_user_ = user;
}

// 功能：由外部线程注入本拍指令（无锁三缓冲，写者须为同一线程）。
// 输入：commands - 指令数组；count - 指令个数（不足 jointCount() 的部分保持上一次的值）。
// 输出：无；时间戳为 0 的指令按当前时刻补齐。
void ArmHal::setExternalCommands(const JointCommand* commands, size_t count) {
    if (commands == nullptr) {
        return;
    }
    const uint64_t now = steadyNowNs();
    const size_t n = count < joint_count_ ? count : joint_count_;
    // 写者私有缓存合并本次更新，保证未提供的关节保持上一次指令。
    for (size_t i = 0; i < n; ++i) {
        external_cache_[i] = commands[i];
        if (external_cache_[i].timestamp_ns == 0) {
            external_cache_[i].timestamp_ns = now;
        }
    }
    CommandSnapshot& snapshot = external_snapshot_.write();
    for (size_t i = 0; i < joint_count_; ++i) {
        snapshot.commands[i] = external_cache_[i];
    }
    external_snapshot_.publish();
}

// 功能：选择指令来源：true 使用外部注入指令，false 使用周期回调计算指令。
// 输入：enable - 是否使用外部指令。输出：无。
void ArmHal::useExternalCommands(bool enable) {
    external_enabled_.store(enable, std::memory_order_release);
}

// 功能：读取实时循环统计（周期抖动、超时次数、执行耗时）。
// 输入：无。输出：统计快照。
RealtimeLoop::Stats ArmHal::stats() const {
    return loop_.stats();
}

// 功能：读取指定关节的通信耗时统计。
// 输入：index - 关节序号。输出：通信耗时统计；越界返回全零统计。
JointCommStats ArmHal::commStats(size_t index) const {
    if (index >= joint_count_) {
        return JointCommStats();
    }
    std::lock_guard<std::mutex> lock(reader_mutex_);  // 仅串行化非实时读侧。
    PublishedSnapshot snapshot;
    published_.read(snapshot);
    return snapshot.comm[index];
}

// 功能：查询最近一次 enableAll() 失败的关节序号。
// 输入：无。输出：失败关节序号；没有失败记录时返回 kMaxJoints。
size_t ArmHal::lastFailedJoint() const {
    return last_failed_joint_.load(std::memory_order_acquire);
}

// 功能：读取最近一次发布的关节状态快照（可在任意线程调用，读侧无锁）。
// 输入：无。输出：states - 各关节状态；成功取得快照返回 true。
bool ArmHal::copyStates(JointState* states) const {
    if (states == nullptr) {
        return false;
    }
    std::lock_guard<std::mutex> lock(reader_mutex_);  // 仅串行化非实时读侧。
    PublishedSnapshot snapshot;
    published_.read(snapshot);
    for (size_t i = 0; i < joint_count_; ++i) {
        states[i] = snapshot.states[i];
    }
    return true;
}

// 功能：查询是否已触发安全事件。
// 输入：无。输出：处于 Fault 或 EmergencyStop 状态返回 true。
bool ArmHal::safetyTripped() const {
    const SafetyState state = safety_state_.load(std::memory_order_acquire);
    return state == SafetyState::Fault || state == SafetyState::EmergencyStop;
}

// 功能：查询安全状态机当前状态。
// 输入：无。输出：SafetyState 枚举值。
SafetyState ArmHal::safetyState() const {
    return safety_state_.load(std::memory_order_acquire);
}

// 功能：解除安全事件锁定，状态回到 Idle；调用方需在解除后重新使能关节。
// 输入：无。输出：无。
void ArmHal::clearSafetyTrip() {
    const SafetyState state = safety_state_.load(std::memory_order_acquire);
    if (state == SafetyState::Fault || state == SafetyState::EmergencyStop) {
        safety_state_.store(SafetyState::Idle, std::memory_order_release);
    }
}

// 功能：实时循环入口，适配 RealtimeLoop 的回调签名。
// 输入：user - 本 HAL 实例指针。输出：无。
void ArmHal::loopEntry(void* user) {
    static_cast<ArmHal*>(user)->cycleStep();
}

// 功能：单拍控制流程：安全请求 → 有效性检查 → 控制计算 → 安全约束 → 下发并取回反馈。
// 输入：无。输出：无。
void ArmHal::cycleStep() {
    // 1) 外部安全请求优先处理：急停与去使能。
    if (estop_requested_.exchange(false, std::memory_order_acq_rel)) {
        for (size_t i = 0; i < joint_count_; ++i) {
            drivers_[i]->emergencyStop();
        }
        safety_state_.store(SafetyState::EmergencyStop, std::memory_order_release);
    }
    if (disable_requested_.exchange(false, std::memory_order_acq_rel)) {
        for (size_t i = 0; i < joint_count_; ++i) {
            drivers_[i]->disable();
        }
        if (safety_state_.load(std::memory_order_acquire) == SafetyState::Ready) {
            safety_state_.store(SafetyState::Idle, std::memory_order_release);
        }
    }

    const uint64_t now = steadyNowNs();

    // 2) 数据有效性检查：连续通信失败、驱动器故障、状态数据过期都会触发 Fault。
    if (safety_state_.load(std::memory_order_acquire) == SafetyState::Ready) {
        for (size_t i = 0; i < joint_count_; ++i) {
            const JointState& state = states_[i];
            if (!state.valid) {
                if (comm_failures_[i] > config_.max_comm_failures) {
                    tripSafety();
                    break;
                }
                continue;
            }
            if (state.fault) {
                tripSafety();
                break;
            }
            if (config_.state_max_age_ns > 0 && now > state.timestamp_ns &&
                (now - state.timestamp_ns) > config_.state_max_age_ns) {
                tripSafety();
                break;
            }
        }
    }

    // 3) 控制计算：外部注入指令或周期回调二选一；非 Ready 状态不再计算运动指令。
    const bool motion_allowed = safety_state_.load(std::memory_order_acquire) == SafetyState::Ready;
    if (motion_allowed) {
        if (external_enabled_.load(std::memory_order_acquire)) {
            // 无锁读取外部指令快照；新数据由写者通过三缓冲发布。
            CommandSnapshot snapshot;
            external_snapshot_.read(snapshot);
            for (size_t i = 0; i < joint_count_; ++i) {
                commands_[i] = snapshot.commands[i];
            }
        } else if (callback_ != nullptr) {
            callback_(callback_user_, states_, commands_, joint_count_);
            for (size_t i = 0; i < joint_count_; ++i) {
                commands_[i].timestamp_ns = now;  // 回调内生成的指令统一打本拍时间戳。
            }
        }

        // 4) 安全约束：指令超时、数值合法性、限幅与位置边界约束。
        for (size_t i = 0; i < joint_count_; ++i) {
            applyCommandSafety(i, states_[i], now);
        }
    }

    // 4.5) 诊断查询异步发起：只发一帧、不等待，应答由本拍或后续拍的接收循环吸收。
    if (config_.diagnostics_interval_cycles > 0) {
        if (++diagnostics_counter_ >= config_.diagnostics_interval_cycles) {
            diagnostics_counter_ = 0;
            triggerOneDiagnosticsQuery();
        }
    }

    // 5) 下发指令并取回本拍反馈；非 Ready 状态强制只读，避免误发运动指令。
    if (batch_enabled_) {
        exchangeBatch();
    } else {
        exchangeSequential();
    }

    // 6) 本拍全部关节数据接收完成：先通知回调，再发布快照。
    if (feedback_callback_ != nullptr) {
        feedback_callback_(feedback_user_, states_, joint_count_);
    }
    publishStates();
}

// 功能：批量异步通道：先向全部关节下发指令帧，再按传输链路分组统一收帧。
// 输入：无。输出：无；未收到反馈的关节记为一次通信失败。
void ArmHal::exchangeBatch() {
    const bool read_only = safety_state_.load(std::memory_order_acquire) != SafetyState::Ready;

    // 5.1 全部下发：发送后不等待，让各关节的应答在总线上重叠返回。
    bool pending[kMaxJoints] = {};
    bool expect_state_reply[kMaxJoints] = {};  // 本拍发出状态查询帧的关节期望状态反馈。
    const uint64_t batch_start = steadyNowNs();
    for (size_t i = 0; i < joint_count_; ++i) {
        JointCommand command = commands_[i];
        if (read_only) {
            command.valid = false;
        }
        bool sent_motion = false;
        const DriverStatus status = drivers_[i]->sendCommand(command, &sent_motion);
        if (status == DriverStatus::Ok) {
            pending[i] = true;
            expect_state_reply[i] = !sent_motion;
        } else {
            states_[i].valid = false;
            ++comm_failures_[i];
        }
    }

    // 5.2 按链路分组收帧：同组应答重叠返回；按本拍实际发出的帧类型匹配反馈：
    //     伺服帧等伺服反馈，状态查询帧等状态反馈；未匹配的反馈只合并慢变量。
    //    每组独立使用 exchange_timeout 预算：两总线共用"整批 3 ms"会把发送耗时挤进等待预算。
    for (size_t g = 0; g < batch_group_count_; ++g) {
        const BatchGroup& group = batch_groups_[g];
        const uint64_t deadline =
            steadyNowNs() + static_cast<uint64_t>(config_.exchange_timeout_us) * 1000ULL;
        // 统计本组仍在等待的关节数。
        const auto remaining = [&pending, &group] {
            size_t count = 0;
            for (size_t m = 0; m < group.count; ++m) {
                if (pending[group.members[m]]) {
                    ++count;
                }
            }
            return count;
        };
        while (remaining() > 0) {
            const uint64_t now = steadyNowNs();
            if (now >= deadline) {
                break;
            }
            CanFdFrame frame;
            const uint32_t remain_us = static_cast<uint32_t>((deadline - now) / 1000ULL) + 1;
            if (!group.transport->receive(frame, remain_us)) {
                break;
            }
            for (size_t m = 0; m < group.count; ++m) {
                const size_t i = group.members[m];
                JointState feedback;
                const FeedbackKind kind = drivers_[i]->parseFeedback(frame, feedback);
                if (kind == FeedbackKind::None) {
                    continue;
                }
                if (kind == FeedbackKind::Servo) {
                    states_[i] = feedback;
                    if (!expect_state_reply[i] && pending[i]) {
                        pending[i] = false;
                        // 记录从批量开始到本关节伺服反馈到达的耗时。
                        const uint64_t elapsed = steadyNowNs() - batch_start;
                        JointCommStats& comm = comm_stats_[i];
                        comm.last_ns = elapsed;
                        comm.total_ns += elapsed;
                        ++comm.count;
                        if (elapsed > comm.max_ns) {
                            comm.max_ns = elapsed;
                        }
                    }
                    comm_failures_[i] = 0;
                } else {
                    if (expect_state_reply[i] && pending[i]) {
                        states_[i] = feedback;  // 本拍发的是状态查询帧：状态帧即主反馈（速度字段为 0）。
                        pending[i] = false;
                        comm_failures_[i] = 0;
                    } else {
                        // 诊断状态帧：只合并慢变量与故障位，避免覆盖伺服反馈的速度与位置。
                        states_[i].temperature = feedback.temperature;
                        states_[i].voltage = feedback.voltage;
                        states_[i].fault_code = feedback.fault_code;
                        states_[i].fault = feedback.fault;
                    }
                }
                break;
            }
        }
    }

    // 5.3 超时未收到反馈的关节记为通信失败。
    for (size_t i = 0; i < joint_count_; ++i) {
        if (pending[i]) {
            states_[i].valid = false;
            ++comm_failures_[i];
        }
    }
}

// 功能：逐关节同步一问一答（批量通道不可用时的退路）。
// 输入：无。输出：无。
void ArmHal::exchangeSequential() {
    const bool read_only = safety_state_.load(std::memory_order_acquire) != SafetyState::Ready;
    for (size_t i = 0; i < joint_count_; ++i) {
        JointCommand command = commands_[i];
        if (read_only) {
            command.valid = false;
        }
        JointState feedback;
        const uint64_t comm_start = steadyNowNs();
        DriverStatus status = drivers_[i]->exchange(command, feedback);
        if (status == DriverStatus::Unsupported) {
            const JointCommand idle;  // 不支持的指令退化为只读查询。
            status = drivers_[i]->exchange(idle, feedback);
        }
        const uint64_t comm_elapsed = steadyNowNs() - comm_start;

        // 记录单关节通信耗时，用于定位拖慢控制周期的关节。
        JointCommStats& comm = comm_stats_[i];
        comm.last_ns = comm_elapsed;
        comm.total_ns += comm_elapsed;
        ++comm.count;
        if (comm_elapsed > comm.max_ns) {
            comm.max_ns = comm_elapsed;
        }

        if (status == DriverStatus::Ok) {
            states_[i] = feedback;
            comm_failures_[i] = 0;
        } else {
            states_[i].valid = false;
            ++comm_failures_[i];
        }
    }
}

// 功能：对全部关节执行去使能并把安全状态置为 Fault。
// 输入：无。输出：无。
void ArmHal::tripSafety() {
    for (size_t i = 0; i < joint_count_; ++i) {
        drivers_[i]->disable();
        commands_[i].valid = false;
    }
    safety_state_.store(SafetyState::Fault, std::memory_order_release);
}

// 功能：对单条指令做超时检查、数值检查与限幅。
// 输入：index - 关节序号；now - 本拍时刻 [ns]。
// 输出：无；指令被修正，或按策略触发安全事件。
void ArmHal::applyCommandSafety(size_t index, const JointState& state, uint64_t now) {
    JointCommand& command = commands_[index];

    // 指令超时或目标值非法（NaN/Inf）时按策略处理。
    const bool expired = config_.command_timeout_ns > 0 && command.timestamp_ns > 0 &&
                         now > command.timestamp_ns &&
                         (now - command.timestamp_ns) > config_.command_timeout_ns;
    if (expired || !isCommandFinite(command)) {
        if (config_.timeout_policy == CommandTimeoutPolicy::Stop) {
            tripSafety();
            return;
        }
        command = last_valid_commands_[index];  // Hold：沿用上一拍有效指令。
        return;
    }

    // 按模式对当前生效的目标值做限幅。
    const JointLimits& limits = config_.limits[index];
    switch (command.mode) {
        case ControlMode::Position:
            if (command.position < limits.position_min) {
                command.position = limits.position_min;
            }
            if (command.position > limits.position_max) {
                command.position = limits.position_max;
            }
            has_prev_velocity_[index] = false;  // 离开速度模式后丢弃旧的速度历史。
            break;
        case ControlMode::Velocity: {
            double velocity = clampSymmetric(command.velocity, limits.max_velocity);
            if (limits.max_acceleration > 0.0) {
                // 加速度限幅：相邻两拍速度指令的变化量不超过 a_max·dt，避免速度指令突变。
                // 没有历史时以当前反馈速度为基准，保证循环启动或模式重入的第一拍也不会跳变。
                const double previous =
                    has_prev_velocity_[index] ? prev_velocity_[index] : state.velocity;
                const double max_delta = limits.max_acceleration * loop_.period();  // dt 取运行时周期。
                const double delta = velocity - previous;
                if (delta > max_delta) {
                    velocity = previous + max_delta;
                } else if (delta < -max_delta) {
                    velocity = previous - max_delta;
                }

                // 位置边界放在最后施加，拥有最终否决权：按“含控制延迟的制动距离”收缩速度。
                // 要求 d_min = |v|·T + v²/(2a) + margin ≤ 可用行程 d，
                // 解析解得 v_max = -aT + √(a²T² + 2a(d − margin))；
                // T = 配置链路延迟 + 状态数据年龄（都相对“实测状态时刻”计，不重复计算已测行程）。
                const double age_s =
                    now > state.timestamp_ns ? (now - state.timestamp_ns) * 1.0e-9 : 0.0;
                const double delay_s = limits.control_delay_s + age_s;
                const double max_accel = limits.max_acceleration;
                const double margin = limits.braking_margin;
                // 计算朝某个限位方向允许的最大速度；可用行程不足余量时返回 0。
                const auto safeSpeed = [max_accel, delay_s, margin](double distance) {
                    const double usable = distance - margin;
                    if (usable <= 0.0) {
                        return 0.0;
                    }
                    return -max_accel * delay_s +
                           std::sqrt(max_accel * max_accel * delay_s * delay_s +
                                     2.0 * max_accel * usable);
                };
                const double to_max = limits.position_max - state.position;
                const double to_min = state.position - limits.position_min;
                if (to_max <= 0.0) {
                    velocity = velocity > 0.0 ? 0.0 : velocity;
                } else if (velocity > 0.0) {
                    velocity = std::min(velocity, safeSpeed(to_max));
                }
                if (to_min <= 0.0) {
                    velocity = velocity < 0.0 ? 0.0 : velocity;
                } else if (velocity < 0.0) {
                    velocity = std::max(velocity, -safeSpeed(to_min));
                }
            }
            prev_velocity_[index] = velocity;
            has_prev_velocity_[index] = true;
            command.velocity = velocity;
            break;
        }
        case ControlMode::Torque:
            command.torque = clampSymmetric(command.torque, limits.max_torque);
            has_prev_velocity_[index] = false;
            break;
        case ControlMode::Idle:
            has_prev_velocity_[index] = false;
            break;
    }
    last_valid_commands_[index] = command;
}

// 功能：把实时线程内的状态快照发布给外部线程（三缓冲，无锁无等待）。
// 输入：无。输出：无。
void ArmHal::publishStates() {
    PublishedSnapshot& snapshot = published_.write();
    for (size_t i = 0; i < joint_count_; ++i) {
        snapshot.states[i] = states_[i];
        snapshot.comm[i] = comm_stats_[i];
    }
    published_.publish();
}

// 功能：异步发起一个关节的诊断查询（只发不等）。
// 输入：无。输出：无；应答由本拍或后续拍的接收循环吸收。
void ArmHal::triggerOneDiagnosticsQuery() {
    if (joint_count_ == 0) {
        return;
    }
    const size_t joint = diagnostics_joint_;
    diagnostics_joint_ = (diagnostics_joint_ + 1) % joint_count_;
    drivers_[joint]->sendDiagnosticsQuery();
}

}  // namespace arm_hal
