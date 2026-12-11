// 硬件抽象层（HAL）验证测试：在环回模拟总线上核对睿尔曼 CANFD 协议打包/解析、
// 单位换算、单关节驱动接口，以及多关节统一接口与 1 kHz 实时循环的行为。
// 单位：位置 [rad]、速度 [rad/s]、力矩 [N·m]、电压 [V]、温度 [℃]、时间 [ns]/[us]。
#include "hal/arm_hal.hpp"
#include "hal/realman_joint_driver.hpp"
#include "realman_loopback_transport.hpp"

#if defined(_WIN32)
#include <windows.h>
#endif

#include <atomic>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <thread>
#include <vector>

namespace {

using arm_hal::ArmHal;
using arm_hal::ArmHalConfig;
using arm_hal::ControlMode;
using arm_hal::DriverStatus;
using arm_hal::IJointDriver;
using arm_hal::JointCommand;
using arm_hal::JointState;
using arm_hal::RealManJointConfig;
using arm_hal::RealManJointDriver;
using hal_test::RealManLoopbackTransport;

constexpr double kPi = 3.14159265358979323846;

// 全局判定：任一检查失败即整体失败。
bool g_all_ok = true;

// 功能：打印一项检查结果并累积总判定。
// 输入：name - 检查项名称；pass - 是否通过。输出：无。
void report(const char* name, bool pass) {
    std::printf("  [%s] %s\n", pass ? "通过" : "失败", name);
    g_all_ok = g_all_ok && pass;
}

// 功能：核对两个浮点数是否在容差内相等。
// 输入：actual - 实测值；expected - 期望值；tolerance - 容差。输出：是否通过。
bool isNear(double actual, double expected, double tolerance) {
    return std::abs(actual - expected) <= tolerance;
}

// 功能：轮询等待条件成立，避免用固定睡眠时长导致的偶发失败。
// 输入：predicate - 判定条件；timeout_ms - 最长等待时间 [ms]。
// 输出：条件在超时前成立返回 true；超时返回 false。
bool waitUntil(const std::function<bool()>& predicate, int timeout_ms) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (predicate()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return predicate();
}

// 功能：构造单关节驱动配置（默认关节 1、力矩常数 0.5 N·m/A）。
// 输入：joint_id - 模块 ID。输出：驱动配置。
RealManJointConfig makeConfig(uint8_t joint_id) {
    RealManJointConfig config;
    config.joint_id = joint_id;
    config.torque_constant = 0.5;  // 关节输出端力矩常数 [N·m/A]。
    config.current_unit_a = 0.001; // 电流寄存器单位 1 mA。
    config.reply_timeout_us = 5000;
    return config;
}

// 功能：核对单关节驱动的协议读写、单位换算与各功能接口。
// 输入：无。输出：全部检查通过返回 true。
bool checkSingleJointDriver() {
    std::printf("单关节驱动（睿尔曼 CANFD 协议）\n");
    RealManLoopbackTransport transport({1, 2});
    RealManJointDriver driver(transport, makeConfig(1));

    // 1. 初始化：校验 ID 与型号，并按协议清零 IAP 标志位。
    report("初始化成功", driver.initialize() == DriverStatus::Ok);
    report("读回驱动器 ID", transport.registerValue(1, arm_hal::realman_reg::kSysId) == 1);
    report("型号为关节 30", driver.modelType() == 0x03);
    report("固件版本 1.2", driver.firmwareVersion() == 0x0102);
    report("IAP 标志位已清零", transport.registerValue(1, arm_hal::realman_reg::kIapFlag) == 0);

    // 2. 型号校验：期望型号与实际不符时拒绝初始化。
    {
        RealManLoopbackTransport other_transport({1});
        RealManJointConfig config = makeConfig(1);
        config.expected_model_type = 0x04;  // 期望关节 60，实际为关节 30。
        RealManJointDriver other_driver(other_transport, config);
        report("型号不符时初始化被拒绝", other_driver.initialize() == DriverStatus::Rejected);
    }

    // 3. 总线上不存在的模块：等待应答超时。
    {
        RealManLoopbackTransport other_transport({1});
        RealManJointDriver missing_driver(other_transport, makeConfig(3));
        report("模块不存在时初始化超时", missing_driver.initialize() == DriverStatus::Timeout);
    }

    // 4. 使能前读取状态：解析位置/电压/温度与单位换算。
    transport.setPositionRaw(1, 200000);  // 20.0000°
    JointState state;
    report("读取状态成功", driver.readState(state) == DriverStatus::Ok);
    report("状态数据有效", state.valid);
    report("位置换算 20° → rad", isNear(state.position, 20.0 * kPi / 180.0, 1e-6));
    report("电压换算 48.00 V", isNear(state.voltage, 48.0, 1e-6));
    report("温度换算 35.0 ℃", isNear(state.temperature, 35.0, 1e-6));
    report("未使能时 enabled 为假", !state.enabled);
    report("无故障时 fault 为假", !state.fault);

    // 5. 使能：清错、切模式后写使能标志并回读确认。
    report("使能成功", driver.enable() == DriverStatus::Ok);
    report("驱动器使能寄存器为 1", transport.registerValue(1, arm_hal::realman_reg::kSysEnableDriver) == 1);
    report("工作模式为位置模式", transport.registerValue(1, arm_hal::realman_reg::kTagWorkMode) == 3);

    // 6. 目标位置：1° 写成 10000 个 0.0001° 单位，小端拆成两个寄存器。
    report("下发目标位置成功", driver.setPosition(1.0 * kPi / 180.0) == DriverStatus::Ok);
    report("目标位置低 16 位 = 0x2710", transport.registerValue(1, arm_hal::realman_reg::kTagPositionL) == 0x2710);
    report("目标位置高 16 位 = 0x0000", transport.registerValue(1, arm_hal::realman_reg::kTagPositionL + 1) == 0x0000);

    // 7. 目标速度：1 rad/s = 9.5493 RPM，按 0.002 RPM 分辨率换算为 4775。
    report("下发目标速度成功", driver.setVelocity(1.0) == DriverStatus::Ok);
    report("目标速度寄存器 = 4775", transport.registerValue(1, arm_hal::realman_reg::kTagSpeedL) == 4775);
    report("速度模式已切换", transport.registerValue(1, arm_hal::realman_reg::kTagWorkMode) == 2);

    // 8. 目标力矩：1 N·m / (0.5 N·m/A) = 2 A = 2000 mA。
    report("下发目标力矩成功", driver.setTorque(1.0) == DriverStatus::Ok);
    report("目标电流寄存器 = 2000", transport.registerValue(1, arm_hal::realman_reg::kTagCurrentL) == 2000);
    report("电流模式已切换", transport.registerValue(1, arm_hal::realman_reg::kTagWorkMode) == 1);

    // 9. 未配置力矩常数时力矩指令返回不支持。
    {
        RealManLoopbackTransport other_transport({1});
        RealManJointConfig config = makeConfig(1);
        config.torque_constant = 0.0;
        RealManJointDriver other_driver(other_transport, config);
        other_driver.initialize();
        other_driver.enable();
        report("无力矩常数时力矩指令不支持", other_driver.setTorque(1.0) == DriverStatus::Unsupported);
    }

    // 10. 故障读取与复位：注入过流故障后读出，再清除。
    transport.setFaultCode(1, arm_hal::realman_fault::kOverCurrent);
    uint16_t fault = 0;
    report("读取故障码成功", driver.readFault(fault) == DriverStatus::Ok);
    report("故障码为过流 0x0040", fault == arm_hal::realman_fault::kOverCurrent);
    report("复位故障成功", driver.resetFault() == DriverStatus::Ok);
    report("复位后故障码清零", driver.readFault(fault) == DriverStatus::Ok && fault == 0);

    // 11. 周期伺服往返：位置指令帧 + 反馈帧解析，位置逐拍向目标收敛。
    driver.setMode(ControlMode::Position);
    JointCommand command;
    command.mode = ControlMode::Position;
    command.position = 0.1;  // 目标 0.1 rad。
    command.valid = true;
    JointState feedback;
    DriverStatus exchange_status = DriverStatus::Ok;
    for (int i = 0; i < 40; ++i) {
        exchange_status = driver.exchange(command, feedback);
    }
    report("周期伺服往返成功", exchange_status == DriverStatus::Ok);
    report("反馈数据有效", feedback.valid);
    report("反馈位置收敛到目标附近", isNear(feedback.position, 0.1, 0.01));
    report("反馈使能状态为真", feedback.enabled);

    // 12. 通信超时：丢弃全部应答帧后读取状态应超时。
    transport.setDropResponses(true);
    report("无应答时读取状态超时", driver.readState(state) == DriverStatus::Timeout);
    transport.setDropResponses(false);

    // 13. 紧急停止：去使能并锁定运动指令，重新使能后解除锁定。
    report("紧急停止成功", driver.emergencyStop() == DriverStatus::Ok);
    report("急停后驱动器已去使能", transport.registerValue(1, arm_hal::realman_reg::kSysEnableDriver) == 0);
    report("急停后运动指令被拒绝", driver.setPosition(0.0) == DriverStatus::Rejected);
    report("重新使能解除锁定", driver.enable() == DriverStatus::Ok);
    report("解除后运动指令恢复", driver.setPosition(0.0) == DriverStatus::Ok);

    return true;
}

// 周期控制回调：每拍让全部关节跟踪 0.1 rad 的目标位置。
// 输入：user - 未使用；states - 各关节状态；commands - 待填写指令；count - 关节数。输出：无。
void positionCallback(void* user, const JointState* states, JointCommand* commands, size_t count) {
    (void)user;
    (void)states;
    for (size_t i = 0; i < count; ++i) {
        commands[i].mode = ControlMode::Position;
        commands[i].position = 0.1;
        commands[i].valid = true;
    }
}

// 功能：核对多关节统一接口、实时循环统计与安全约束。
// 输入：无。输出：全部检查通过返回 true。
bool checkArmHal() {
    std::printf("多关节统一接口与实时控制循环\n");

    RealManLoopbackTransport transport({1, 2});
    RealManJointDriver driver_a(transport, makeConfig(1));
    RealManJointDriver driver_b(transport, makeConfig(2));
    IJointDriver* drivers[2] = {&driver_a, &driver_b};

    ArmHalConfig config;
    config.period_s = 0.001;  // 1 kHz 控制周期。
    config.max_comm_failures = 3;
    config.thread_priority = 1;  // 提升实时线程优先级，减少调试构建下的系统抢占。
    ArmHal hal(config, drivers, 2);

    // 1. 统一初始化与使能。
    report("统一初始化成功", hal.initializeAll() == DriverStatus::Ok);
    report("统一使能成功", hal.enableAll() == DriverStatus::Ok);

    // 2. 统一读取：两个关节的状态都有效且单位正确。
    JointState states[2] = {};
    report("统一读取成功", hal.readAll(states) == DriverStatus::Ok);
    report("关节 1 状态有效", states[0].valid);
    report("关节 2 状态有效", states[1].valid);

    // 3. 实时循环：运行约 300 拍，检查周期抖动、执行耗时与位置收敛。
    report("实时循环启动成功", hal.start(&positionCallback, nullptr));
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    const arm_hal::RealtimeLoop::Stats stats = hal.stats();
    hal.stop();
    report("循环未运行", !hal.running());

    std::printf("    周期数 %llu，最大周期 %.1f us，最小周期 %.1f us，最大单拍耗时 %.1f us，超时 %llu 次\n",
                static_cast<unsigned long long>(stats.cycle_count),
                stats.max_period_ns / 1000.0, stats.min_period_ns / 1000.0,
                stats.max_exec_ns / 1000.0, static_cast<unsigned long long>(stats.overrun_count));
    report("周期数接近 1 kHz", stats.cycle_count > 250 && stats.cycle_count < 350);
    // 周期抖动受操作系统调度影响：这里只拦截明显的调度停顿，实时性以单拍耗时与周期数为准。
    report("最大周期未出现明显调度停顿", stats.max_period_ns < 20000000);
    // 单拍耗时预算只在 Release 下严格校验；Debug 未开优化且可能被系统抢占，只拦截明显停顿。
#if defined(NDEBUG)
    report("最大单拍耗时低于周期预算", stats.max_exec_ns < 1000000);
#else
    report("最大单拍耗时未出现明显停顿", stats.max_exec_ns < 20000000);
#endif
    report("未触发安全事件", !hal.safetyTripped());

    JointState snapshot[2] = {};
    report("读取状态快照成功", hal.copyStates(snapshot));
    report("快照中关节 1 位置收敛", isNear(snapshot[0].position, 0.1, 0.01));
    report("快照中关节 2 位置收敛", isNear(snapshot[1].position, 0.1, 0.01));

    // 4. 驱动器故障：注入故障后循环应在下一拍触发安全事件并去使能。
    hal.clearSafetyTrip();
    hal.enableAll();
    transport.setFaultCode(2, arm_hal::realman_fault::kOverTemperature);
    hal.start(&positionCallback, nullptr);
    const bool fault_tripped = waitUntil([&hal] { return hal.safetyTripped(); }, 1000);
    hal.stop();
    report("驱动器故障触发安全事件", fault_tripped);
    report("故障后关节 2 已去使能", transport.registerValue(2, arm_hal::realman_reg::kSysEnableDriver) == 0);
    transport.setFaultCode(2, 0);

    // 5. 急停请求：外部线程请求急停，下一拍执行并进入安全锁定。
    hal.clearSafetyTrip();
    hal.enableAll();
    hal.start(&positionCallback, nullptr);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    hal.emergencyStopAll();
    const bool estop_tripped = waitUntil([&hal] { return hal.safetyTripped(); }, 1000);
    hal.stop();
    report("急停请求触发安全事件", estop_tripped);
    report("急停后关节 1 已去使能", transport.registerValue(1, arm_hal::realman_reg::kSysEnableDriver) == 0);

    // 6. 指令超时保护：外部指令不再更新且策略为停机时应触发安全事件。
    {
        RealManLoopbackTransport timeout_transport({1});
        RealManJointDriver timeout_driver(timeout_transport, makeConfig(1));
        IJointDriver* timeout_drivers[1] = {&timeout_driver};
        ArmHalConfig timeout_config;
        timeout_config.period_s = 0.001;
        timeout_config.command_timeout_ns = 5ULL * 1000ULL * 1000ULL;  // 5 ms 指令超时。
        timeout_config.timeout_policy = arm_hal::CommandTimeoutPolicy::Stop;
        ArmHal timeout_hal(timeout_config, timeout_drivers, 1);
        timeout_hal.initializeAll();
        timeout_hal.enableAll();

        JointCommand external;
        external.mode = ControlMode::Position;
        external.position = 0.05;
        external.valid = true;
        timeout_hal.useExternalCommands(true);
        timeout_hal.setExternalCommands(&external, 1);

        timeout_hal.start(nullptr, nullptr);
        const bool timeout_tripped = waitUntil([&timeout_hal] { return timeout_hal.safetyTripped(); }, 1000);
        timeout_hal.stop();
        report("指令超时触发安全事件", timeout_tripped);
        report("指令超时后关节已去使能",
               timeout_transport.registerValue(1, arm_hal::realman_reg::kSysEnableDriver) == 0);
    }

    return true;
}

// 功能：核对 14 关节统一读取、统一计算、统一下发，以及状态时间戳同步。
// 输入：无。输出：全部检查通过返回 true。
bool checkFourteenJoints() {
    std::printf("14 关节统一控制与时间戳同步\n");

    constexpr size_t kJointCount = 14;
    std::vector<uint8_t> ids;
    for (uint8_t id = 1; id <= kJointCount; ++id) {
        ids.push_back(id);
    }
    RealManLoopbackTransport transport(ids);

    // 驱动对象持有传输链路引用，用 unique_ptr 固定存储，避免容器扩容时移动对象。
    std::vector<std::unique_ptr<RealManJointDriver>> storage;
    IJointDriver* drivers[kJointCount] = {};
    for (size_t i = 0; i < kJointCount; ++i) {
        storage.emplace_back(std::make_unique<RealManJointDriver>(
            transport, makeConfig(static_cast<uint8_t>(i + 1))));
        drivers[i] = storage.back().get();
    }

    ArmHalConfig config;
    config.period_s = 0.001;
    config.max_comm_failures = 3;
    ArmHal hal(config, drivers, kJointCount);

    report("14 关节统一初始化成功", hal.initializeAll() == DriverStatus::Ok);
    report("14 关节统一使能成功", hal.enableAll() == DriverStatus::Ok);
    report("使能后安全状态为 Ready", hal.safetyState() == arm_hal::SafetyState::Ready);

    // 统一读取：14 个关节状态全部有效。
    JointState states[kJointCount] = {};
    report("14 关节统一读取成功", hal.readAll(states) == DriverStatus::Ok);
    bool all_valid = true;
    for (size_t i = 0; i < kJointCount; ++i) {
        all_valid = all_valid && states[i].valid;
    }
    report("14 个关节状态全部有效", all_valid);

    // 实时循环：统一计算、统一下发，检查周期与单拍耗时。
    report("14 关节实时循环启动成功", hal.start(&positionCallback, nullptr));
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    const arm_hal::RealtimeLoop::Stats stats = hal.stats();

    std::printf("    周期数 %llu，最大周期 %.1f us，最大单拍耗时 %.1f us，超时 %llu 次\n",
                static_cast<unsigned long long>(stats.cycle_count), stats.max_period_ns / 1000.0,
                stats.max_exec_ns / 1000.0, static_cast<unsigned long long>(stats.overrun_count));
    report("14 关节周期数接近 1 kHz", stats.cycle_count > 250 && stats.cycle_count < 350);
#if defined(NDEBUG)
    report("14 关节单拍耗时低于周期预算", stats.max_exec_ns < 1000000);
#else
    report("14 关节单拍耗时未出现明显停顿", stats.max_exec_ns < 20000000);
#endif
    report("14 关节循环未触发安全事件", !hal.safetyTripped());

    // 时间戳同步：同一拍内各关节采样时刻的跨度不超过一个控制周期量级。
    JointState snapshot[kJointCount] = {};
    report("读取 14 关节状态快照成功", hal.copyStates(snapshot));
    uint64_t min_ts = snapshot[0].timestamp_ns;
    uint64_t max_ts = snapshot[0].timestamp_ns;
    bool all_converged = true;
    for (size_t i = 0; i < kJointCount; ++i) {
        min_ts = snapshot[i].timestamp_ns < min_ts ? snapshot[i].timestamp_ns : min_ts;
        max_ts = snapshot[i].timestamp_ns > max_ts ? snapshot[i].timestamp_ns : max_ts;
        all_converged = all_converged && isNear(snapshot[i].position, 0.1, 0.01);
    }
    std::printf("    同一拍状态时间戳跨度 %.1f us\n", (max_ts - min_ts) / 1000.0);
    report("同一拍时间戳跨度小于 3 ms", (max_ts - min_ts) < 3000000ULL);
    report("14 个关节位置全部收敛到目标", all_converged);

    // 时间戳单调：循环运行中间隔 20 ms 后再次读取，各关节时间戳都应前进。
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    JointState later[kJointCount] = {};
    hal.copyStates(later);
    bool monotonic = true;
    for (size_t i = 0; i < kJointCount; ++i) {
        monotonic = monotonic && later[i].timestamp_ns > snapshot[i].timestamp_ns;
    }
    report("状态时间戳单调前进", monotonic);

    hal.stop();
    return true;
}

// 功能：核对通信超时、状态过期与安全状态机的迁移规则。
// 输入：无。输出：全部检查通过返回 true。
bool checkSafetyStateMachine() {
    std::printf("通信超时、状态过期与安全状态机\n");

    // 1. 未初始化时拒绝使能，并保持 Uninitialized 状态。
    {
        RealManLoopbackTransport transport({1});
        RealManJointDriver driver(transport, makeConfig(1));
        IJointDriver* drivers[1] = {&driver};
        ArmHalConfig config;
        ArmHal hal(config, drivers, 1);
        report("初始状态为 Uninitialized", hal.safetyState() == arm_hal::SafetyState::Uninitialized);
        report("未初始化时使能被拒绝", hal.enableAll() == DriverStatus::NotInitialized);
        report("初始化后进入 Idle", hal.initializeAll() == DriverStatus::Ok &&
                                          hal.safetyState() == arm_hal::SafetyState::Idle);
        report("使能后进入 Ready", hal.enableAll() == DriverStatus::Ok &&
                                        hal.safetyState() == arm_hal::SafetyState::Ready);
        report("去使能后回到 Idle", hal.disableAll() == DriverStatus::Ok &&
                                        hal.safetyState() == arm_hal::SafetyState::Idle);
    }

    // 2. 通信超时：丢弃全部应答后连续失败超过阈值应进入 Fault 并去使能。
    {
        RealManLoopbackTransport transport({1, 2});
        RealManJointDriver driver_a(transport, makeConfig(1));
        RealManJointDriver driver_b(transport, makeConfig(2));
        IJointDriver* drivers[2] = {&driver_a, &driver_b};
        ArmHalConfig config;
        config.period_s = 0.001;
        config.max_comm_failures = 2;
        ArmHal hal(config, drivers, 2);
        hal.initializeAll();
        hal.enableAll();

        hal.start(&positionCallback, nullptr);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        transport.setDropResponses(true);
        // 每拍要等满应答超时，触发安全事件所需的拍数与机器负载有关，这里轮询等待。
        const bool comm_tripped = waitUntil([&hal] { return hal.safetyTripped(); }, 3000);
        const arm_hal::RealtimeLoop::Stats timeout_stats = hal.stats();
        hal.stop();

        std::printf("    丢应答期间周期数 %llu，最大单拍耗时 %.1f us\n",
                    static_cast<unsigned long long>(timeout_stats.cycle_count),
                    timeout_stats.max_exec_ns / 1000.0);
        report("通信超时触发安全事件", comm_tripped);
        report("通信超时后状态为 Fault", hal.safetyState() == arm_hal::SafetyState::Fault);
        report("通信超时后关节已去使能",
               transport.registerValue(1, arm_hal::realman_reg::kSysEnableDriver) == 0);
        report("锁定状态下使能被拒绝", hal.enableAll() == DriverStatus::Rejected);
        report("解除锁定后回到 Idle", (hal.clearSafetyTrip(),
                                        hal.safetyState() == arm_hal::SafetyState::Idle));
        transport.setDropResponses(false);
        report("解除后可重新使能", hal.enableAll() == DriverStatus::Ok &&
                                        hal.safetyState() == arm_hal::SafetyState::Ready);
    }

    // 3. 状态过期：反馈年龄超过阈值应进入 Fault。
    {
        RealManLoopbackTransport transport({1});
        RealManJointDriver driver(transport, makeConfig(1));
        IJointDriver* drivers[1] = {&driver};
        ArmHalConfig config;
        config.period_s = 0.001;
        config.state_max_age_ns = 100000;  // 100 us，远小于 1 ms 周期：正常反馈必然超龄。
        ArmHal hal(config, drivers, 1);
        hal.initializeAll();
        hal.enableAll();

        hal.start(&positionCallback, nullptr);
        const bool stale_tripped = waitUntil([&hal] { return hal.safetyTripped(); }, 1000);
        hal.stop();
        report("状态过期触发安全事件", stale_tripped);
        report("状态过期后状态为 Fault", hal.safetyState() == arm_hal::SafetyState::Fault);
    }

    return true;
}

// 实时线程优先级探针：在周期回调里读取当前线程优先级，用于验证优先级管理是否生效。
struct PriorityProbe {
    std::atomic<int> value{-1};  // 实时线程优先级；未采集时为 -1。
};

// 周期控制回调：首拍记录实时线程优先级，之后让关节保持当前位置指令。
// 输入：user - PriorityProbe 指针；states - 各关节状态；commands - 待填写指令；count - 关节数。输出：无。
void priorityCallback(void* user, const JointState* states, JointCommand* commands, size_t count) {
    auto* probe = static_cast<PriorityProbe*>(user);
    if (probe->value.load(std::memory_order_relaxed) < 0) {
#if defined(_WIN32)
        probe->value.store(static_cast<int>(GetThreadPriority(GetCurrentThread())),
                           std::memory_order_relaxed);
#else
        probe->value.store(0, std::memory_order_relaxed);
#endif
    }
    for (size_t i = 0; i < count; ++i) {
        commands[i].mode = ControlMode::Position;
        commands[i].position = states[i].position;
        commands[i].valid = true;
    }
}

// 功能：核对实时线程优先级管理是否生效。
// 输入：无。输出：全部检查通过返回 true。
bool checkThreadPriority() {
    std::printf("实时线程优先级管理\n");
#if !defined(_WIN32)
    std::printf("  [跳过] 当前平台仅验证 Windows 线程优先级\n");
    return true;
#else
    RealManLoopbackTransport transport({1});
    RealManJointDriver driver(transport, makeConfig(1));
    IJointDriver* drivers[1] = {&driver};

    ArmHalConfig config;
    config.period_s = 0.001;
    config.thread_priority = 1;  // 请求提升实时线程优先级。
    ArmHal hal(config, drivers, 1);
    hal.initializeAll();
    hal.enableAll();

    PriorityProbe probe;
    hal.start(&priorityCallback, &probe);
    const bool captured = waitUntil(
        [&probe] { return probe.value.load(std::memory_order_relaxed) >= 0; }, 1000);
    hal.stop();

    const int priority = probe.value.load(std::memory_order_relaxed);
    std::printf("    实时线程优先级 %d（TIME_CRITICAL = %d，普通线程 = 0）\n", priority,
                THREAD_PRIORITY_TIME_CRITICAL);
    report("实时线程优先级已采集", captured);
    report("实时线程优先级已提升到 TIME_CRITICAL", priority == THREAD_PRIORITY_TIME_CRITICAL);
    return true;
#endif
}

// 周期控制回调：每拍下发恒定 +3 rad/s 的速度指令（用于验证速度限幅与边界约束）。
// 输入：user - 未使用；states - 各关节状态；commands - 待填写指令；count - 关节数。输出：无。
void velocityCallback(void* user, const JointState* states, JointCommand* commands, size_t count) {
    (void)user;
    (void)states;
    for (size_t i = 0; i < count; ++i) {
        commands[i].mode = ControlMode::Velocity;
        commands[i].velocity = 3.0;
        commands[i].valid = true;
    }
}

// 功能：核对通信超时预算、每关节通信耗时、诊断查询路径、模式同步、线程安全与速度约束。
// 输入：无。输出：全部检查通过返回 true。
bool checkRealtimeFixes() {
    std::printf("实时性、线程安全与指令约束修复\n");

    // 1. 单次通信超时必须小于控制周期：HAL 下发的超时覆盖驱动默认值。
    {
        RealManLoopbackTransport transport({1});
        RealManJointDriver driver(transport, makeConfig(1));
        IJointDriver* drivers[1] = {&driver};
        ArmHalConfig config;
        config.period_s = 0.001;
        config.exchange_timeout_us = 500;  // 500 us < 1 ms 周期。
        ArmHal hal(config, drivers, 1);
        hal.initializeAll();
        hal.enableAll();

        transport.setDropResponses(true);
        const auto start = std::chrono::steady_clock::now();
        JointState state;
        driver.readState(state);
        const double elapsed_us =
            std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start)
                .count();
        transport.setDropResponses(false);
        std::printf("    丢弃应答时单次通信等待 %.0f us\n", elapsed_us);
        report("单次通信超时小于控制周期", elapsed_us < 1000.0);
    }

    // 2. 每关节通信耗时统计 + 周期伺服路径不再插入诊断查询。
    {
        RealManLoopbackTransport transport({1, 2});
        RealManJointDriver driver_a(transport, makeConfig(1));
        RealManJointDriver driver_b(transport, makeConfig(2));
        IJointDriver* drivers[2] = {&driver_a, &driver_b};
        ArmHalConfig config;
        config.period_s = 0.001;
        ArmHal hal(config, drivers, 2);
        hal.initializeAll();
        hal.enableAll();

        // 非实时路径：50 拍伺服往返应只发 50 帧，证明没有额外的诊断查询帧。
        JointCommand command;
        command.mode = ControlMode::Position;
        command.position = 0.05;
        command.valid = true;
        JointState feedback;
        const size_t before = transport.sentFrameCount();
        for (int i = 0; i < 50; ++i) {
            driver_a.exchange(command, feedback);
        }
        const size_t sent = transport.sentFrameCount() - before;
        report("周期伺服每拍只发一帧（无额外诊断查询）", sent == 50);

        // 实时路径：统计每关节通信耗时。
        hal.start(&positionCallback, nullptr);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        hal.stop();
        const arm_hal::JointCommStats comm = hal.commStats(0);
        std::printf("    关节 1 通信次数 %llu，最大耗时 %.1f us\n",
                    static_cast<unsigned long long>(comm.count), comm.max_ns / 1000.0);
        report("已统计每关节通信耗时", comm.count > 50 && comm.max_ns > 0);
#if defined(NDEBUG)
        report("单关节通信耗时低于周期预算", comm.max_ns < 1000000);
#else
        report("单关节通信耗时未出现明显停顿", comm.max_ns < 20000000);
#endif
    }

    // 3. 模式同步：伺服帧类型切换时先写工作模式寄存器，反馈模式与下发一致。
    {
        RealManLoopbackTransport transport({1});
        RealManJointDriver driver(transport, makeConfig(1));
        IJointDriver* drivers[1] = {&driver};
        ArmHalConfig config;
        ArmHal hal(config, drivers, 1);
        hal.initializeAll();
        hal.enableAll();
        report("使能后为位置模式", transport.registerValue(1, arm_hal::realman_reg::kTagWorkMode) == 3);

        JointCommand command;
        command.mode = ControlMode::Velocity;
        command.velocity = 0.5;
        command.valid = true;
        JointState feedback;
        const DriverStatus status = driver.exchange(command, feedback);
        report("切换模式后的伺服往返成功", status == DriverStatus::Ok);
        report("工作模式寄存器已切换到速度模式",
               transport.registerValue(1, arm_hal::realman_reg::kTagWorkMode) == 2);
        report("驱动器模式缓存已更新", driver.mode() == ControlMode::Velocity);
        report("反馈中的模式与下发一致", feedback.mode == ControlMode::Velocity);
    }

    // 4. 线程安全：实时循环运行中调用 disableAll 只能登记请求，由实时线程执行。
    {
        RealManLoopbackTransport transport({1, 2});
        RealManJointDriver driver_a(transport, makeConfig(1));
        RealManJointDriver driver_b(transport, makeConfig(2));
        IJointDriver* drivers[2] = {&driver_a, &driver_b};
        ArmHalConfig config;
        config.period_s = 0.001;
        ArmHal hal(config, drivers, 2);
        hal.initializeAll();
        hal.enableAll();
        hal.start(&positionCallback, nullptr);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));

        report("运行中调用 enableAll 被拒绝", hal.enableAll() == DriverStatus::Rejected);
        report("运行中调用 disableAll 返回已受理", hal.disableAll() == DriverStatus::Ok);
        const bool disabled = waitUntil(
            [&transport] {
                return transport.registerValue(1, arm_hal::realman_reg::kSysEnableDriver) == 0 &&
                       transport.registerValue(2, arm_hal::realman_reg::kSysEnableDriver) == 0;
            },
            1000);
        hal.stop();
        report("实时线程已执行去使能请求", disabled);
        report("去使能后安全状态回到 Idle", hal.safetyState() == arm_hal::SafetyState::Idle);
    }

    // 5. 多关节使能失败回滚：任一关节失败时全部关节去使能，并记录失败关节序号。
    {
        RealManLoopbackTransport transport({1, 2, 3});
        RealManJointDriver driver_a(transport, makeConfig(1));
        RealManJointDriver driver_b(transport, makeConfig(2));
        RealManJointDriver driver_c(transport, makeConfig(3));
        IJointDriver* drivers[3] = {&driver_a, &driver_b, &driver_c};
        ArmHalConfig config;
        ArmHal hal(config, drivers, 3);
        hal.initializeAll();

        transport.setPersistentFault(2, arm_hal::realman_fault::kOverCurrent);
        const DriverStatus status = hal.enableAll();
        report("存在不可清除故障时使能失败", status == DriverStatus::Rejected);
        report("失败关节序号正确", hal.lastFailedJoint() == 1);
        report("回滚后关节 1 已去使能",
               transport.registerValue(1, arm_hal::realman_reg::kSysEnableDriver) == 0);
        report("回滚后关节 2 已去使能",
               transport.registerValue(2, arm_hal::realman_reg::kSysEnableDriver) == 0);
        report("回滚后关节 3 已去使能",
               transport.registerValue(3, arm_hal::realman_reg::kSysEnableDriver) == 0);
        report("使能失败后安全状态为 Idle", hal.safetyState() == arm_hal::SafetyState::Idle);
    }

    // 6. 速度指令约束：加速度限幅与位置边界制动距离约束。
    {
        RealManLoopbackTransport transport({1});
        RealManJointDriver driver(transport, makeConfig(1));
        IJointDriver* drivers[1] = {&driver};
        ArmHalConfig config;
        config.period_s = 0.001;
        config.limits[0].position_min = -0.05;  // [rad]
        config.limits[0].position_max = 0.05;   // [rad]
        config.limits[0].max_velocity = 3.0;    // [rad/s]
        config.limits[0].max_acceleration = 10.0;  // [rad/s²]
        ArmHal hal(config, drivers, 1);
        hal.initializeAll();
        hal.setModeAll(ControlMode::Velocity);  // 模式必须在循环停止时预设。
        hal.enableAll();

        // 速度原始值（0.002 RPM/LSB）换算回 [rad/s]。
        const auto rawToRadPerSec = [](int32_t raw) {
            return static_cast<double>(raw) * 0.002 * (2.0 * kPi / 60.0);
        };

        // 6.1 加速度限幅：起始位置在中间，速度每拍最多增加 a_max·dt = 0.01 rad/s。
        // 睡眠时长受系统调度粒度影响，因此按实际拍数给出确定性的速度上限。
        hal.start(&velocityCallback, nullptr);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        hal.stop();
        const uint64_t cycles_early = hal.stats().cycle_count;
        const double v_early = rawToRadPerSec(transport.lastServoTargetRaw(1));
        const double cycle_bound = 0.01 * static_cast<double>(cycles_early);
        std::printf("    运行 %llu 拍后实际下发速度 %.4f rad/s（加速度上限 %.4f）\n",
                    static_cast<unsigned long long>(cycles_early), v_early, cycle_bound);
        report("速度指令受加速度限幅（未直接跳到 3 rad/s）",
               v_early <= cycle_bound + 1.0e-3 && v_early < 1.0);

        // 6.2 位置边界：把关节放到接近上限处，朝上限方向的速度应按制动距离收缩。
        transport.setPositionRaw(1, 28600);  // 2.86°，距上限 0.05 rad 仅约 4e-5 rad。
        hal.start(&velocityCallback, nullptr);
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        hal.stop();
        const double position = transport.positionRaw(1) * 1.0e-4 * kPi / 180.0;
        const double v_near_limit = rawToRadPerSec(transport.lastServoTargetRaw(1));
        const double to_max = std::max(0.0, 0.05 - position);
        const double allowed = std::sqrt(2.0 * 10.0 * to_max);
        std::printf("    接近上限时位置 %.5f rad，下发速度 %.4f rad/s，允许 %.4f rad/s\n", position,
                    v_near_limit, allowed);
        report("位置未越过上限", position <= 0.05 + 1.0e-3);
        report("接近上限时速度按制动距离受限", v_near_limit <= allowed + 1.0e-3);
    }

    return true;
}

// 功能：核对批量异步通道：先全部下发、再统一收帧按 ID 分发。
// 输入：无。输出：全部检查通过返回 true。
bool checkBatchChannel() {
    std::printf("批量异步通道（不阻塞下发 + 统一接收）\n");

    constexpr size_t kJointCount = 7;
    std::vector<uint8_t> ids;
    for (uint8_t id = 1; id <= kJointCount; ++id) {
        ids.push_back(id);
    }

    // 1. 批量模式：7 个关节统一下发后统一收帧，全部反馈有效且位置收敛。
    {
        RealManLoopbackTransport transport(ids);
        std::vector<std::unique_ptr<RealManJointDriver>> storage;
        IJointDriver* drivers[kJointCount] = {};
        for (size_t i = 0; i < kJointCount; ++i) {
            storage.emplace_back(std::make_unique<RealManJointDriver>(
                transport, makeConfig(static_cast<uint8_t>(i + 1))));
            drivers[i] = storage.back().get();
        }

        ArmHalConfig config;
        config.period_s = 0.001;
        config.batch_feedback = true;  // 默认即为 true，这里显式写出。
        ArmHal hal(config, drivers, kJointCount);
        hal.initializeAll();
        hal.enableAll();

        hal.start(&positionCallback, nullptr);
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        hal.stop();

        JointState snapshot[kJointCount] = {};
        hal.copyStates(snapshot);
        bool all_valid = true;
        bool all_converged = true;
        for (size_t i = 0; i < kJointCount; ++i) {
            all_valid = all_valid && snapshot[i].valid;
            all_converged = all_converged && isNear(snapshot[i].position, 0.1, 0.01);
        }
        report("批量模式全部关节收到反馈", all_valid);
        report("批量模式全部关节位置收敛", all_converged);
        report("批量模式未触发安全事件", !hal.safetyTripped());

        // 批量模式下每拍下发的帧数应等于关节数：一次 send 对应一帧，无额外往返。
        const size_t before = transport.sentFrameCount();
        const uint64_t cycles_before = hal.stats().cycle_count;  // 统计量是累计值，需做差。
        hal.start(&positionCallback, nullptr);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        const size_t after = transport.sentFrameCount();
        const uint64_t cycles = hal.stats().cycle_count - cycles_before;
        hal.stop();
        report("批量模式每拍下发帧数等于关节数",
               cycles > 0 && (after - before) >= cycles * kJointCount &&
                   (after - before) <= (cycles + 2) * kJointCount);
    }

    // 2. 批量模式下单个关节丢应答：只影响该关节，超过阈值后进入 Fault。
    {
        RealManLoopbackTransport transport(ids);
        std::vector<std::unique_ptr<RealManJointDriver>> storage;
        IJointDriver* drivers[kJointCount] = {};
        for (size_t i = 0; i < kJointCount; ++i) {
            storage.emplace_back(std::make_unique<RealManJointDriver>(
                transport, makeConfig(static_cast<uint8_t>(i + 1))));
            drivers[i] = storage.back().get();
        }

        ArmHalConfig config;
        config.period_s = 0.001;
        config.batch_feedback = true;
        config.max_comm_failures = 2;
        ArmHal hal(config, drivers, kJointCount);
        hal.initializeAll();
        hal.enableAll();

        hal.start(&positionCallback, nullptr);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        transport.setDropResponses(true);
        const bool tripped = waitUntil([&hal] { return hal.safetyTripped(); }, 3000);
        hal.stop();
        report("批量模式丢应答触发安全事件", tripped);
        report("批量模式丢应答后状态为 Fault",
               hal.safetyState() == arm_hal::SafetyState::Fault);
    }

    // 3. 关闭批量通道时退回逐关节同步问答，结果一致。
    {
        RealManLoopbackTransport transport({1, 2});
        RealManJointDriver driver_a(transport, makeConfig(1));
        RealManJointDriver driver_b(transport, makeConfig(2));
        IJointDriver* drivers[2] = {&driver_a, &driver_b};

        ArmHalConfig config;
        config.period_s = 0.001;
        config.batch_feedback = false;  // 强制走同步路径。
        ArmHal hal(config, drivers, 2);
        hal.initializeAll();
        hal.enableAll();

        hal.start(&positionCallback, nullptr);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        hal.stop();

        JointState snapshot[2] = {};
        hal.copyStates(snapshot);
        report("同步退路两个关节反馈有效", snapshot[0].valid && snapshot[1].valid);
        report("同步退路位置收敛",
               isNear(snapshot[0].position, 0.1, 0.01) && isNear(snapshot[1].position, 0.1, 0.01));
        report("同步退路未触发安全事件", !hal.safetyTripped());
    }

    return true;
}

// 数据接收完成回调探针：统计调用次数、数据有效性与最后一拍位置。
struct FeedbackProbe {
    std::atomic<uint64_t> count{0};        // 回调调用次数。
    std::atomic<bool> all_valid{true};     // 是否每次回调的所有关节数据都有效。
    std::atomic<double> last_position{0.0};  // 最后一次回调中关节 1 的位置 [rad]。
};

// 功能：数据接收完成回调：统计调用次数与数据有效性。
// 输入：user - FeedbackProbe 指针；states - 本拍各关节反馈；count - 关节数。输出：无。
void feedbackProbeCallback(void* user, const JointState* states, size_t count) {
    auto* probe = static_cast<FeedbackProbe*>(user);
    probe->count.fetch_add(1, std::memory_order_relaxed);
    for (size_t i = 0; i < count; ++i) {
        if (!states[i].valid) {
            probe->all_valid.store(false, std::memory_order_relaxed);
        }
    }
    if (count > 0) {
        probe->last_position.store(states[0].position, std::memory_order_relaxed);
    }
}

// 功能：核对运行时修改周期与数据接收完成回调。
// 输入：无。输出：全部检查通过返回 true。
bool checkRuntimePeriodAndFeedback() {
    std::printf("运行时周期修改与数据接收完成回调\n");

    RealManLoopbackTransport transport({1, 2});
    RealManJointDriver driver_a(transport, makeConfig(1));
    RealManJointDriver driver_b(transport, makeConfig(2));
    IJointDriver* drivers[2] = {&driver_a, &driver_b};

    ArmHalConfig config;
    config.period_s = 0.001;
    ArmHal hal(config, drivers, 2);
    hal.initializeAll();
    hal.enableAll();

    // 1. 非法周期被拒绝且不改变当前周期。
    report("setPeriod(0) 被拒绝", !hal.setPeriod(0.0));
    report("setPeriod(-1) 被拒绝", !hal.setPeriod(-1.0));
    report("非法调用后周期保持 1 ms", isNear(hal.period(), 0.001, 1e-9));

    // 2. 运行中修改周期：前半段 1 ms、后半段 2 ms，拍数应大致减半。
    FeedbackProbe probe;
    hal.setFeedbackCallback(&feedbackProbeCallback, &probe);

    hal.start(&positionCallback, nullptr);
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    const uint64_t cycles_1ms = hal.stats().cycle_count;

    report("运行中修改周期成功", hal.setPeriod(0.002));
    report("周期已更新为 2 ms", isNear(hal.period(), 0.002, 1e-9));
    const uint64_t cycles_before_2ms = hal.stats().cycle_count;

    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const uint64_t cycles_2ms = hal.stats().cycle_count - cycles_before_2ms;
    hal.stop();

    std::printf("    1 ms 段 %llu 拍，2 ms 段 %llu 拍\n",
                static_cast<unsigned long long>(cycles_1ms),
                static_cast<unsigned long long>(cycles_2ms));
    report("1 ms 段拍数符合预期", cycles_1ms > 120 && cycles_1ms < 180);
    report("2 ms 段拍数约为 1 ms 段的一半", cycles_2ms > 80 && cycles_2ms < 130);

    // 3. 数据接收完成回调：每拍调用一次，数据为当前拍反馈且有效。
    std::printf("    回调次数 %llu，最后一拍关节 1 位置 %.4f rad\n",
                static_cast<unsigned long long>(probe.count.load()), probe.last_position.load());
    report("回调次数与周期数一致",
           probe.count.load() >= hal.stats().cycle_count - 2 &&
               probe.count.load() <= hal.stats().cycle_count);
    report("回调中数据全部有效", probe.all_valid.load());
    report("回调看到的是最新反馈（位置已收敛）", probe.last_position.load() > 0.08);

    return true;
}

// 功能：核对含控制延迟的制动距离约束。
// 输入：无。输出：全部检查通过返回 true。
bool checkBrakingDelay() {
    std::printf("制动距离含控制延迟\n");

    // 1. 延迟 50 ms、制动减速度 10 rad/s²，距上限 0.01 rad：
    //    无延迟公式允许 √(2·10·0.01) ≈ 0.447 rad/s，
    //    含延迟公式允许 −10·0.05 + √(0.25 + 0.2) ≈ 0.171 rad/s。
    {
        RealManLoopbackTransport transport({1});
        RealManJointDriver driver(transport, makeConfig(1));
        IJointDriver* drivers[1] = {&driver};
        ArmHalConfig config;
        config.period_s = 0.001;
        config.limits[0].position_min = -3.0;
        config.limits[0].position_max = 0.05;
        config.limits[0].max_velocity = 3.0;
        config.limits[0].max_acceleration = 10.0;
        config.limits[0].control_delay_s = 0.05;  // 计算 + 通信 + 驱动响应 50 ms。
        ArmHal hal(config, drivers, 1);
        hal.initializeAll();
        hal.setModeAll(ControlMode::Velocity);  // 模式必须在循环停止时预设。
        hal.enableAll();

        transport.setPositionRaw(1, 22918);  // 0.04 rad，距上限 0.01 rad。
        hal.start(&velocityCallback, nullptr);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        hal.stop();

        const double applied =
            static_cast<double>(transport.lastServoTargetRaw(1)) * 0.002 * (2.0 * kPi / 60.0);
        const double position = transport.positionRaw(1) * 1.0e-4 * kPi / 180.0;
        std::printf("    下发速度 %.4f rad/s（无延迟上限 0.447，含 50 ms 延迟上限约 0.171），"
                    "位置 %.4f rad\n",
                    applied, position);
        report("含延迟制动上限生效（明显低于无延迟公式）", applied < 0.30);
        report("未越过位置上限", position <= 0.05 + 1.0e-3);

        // 2. 安全余量大于可用行程时，朝限位方向的速度必须被压到 0。
        RealManLoopbackTransport margin_transport({1});
        RealManJointDriver margin_driver(margin_transport, makeConfig(1));
        IJointDriver* margin_drivers[1] = {&margin_driver};
        ArmHalConfig margin_config;
        margin_config.period_s = 0.001;
        margin_config.limits[0].position_min = -3.0;
        margin_config.limits[0].position_max = 0.05;
        margin_config.limits[0].max_velocity = 3.0;
        margin_config.limits[0].max_acceleration = 10.0;
        margin_config.limits[0].braking_margin = 0.02;  // 余量 0.02 > 可用行程 0.01。
        ArmHal margin_hal(margin_config, margin_drivers, 1);
        margin_hal.initializeAll();
        margin_hal.setModeAll(ControlMode::Velocity);  // 模式必须在循环停止时预设。
        margin_hal.enableAll();

        margin_transport.setPositionRaw(1, 22918);  // 同样 0.04 rad。
        margin_hal.start(&velocityCallback, nullptr);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        margin_hal.stop();

        const double margin_applied = static_cast<double>(margin_transport.lastServoTargetRaw(1)) *
                                      0.002 * (2.0 * kPi / 60.0);
        std::printf("    余量 0.02 rad 时的下发速度 %.4f rad/s\n", margin_applied);
        report("余量大于可用行程时速度被压到 0", std::abs(margin_applied) < 1.0e-6);
    }

    return true;
}

// 功能：核对诊断数据的并发访问规则与三缓冲快照。
// 输入：无。输出：全部检查通过返回 true。
bool checkDiagnosticsConcurrency() {
    std::printf("诊断数据并发访问（三缓冲快照）\n");

    RealManLoopbackTransport transport({1, 2});
    RealManJointDriver driver_a(transport, makeConfig(1));
    RealManJointDriver driver_b(transport, makeConfig(2));
    IJointDriver* drivers[2] = {&driver_a, &driver_b};

    ArmHalConfig config;
    config.period_s = 0.001;
    config.diagnostics_interval_cycles = 10;  // 每 10 拍刷新一个关节，2 个关节轮询。
    ArmHal hal(config, drivers, 2);
    hal.initializeAll();
    hal.enableAll();

    // 1. 实时循环运行时，非实时线程不得直接操作驱动。
    JointState states[2] = {};
    hal.start(&positionCallback, nullptr);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    report("运行中 refreshDiagnostics 被拒绝",
           hal.refreshDiagnostics(states) == DriverStatus::Rejected);
    report("运行中 readAll 被拒绝", hal.readAll(states) == DriverStatus::Rejected);
    report("运行中 writeAll 被拒绝", hal.writeAll(nullptr, nullptr) == DriverStatus::Rejected);

    // 2. 并发读取快照：另起线程持续读取，数据应始终有限且不撕裂。
    std::atomic<bool> reader_stop{false};
    std::atomic<uint64_t> reads{0};
    std::atomic<bool> snapshot_ok{true};
    std::thread reader([&] {
        JointState snapshot[2];
        while (!reader_stop.load(std::memory_order_relaxed)) {
            if (!hal.copyStates(snapshot) ||
                (snapshot[0].valid && !std::isfinite(snapshot[0].position)) ||
                (snapshot[1].valid && !std::isfinite(snapshot[1].position)) ||
                (snapshot[0].valid && (snapshot[0].position < -0.5 || snapshot[0].position > 0.5)) ||
                (snapshot[1].valid && (snapshot[1].position < -0.5 || snapshot[1].position > 0.5))) {
                snapshot_ok.store(false, std::memory_order_relaxed);
            }
            reads.fetch_add(1, std::memory_order_relaxed);
            std::this_thread::yield();  // 自旋读取，避免 Windows 睡眠粒度把读取次数压得过少。
        }
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    reader_stop.store(true, std::memory_order_relaxed);
    reader.join();
    hal.stop();

    std::printf("    并发读取 %llu 次\n", static_cast<unsigned long long>(reads.load()));
    report("并发读取快照始终一致", snapshot_ok.load());
    report("并发读取次数足够", reads.load() > 100);

    // 3. 诊断轮询结果通过快照发布（环回模拟默认 35 ℃ / 48 V）。
    JointState snapshot[2] = {};
    hal.copyStates(snapshot);
    std::printf("    快照诊断数据：温度 %.1f/%.1f ℃，电压 %.1f/%.1f V\n", snapshot[0].temperature,
                snapshot[1].temperature, snapshot[0].voltage, snapshot[1].voltage);
    report("诊断轮询刷出温度", isNear(snapshot[0].temperature, 35.0, 0.2) &&
                                   isNear(snapshot[1].temperature, 35.0, 0.2));
    report("诊断轮询刷出电压", isNear(snapshot[0].voltage, 48.0, 0.2) &&
                                   isNear(snapshot[1].voltage, 48.0, 0.2));

    // 4. 循环停止后，非实时线程才可以直接刷新诊断。
    report("停止后 refreshDiagnostics 可用", hal.refreshDiagnostics(states) == DriverStatus::Ok);
    report("停止后诊断数据有效", isNear(states[0].voltage, 48.0, 0.2));

    // 5. 诊断应答丢失不得影响控制周期与关节通信（异步查询不等待应答）。
    {
        RealManLoopbackTransport loss_transport({1, 2});
        RealManJointDriver loss_driver_a(loss_transport, makeConfig(1));
        RealManJointDriver loss_driver_b(loss_transport, makeConfig(2));
        IJointDriver* loss_drivers[2] = {&loss_driver_a, &loss_driver_b};

        ArmHalConfig loss_config;
        loss_config.period_s = 0.001;
        loss_config.thread_priority = 1;
        loss_config.diagnostics_interval_cycles = 1;  // 每拍都发诊断查询。
        ArmHal loss_hal(loss_config, loss_drivers, 2);
        loss_hal.initializeAll();
        loss_hal.enableAll();

        loss_transport.setDropStateFeedback(true);  // 诊断应答全部丢失。
        loss_hal.start(&positionCallback, nullptr);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        const arm_hal::RealtimeLoop::Stats loss_stats = loss_hal.stats();
        const uint64_t cycles = loss_stats.cycle_count;
        const uint64_t comm_count = loss_hal.commStats(0).count;
        loss_hal.stop();

        JointState loss_snapshot[2] = {};
        loss_hal.copyStates(loss_snapshot);
        std::printf("    诊断应答丢失 100 ms：周期数 %llu，关节 1 通信次数 %llu，"
                    "最大单拍 %.1f us\n",
                    static_cast<unsigned long long>(cycles),
                    static_cast<unsigned long long>(comm_count), loss_stats.max_exec_ns / 1000.0);
        report("诊断丢应答不影响控制周期数", cycles > 80 && cycles < 120);
        report("诊断丢应答不计为关节通信失败", comm_count >= cycles - 2);
        report("诊断丢应答时关节状态仍有效",
               loss_snapshot[0].valid && loss_snapshot[1].valid);
        report("诊断丢应答不触发安全事件", !loss_hal.safetyTripped());
    }

    // 4. 两条独立链路分组批量：每个传输各 1 关节，批量通道仍可用。
    {
        RealManLoopbackTransport bus_a({1});
        RealManLoopbackTransport bus_b({2});
        RealManJointDriver driver_a(bus_a, makeConfig(1));
        RealManJointDriver driver_b(bus_b, makeConfig(2));
        IJointDriver* drivers[2] = {&driver_a, &driver_b};

        ArmHalConfig config;
        config.period_s = 0.001;
        config.batch_feedback = true;
        ArmHal hal(config, drivers, 2);
        hal.initializeAll();
        hal.enableAll();
        hal.start(&positionCallback, nullptr);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        hal.stop();

        JointState snapshot[2] = {};
        hal.copyStates(snapshot);
        report("双链路分组批量：两关节反馈有效", snapshot[0].valid && snapshot[1].valid);
        report("双链路分组批量：位置收敛",
               isNear(snapshot[0].position, 0.1, 0.01) && isNear(snapshot[1].position, 0.1, 0.01));
        report("双链路分组批量：未触发安全事件", !hal.safetyTripped());
    }

    return true;
}

// 功能：核对 L1 对外接口补充：模式能力查询、循环停止时的显式模式切换、
//       安全事件原因记录与统一快照。
// 输入：无。输出：全部检查通过返回 true。
bool checkL1Interfaces() {
    std::printf("L1 接口补充（模式管理、安全诊断、统一快照）\n");

    // 1. 模式能力查询与循环停止时的显式切换。
    {
        RealManLoopbackTransport transport({1});
        RealManJointDriver driver(transport, makeConfig(1));
        IJointDriver* drivers[1] = {&driver};
        ArmHalConfig config;
        ArmHal hal(config, drivers, 1);
        report("初始化成功", hal.initializeAll() == DriverStatus::Ok);
        report("位置/速度/力矩模式均受支持",
               hal.supportsModeAll(ControlMode::Position) &&
                   hal.supportsModeAll(ControlMode::Velocity) &&
                   hal.supportsModeAll(ControlMode::Torque));
        report("显式切换到速度模式成功",
               hal.setModeAll(ControlMode::Velocity) == DriverStatus::Ok);
        report("速度模式寄存器已写入",
               transport.registerValue(1, arm_hal::realman_reg::kTagWorkMode) == 2);
        report("切回位置模式成功",
               hal.setModeAll(ControlMode::Position) == DriverStatus::Ok &&
                   transport.registerValue(1, arm_hal::realman_reg::kTagWorkMode) == 3);
    }

    // 2. 未配置力矩常数时不支持力矩模式，切换请求被拒绝且不改动寄存器。
    {
        RealManLoopbackTransport transport({1});
        RealManJointConfig config = makeConfig(1);
        config.torque_constant = 0.0;
        RealManJointDriver driver(transport, config);
        IJointDriver* drivers[1] = {&driver};
        ArmHalConfig hal_config;
        ArmHal hal(hal_config, drivers, 1);
        hal.initializeAll();
        report("无力矩常数时不支持力矩模式", !hal.supportsModeAll(ControlMode::Torque));
        report("切换到不支持的模式被拒绝",
               hal.setModeAll(ControlMode::Torque) == DriverStatus::Unsupported);
        report("模式寄存器保持位置模式",
               transport.registerValue(1, arm_hal::realman_reg::kTagWorkMode) == 3);
    }

    // 3. 实时循环运行中拒绝显式模式切换（同步应答会阻塞控制拍）。
    {
        RealManLoopbackTransport transport({1});
        RealManJointDriver driver(transport, makeConfig(1));
        IJointDriver* drivers[1] = {&driver};
        ArmHalConfig config;
        config.period_s = 0.001;
        ArmHal hal(config, drivers, 1);
        hal.initializeAll();
        hal.enableAll();
        hal.start(&positionCallback, nullptr);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        report("运行中显式模式切换被拒绝",
               hal.setModeAll(ControlMode::Torque) == DriverStatus::Rejected);
        hal.stop();
    }

    // 4. 安全事件原因记录：驱动器故障与解除后的清零。
    {
        RealManLoopbackTransport transport({1, 2});
        RealManJointDriver driver_a(transport, makeConfig(1));
        RealManJointDriver driver_b(transport, makeConfig(2));
        IJointDriver* drivers[2] = {&driver_a, &driver_b};
        ArmHalConfig config;
        config.period_s = 0.001;
        ArmHal hal(config, drivers, 2);
        hal.initializeAll();
        hal.enableAll();
        hal.start(&positionCallback, nullptr);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        transport.setFaultCode(2, arm_hal::realman_fault::kOverTemperature);
        const bool fault_tripped = waitUntil([&hal] { return hal.safetyTripped(); }, 1000);
        hal.stop();
        const arm_hal::TripInfo info = hal.tripInfo();
        std::printf("    事件原因 %s，触发关节 %llu，时刻 %llu ns\n", arm_hal::toString(info.reason),
                    static_cast<unsigned long long>(info.joint),
                    static_cast<unsigned long long>(info.timestamp_ns));
        report("驱动器故障记录为 DriveFault",
               fault_tripped && info.reason == arm_hal::TripReason::DriveFault);
        report("事件记录触发关节下标", info.joint == 1);
        report("事件记录发生时刻", info.timestamp_ns > 0);
        hal.clearSafetyTrip();
        report("解除后事件信息清零", hal.tripInfo().reason == arm_hal::TripReason::None);
        transport.setFaultCode(2, 0);
    }

    // 5. 统一快照：状态、通信统计、安全状态与发布时刻一次取回。
    {
        RealManLoopbackTransport transport({1});
        RealManJointDriver driver(transport, makeConfig(1));
        IJointDriver* drivers[1] = {&driver};
        ArmHalConfig config;
        ArmHal hal(config, drivers, 1);
        hal.initializeAll();
        hal.enableAll();
        JointState states[1] = {};
        hal.readAll(states);
        arm_hal::HalSnapshot snapshot;
        report("统一快照读取成功", hal.copySnapshot(snapshot));
        report("快照含安全状态", snapshot.safety == hal.safetyState());
        report("快照带发布时刻", snapshot.timestamp_ns > 0);
        report("快照状态有效", snapshot.states[0].valid);
        report("丢帧统计可读取", hal.rxDroppedFrames() == 0);
    }

    return true;
}

// 功能：核对帧级非阻塞接口：指令帧序号/有效期、反馈帧漏帧统计、诊断聚合与请求队列。
// 输入：无。输出：全部检查通过返回 true。
bool checkFrameAndRequestInterfaces() {
    std::printf("帧级接口与硬件请求队列\n");

    // 1. 指令帧：运行前拒绝、序号校验、过期拒绝与下发计数。
    {
        RealManLoopbackTransport transport({1});
        RealManJointDriver driver(transport, makeConfig(1));
        IJointDriver* drivers[1] = {&driver};
        ArmHalConfig config;
        config.period_s = 0.002;
        ArmHal hal(config, drivers, 1);
        hal.initializeAll();
        hal.enableAll();
        hal.useExternalCommands(true);

        arm_hal::CommandFrame frame;
        frame.sequence = 1;
        frame.joints[0].mode = ControlMode::Position;
        frame.joints[0].position = 0.05;
        frame.joints[0].valid = true;

        report("未运行时提交指令帧被拒绝",
               hal.submitCommandFrame(frame) == arm_hal::SubmitResult::NotRunning);
        hal.start(nullptr, nullptr);
        report("序号为 0 的指令帧被拒绝",
               hal.submitCommandFrame(arm_hal::CommandFrame{}) ==
                   arm_hal::SubmitResult::Invalid);
        report("正常指令帧被受理",
               hal.submitCommandFrame(frame) == arm_hal::SubmitResult::Accepted);
        report("重复序号被拒绝",
               hal.submitCommandFrame(frame) == arm_hal::SubmitResult::Invalid);

        arm_hal::CommandFrame expired = frame;
        expired.sequence = 2;
        expired.deadline_ns = 1;  // 早已过期。
        report("已过期的指令帧被拒绝",
               hal.submitCommandFrame(expired) == arm_hal::SubmitResult::Invalid);

        const bool consumed = waitUntil(
            [&hal] { return hal.ioDiagnostics().last_tx_sequence == 1; }, 1000);

        // 模式不符的帧：被受理但降级为只读查询，实时线程不同步切换模式。
        arm_hal::CommandFrame mismatch = frame;
        mismatch.sequence = 3;
        mismatch.joints[0].mode = ControlMode::Velocity;
        mismatch.joints[0].velocity = 0.5;
        report("模式不符的指令帧被受理",
               hal.submitCommandFrame(mismatch) == arm_hal::SubmitResult::Accepted);
        const bool mismatch_seen = waitUntil(
            [&hal] { return hal.ioDiagnostics().mode_mismatch_commands > 0; }, 1000);
        report("模式不符已计入诊断", mismatch_seen);
        report("驱动器模式保持位置模式",
               transport.registerValue(1, arm_hal::realman_reg::kTagWorkMode) == 3);
        hal.stop();

        const arm_hal::IoDiagnostics diag = hal.ioDiagnostics();
        std::printf("    tx=%llu rx=%llu expired=%llu last_tx=%llu\n",
                    static_cast<unsigned long long>(diag.tx_frames),
                    static_cast<unsigned long long>(diag.rx_frames),
                    static_cast<unsigned long long>(diag.expired_commands),
                    static_cast<unsigned long long>(diag.last_tx_sequence));
        report("指令帧序号已进入下发流程", consumed);
        report("过期指令已计数", diag.expired_commands >= 1);
        report("发送帧计数已累计", diag.tx_frames > 0);
        report("接收帧计数已累计", diag.rx_frames > 0);
        report("无协议确认时 last_ack_sequence 为 0", diag.last_ack_sequence == 0);
    }

    // 2. 反馈帧：快照序号、漏帧统计与诊断聚合。
    {
        RealManLoopbackTransport transport({1});
        RealManJointDriver driver(transport, makeConfig(1));
        IJointDriver* drivers[1] = {&driver};
        ArmHalConfig config;
        config.period_s = 0.001;
        config.max_comm_failures = 1000;  // 丢应答只统计，不触发安全事件。
        ArmHal hal(config, drivers, 1);
        hal.initializeAll();
        hal.enableAll();

        hal.start(&positionCallback, nullptr);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        transport.setDropResponses(true);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        hal.stop();
        transport.setDropResponses(false);

        arm_hal::FeedbackFrame feedback;
        report("反馈帧读取成功", hal.readFeedbackFrame(feedback));
        report("反馈帧序号递增", feedback.snapshot_sequence > 0);
        bool any_missed = false;
        for (size_t i = 0; i < 1; ++i) {
            any_missed = any_missed || feedback.joints[i].missed_cycles > 0;
        }
        report("反馈帧包含连续漏帧统计", any_missed);
        report("诊断聚合包含最大连续漏帧",
               hal.ioDiagnostics().consecutive_misses > 0);
        report("诊断聚合包含接收超时", hal.ioDiagnostics().rx_timeouts > 0);
    }

    // 3. 请求门控：运行中只接受非阻塞去使能；阻塞型管理操作只在停循环时执行。
    {
        RealManLoopbackTransport transport({1});
        RealManJointDriver driver(transport, makeConfig(1));
        IJointDriver* drivers[1] = {&driver};
        ArmHalConfig config;
        config.period_s = 0.002;
        ArmHal hal(config, drivers, 1);
        hal.initializeAll();
        hal.start(nullptr, nullptr);

        const arm_hal::HardwareRequest set_mode{
            arm_hal::HardwareRequestKind::SetMode, ControlMode::Velocity};
        report("运行中模式请求被拒绝",
               hal.trySubmitRequest(set_mode) == arm_hal::SubmitResult::Invalid);
        const arm_hal::HardwareRequest enable{arm_hal::HardwareRequestKind::Enable,
                                              ControlMode::Position};
        report("运行中使能请求被拒绝",
               hal.trySubmitRequest(enable) == arm_hal::SubmitResult::Invalid);
        const arm_hal::HardwareRequest reset{arm_hal::HardwareRequestKind::ResetFault,
                                             ControlMode::Position};
        report("运行中清障请求被拒绝",
               hal.trySubmitRequest(reset) == arm_hal::SubmitResult::Invalid);

        const arm_hal::HardwareRequest disable{arm_hal::HardwareRequestKind::Disable,
                                               ControlMode::Position};
        report("运行中去使能请求被受理",
               hal.trySubmitRequest(disable) == arm_hal::SubmitResult::Accepted);
        const bool disabled = waitUntil(
            [&] {
                return hal.lastRequestStatus() == DriverStatus::Ok &&
                       hal.lastRequestKind() == arm_hal::HardwareRequestKind::Disable &&
                       transport.registerValue(1, arm_hal::realman_reg::kSysEnableDriver) == 0;
            },
            1000);
        hal.stop();
        report("实时线程已执行去使能请求", disabled);

        // 停循环后：阻塞型管理操作允许同步执行。
        report("停循环后模式请求被受理",
               hal.trySubmitRequest(set_mode) == arm_hal::SubmitResult::Accepted);
        report("模式寄存器已切换到速度模式",
               transport.registerValue(1, arm_hal::realman_reg::kTagWorkMode) == 2);
        report("停循环后使能请求被受理",
               hal.trySubmitRequest(enable) == arm_hal::SubmitResult::Accepted &&
                   hal.safetyState() == arm_hal::SafetyState::Ready);
        const arm_hal::HardwareRequest disable_again{arm_hal::HardwareRequestKind::Disable,
                                                    ControlMode::Position};
        report("停循环后去使能请求被受理",
               hal.trySubmitRequest(disable_again) == arm_hal::SubmitResult::Accepted &&
                   hal.safetyState() == arm_hal::SafetyState::Idle);
    }

    return true;
}

}  // namespace

// 功能：HAL 验证测试入口。
// 输入：无。输出：全部通过返回 0；任一检查失败返回 1。
int main() {
    checkSingleJointDriver();
    checkArmHal();
    checkFourteenJoints();
    checkSafetyStateMachine();
    checkThreadPriority();
    checkRealtimeFixes();
    checkBatchChannel();
    checkRuntimePeriodAndFeedback();
    checkBrakingDelay();
    checkDiagnosticsConcurrency();
    checkL1Interfaces();
    checkFrameAndRequestInterfaces();
    std::printf("%s\n", g_all_ok ? "HAL 测试全部通过" : "HAL 测试存在失败项");
    return g_all_ok ? 0 : 1;
}
