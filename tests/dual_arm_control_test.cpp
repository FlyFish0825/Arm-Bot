// L2 最小实时控制层验证：单臂参考生成器的限速/限加速度、漏帧冻结与重对齐，
// 以及双 7 轴控制器经 ArmHal 环回运行的收敛与安全状态。
// 单位：位置 [rad]、速度 [rad/s]、加速度 [rad/s²]、周期 [s]。
#include "control/runtime/dual_arm_control.hpp"
#include "hal/arm_hal.hpp"
#include "hal/realman_joint_driver.hpp"
#include "realman_loopback_transport.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <thread>
#include <vector>

namespace {

using arm_hal::ArmHal;
using arm_hal::ArmHalConfig;
using arm_hal::DriverStatus;
using arm_hal::IJointDriver;
using arm_hal::JointCommand;
using arm_hal::JointState;
using arm_hal::RealManJointConfig;
using arm_hal::RealManJointDriver;
using hal_test::RealManLoopbackTransport;

constexpr size_t kDof = 7;  // 单臂关节数。

// 全局判定：任一检查失败即整体失败。
bool g_all_ok = true;

// 功能：打印一项检查结果并累积总判定。
// 输入：name - 检查项名称；pass - 是否通过。输出：无。
void report(const char* name, bool pass) {
    std::printf("  [%s] %s\n", pass ? "通过" : "失败", name);
    g_all_ok = g_all_ok && pass;
}

// 功能：核对单臂参考生成器：限幅、收敛、漏帧冻结与重对齐。
// 输入：无。输出：全部检查通过返回 true。
bool checkReferenceGenerator() {
    std::printf("单臂位置参考生成器\n");

    arm_control::ArmController<kDof>::Config config;
    config.period_s = 0.001;  // 1 ms 仿真步长。
    for (size_t i = 0; i < kDof; ++i) {
        config.max_velocity[i] = 1.0;       // [rad/s]
        config.max_acceleration[i] = 2.0;   // [rad/s²]
    }
    arm_control::ArmController<kDof> arm(config);

    std::array<double, kDof> target;
    target.fill(0.4);
    report("设置目标成功", arm.setTarget(target));
    std::array<double, kDof> bad_target;
    bad_target.fill(std::nan(""));
    report("非法目标被拒绝", !arm.setTarget(bad_target));

    JointState states[kDof] = {};
    for (size_t i = 0; i < kDof; ++i) {
        states[i].valid = true;
        states[i].missed_cycles = 0;
    }
    JointCommand commands[kDof];

    double previous[kDof] = {};
    double previous_velocity[kDof] = {};
    bool velocity_ok = true;
    bool acceleration_ok = true;
    bool finite_ok = true;
    constexpr int kTicks = 1500;  // 1.5 s，足够走完 0.4 rad。
    for (int tick = 0; tick < kTicks; ++tick) {
        arm.control(states, commands);
        for (size_t i = 0; i < kDof; ++i) {
            const double q = commands[i].position;
            if (!std::isfinite(q)) {
                finite_ok = false;
                continue;
            }
            const double velocity = (q - previous[i]) / config.period_s;
            const double acceleration = (velocity - previous_velocity[i]) / config.period_s;
            if (std::abs(velocity) > config.max_velocity[i] + 1.0e-6) {
                velocity_ok = false;
            }
            // 终点吸附会产生一次很小的速度归零，远离目标时才严格检查加速度。
            if (std::abs(previous[i] - 0.4) > 0.05 &&
                std::abs(acceleration) > config.max_acceleration[i] + 1.0e-3) {
                acceleration_ok = false;
            }
            previous[i] = q;
            previous_velocity[i] = velocity;
            states[i].position = q;  // 理想位置跟踪。
        }
    }
    report("参考位置始终有限", finite_ok);
    report("参考速度不超限", velocity_ok);
    report("参考加速度不超限", acceleration_ok);
    report("到达目标位置", std::abs(previous[0] - 0.4) <= config.position_epsilon_rad + 1.0e-6);
    report("全部关节标记完成", arm.allFinished());

    // 漏帧：指令必须无效且参考冻结。
    for (size_t i = 0; i < kDof; ++i) {
        states[i].missed_cycles = 1;
    }
    const double held = previous[0];
    arm.control(states, commands);
    bool all_invalid = true;
    bool all_frozen = true;
    for (size_t i = 0; i < kDof; ++i) {
        all_invalid = all_invalid && !commands[i].valid;
        all_frozen = all_frozen && std::abs(commands[i].position - held) < 1.0e-12;
    }
    report("漏帧时指令无效", all_invalid);
    report("漏帧时参考冻结", all_frozen);
    report("漏帧时完成标志清除", !arm.allFinished());

    // 实测与参考偏差超过阈值：参考重对齐到实测值。
    for (size_t i = 0; i < kDof; ++i) {
        states[i].position = 0.9;
        states[i].missed_cycles = 0;
    }
    arm.control(states, commands);
    report("偏差过大时参考重对齐", std::abs(commands[0].position - 0.9) < 1.0e-3);

    return true;
}

// 功能：核对双 7 轴控制器经 ArmHal 环回运行：左右臂独立目标、收敛与无安全事件。
// 输入：无。输出：全部检查通过返回 true。
bool checkDualArmWithHal() {
    std::printf("双臂控制器 + ArmHal 环回集成\n");

    RealManLoopbackTransport left_bus({1, 2, 3, 4, 5, 6, 7});
    RealManLoopbackTransport right_bus({1, 2, 3, 4, 5, 6, 7});

    std::vector<std::unique_ptr<RealManJointDriver>> storage;
    IJointDriver* drivers[2 * kDof] = {};
    RealManJointConfig driver_config;
    driver_config.torque_constant = 0.5;
    driver_config.reply_timeout_us = 2000;
    for (size_t i = 0; i < kDof; ++i) {
        driver_config.joint_id = static_cast<uint8_t>(i + 1);
        storage.emplace_back(std::make_unique<RealManJointDriver>(left_bus, driver_config));
        drivers[i] = storage.back().get();
    }
    for (size_t i = 0; i < kDof; ++i) {
        driver_config.joint_id = static_cast<uint8_t>(i + 1);
        storage.emplace_back(std::make_unique<RealManJointDriver>(right_bus, driver_config));
        drivers[kDof + i] = storage.back().get();
    }

    ArmHalConfig hal_config;
    hal_config.period_s = 0.002;  // 500 Hz。
    hal_config.thread_priority = 1;
    ArmHal hal(hal_config, drivers, 2 * kDof);
    report("HAL 初始化成功", hal.initializeAll() == DriverStatus::Ok);
    report("HAL 使能成功", hal.enableAll() == DriverStatus::Ok);

    arm_control::DualArmControl<kDof>::Config control_config;
    control_config.left.period_s = hal_config.period_s;
    control_config.right.period_s = hal_config.period_s;
    for (size_t i = 0; i < kDof; ++i) {
        control_config.left.max_velocity[i] = 0.5;       // [rad/s]
        control_config.left.max_acceleration[i] = 2.0;   // [rad/s²]
        control_config.right.max_velocity[i] = 0.5;      // [rad/s]
        control_config.right.max_acceleration[i] = 2.0;  // [rad/s²]
    }
    arm_control::DualArmControl<kDof> control(control_config);

    std::array<double, kDof> left_target;
    std::array<double, kDof> right_target;
    left_target.fill(0.05);
    right_target.fill(-0.04);
    report("左臂目标设置成功", control.left().setTarget(left_target));
    report("右臂目标设置成功", control.right().setTarget(right_target));

    report("双臂回调启动成功", hal.start(&arm_control::DualArmControl<kDof>::callback, &control));
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    hal.stop();

    JointState states[2 * kDof] = {};
    hal.copyStates(states);
    bool left_ok = true;
    bool right_ok = true;
    for (size_t i = 0; i < kDof; ++i) {
        left_ok = left_ok && states[i].valid &&
                  std::abs(states[i].position - 0.05) < 0.01;
        right_ok = right_ok && states[kDof + i].valid &&
                   std::abs(states[kDof + i].position + 0.04) < 0.01;
    }
    report("左臂收敛到目标", left_ok);
    report("右臂收敛到目标", right_ok);
    report("双臂运行无安全事件", !hal.safetyTripped());

    return true;
}

}  // namespace

// 功能：L2 最小控制层测试入口。
// 输入：无。输出：全部通过返回 0；任一检查失败返回 1。
int main() {
    checkReferenceGenerator();
    checkDualArmWithHal();
    std::printf("%s\n", g_all_ok ? "L2 控制测试全部通过" : "L2 控制测试存在失败项");
    return g_all_ok ? 0 : 1;
}
