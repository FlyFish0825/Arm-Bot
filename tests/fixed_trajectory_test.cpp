// L2 固定关节轨迹执行验证：五次 Hermite 数学、轨迹数据校验、单臂状态机、
// 双臂同步执行与 ArmHal 环回集成。
// 单位：位置 [rad]、速度 [rad/s]、加速度 [rad/s²]、时间 [ns]/[ms]、周期 [s]。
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

using arm_control::ArmController;
using arm_control::DualArmControl;
using arm_control::FixedTrajectoryPlayer;
using arm_control::JointReference;
using arm_control::JointTrajectoryPoint;
using arm_control::JointTrajectoryView;
using arm_control::QuinticSegment;
using arm_control::TrajectoryState;
using arm_hal::ArmHal;
using arm_hal::ArmHalConfig;
using arm_hal::DriverStatus;
using arm_hal::IJointDriver;
using arm_hal::JointCommand;
using arm_hal::JointState;
using arm_hal::RealManJointConfig;
using arm_hal::RealManJointDriver;
using hal_test::RealManLoopbackTransport;

constexpr size_t kDof = 7;            // 单臂关节数。
constexpr size_t kTotalDof = 2 * kDof;  // 双臂关节总数。

// 全局判定：任一检查失败即整体失败。
bool g_all_ok = true;

// 功能：打印一项检查结果并累积总判定。
// 输入：name - 检查项名称；pass - 是否通过。输出：无。
void report(const char* name, bool pass) {
    std::printf("  [%s] %s\n", pass ? "通过" : "失败", name);
    g_all_ok = g_all_ok && pass;
}

// 功能：核对浮点值是否在容差内。
// 输入：actual - 实测值；expected - 期望值；tolerance - 容差。输出：是否通过。
bool near(double actual, double expected, double tolerance) {
    return std::abs(actual - expected) <= tolerance;
}

// 功能：构造全关节相同数值的轨迹点。
// 输入：time_ns - 轨迹相对时间；q - 位置；v - 速度；a - 加速度。输出：轨迹点。
template <size_t N>
JointTrajectoryPoint<N> makePoint(uint64_t time_ns, double q, double v = 0.0, double a = 0.0) {
    JointTrajectoryPoint<N> point;
    point.time_from_start_ns = time_ns;
    point.position.fill(q);
    point.velocity.fill(v);
    point.acceleration.fill(a);
    return point;
}

// 功能：核对五次 Hermite 端点匹配、中间有限与相邻段连续性。
// 输入：无。输出：全部检查通过返回 true。
bool checkQuinticHermite() {
    std::printf("五次 Hermite 插值\n");

    const auto p0 = makePoint<kDof>(0, 0.1, 0.2, 0.3);
    const auto p1 = makePoint<kDof>(500000000ULL, 0.6, -0.1, 0.05);  // 500 ms。
    const auto p2 = makePoint<kDof>(900000000ULL, -0.2, 0.4, -0.2);  // 900 ms。

    QuinticSegment<kDof> first;
    QuinticSegment<kDof> second;
    report("第一段系数计算成功", arm_control::computeQuinticSegment(p0, p1, first));
    report("第二段系数计算成功", arm_control::computeQuinticSegment(p1, p2, second));

    JointReference<kDof> at_start;
    JointReference<kDof> at_end;
    JointReference<kDof> at_mid;
    arm_control::evaluateQuinticSegment(first, p0.time_from_start_ns, at_start);
    arm_control::evaluateQuinticSegment(first, p1.time_from_start_ns, at_end);
    arm_control::evaluateQuinticSegment(first, 250000000ULL, at_mid);

    bool start_ok = true;
    bool end_ok = true;
    bool mid_finite = true;
    for (size_t j = 0; j < kDof; ++j) {
        start_ok = start_ok && near(at_start.position[j], p0.position[j], 1e-12) &&
                   near(at_start.velocity[j], p0.velocity[j], 1e-12) &&
                   near(at_start.acceleration[j], p0.acceleration[j], 1e-10);
        end_ok = end_ok && near(at_end.position[j], p1.position[j], 1e-12) &&
                 near(at_end.velocity[j], p1.velocity[j], 1e-12) &&
                 near(at_end.acceleration[j], p1.acceleration[j], 1e-10);
        mid_finite = mid_finite && std::isfinite(at_mid.position[j]) &&
                     std::isfinite(at_mid.velocity[j]) &&
                     std::isfinite(at_mid.acceleration[j]);
    }
    report("起点位置/速度/加速度匹配", start_ok);
    report("终点位置/速度/加速度匹配", end_ok);
    report("中间采样结果有限", mid_finite);

    JointReference<kDof> first_end;
    JointReference<kDof> second_start;
    arm_control::evaluateQuinticSegment(first, p1.time_from_start_ns, first_end);
    arm_control::evaluateQuinticSegment(second, p1.time_from_start_ns, second_start);
    bool continuous = true;
    for (size_t j = 0; j < kDof; ++j) {
        continuous = continuous && near(first_end.position[j], second_start.position[j], 1e-12) &&
                     near(first_end.velocity[j], second_start.velocity[j], 1e-12) &&
                     near(first_end.acceleration[j], second_start.acceleration[j], 1e-10);
    }
    report("相邻段位置/速度/加速度连续", continuous);
    report("不同段时长可正确计算", near(first.end_ns - first.start_ns, 500000000ULL, 0.5) &&
                                      near(second.end_ns - second.start_ns, 400000000ULL, 0.5));

    return true;
}

// 功能：核对轨迹数据完整性检查的各种拒绝条件。
// 输入：无。输出：全部检查通过返回 true。
bool checkValidator() {
    std::printf("轨迹数据校验\n");

    std::array<JointTrajectoryPoint<kDof>, 3> points = {
        makePoint<kDof>(0, 0.0),
        makePoint<kDof>(100000000ULL, 0.1),
        makePoint<kDof>(200000000ULL, 0.2),
    };
    JointTrajectoryView<kDof> view;
    view.trajectory_id = 7;
    view.point_count = 3;
    view.points = points.data();
    report("合法轨迹通过校验", arm_control::validateTrajectory(view) == nullptr);

    auto bad = view;
    bad.points = nullptr;
    report("空指针被拒绝", arm_control::validateTrajectory(bad) != nullptr);
    bad = view;
    bad.point_count = 1;
    report("单点轨迹被拒绝", arm_control::validateTrajectory(bad) != nullptr);
    bad = view;
    bad.point_count = static_cast<uint32_t>(arm_control::kMaxTrajectoryPoints) + 1;
    report("超过容量被拒绝", arm_control::validateTrajectory(bad) != nullptr);
    bad = view;
    points[0].time_from_start_ns = 1000;
    report("首点时间非 0 被拒绝", arm_control::validateTrajectory(view) != nullptr);
    points[0].time_from_start_ns = 0;
    points[1].time_from_start_ns = 0;
    report("时间戳重复被拒绝", arm_control::validateTrajectory(view) != nullptr);
    points[1].time_from_start_ns = 150000000ULL;
    points[2].time_from_start_ns = 100000000ULL;
    report("时间戳乱序被拒绝", arm_control::validateTrajectory(view) != nullptr);
    points[2].time_from_start_ns = 200000000ULL;
    points[1].position[3] = std::nan("");
    report("NaN 数据被拒绝", arm_control::validateTrajectory(view) != nullptr);
    points[1].position[3] = 0.1;

    return true;
}

// 功能：核对单臂播放器状态机、采样、结束保持与清除规则。
// 输入：无。输出：全部检查通过返回 true。
bool checkSinglePlayer() {
    std::printf("单臂轨迹播放器\n");

    FixedTrajectoryPlayer<kDof> player;
    std::array<JointTrajectoryPoint<kDof>, 2> points = {
        makePoint<kDof>(0, 0.0),
        makePoint<kDof>(400000000ULL, 0.2),  // 400 ms。
    };
    JointTrajectoryView<kDof> view;
    view.trajectory_id = 42;
    view.point_count = 2;
    view.points = points.data();

    report("未提交时启动被拒绝", !player.startAt(0));
    report("提交成功", player.submitTrajectory(view, 0));
    report("状态为 Loaded", player.state() == TrajectoryState::Loaded);
    report("轨迹编号正确", player.trajectoryId() == 42);
    report("Loaded 状态重复提交被拒绝", !player.submitTrajectory(view, 0));

    const uint64_t start = 1000000ULL;  // 本地开始时刻 [ns]。
    report("指定开始时间成功", player.startAt(start));
    report("状态为 Scheduled", player.state() == TrajectoryState::Scheduled);
    JointReference<kDof> reference;
    report("开始前不输出参考", !player.update(start - 1, reference));
    report("到达开始时间输出起点参考", player.update(start, reference) &&
                                          near(reference.position[0], 0.0, 1e-12));
    report("中段采样成功", player.update(start + 200000000ULL, reference) &&
                              reference.position[0] > 0.0 &&
                              reference.position[0] < 0.2);
    report("中段进度约 50%", player.progressPermille() >= 500 &&
                                 player.progressPermille() <= 501);
    report("终点前提交被拒绝", !player.submitTrajectory(view, 0));
    report("到达终点采样成功", player.update(start + 400000000ULL, reference) &&
                                  near(reference.position[0], 0.2, 1e-9));
    report("终点速度和加速度为零", near(reference.velocity[0], 0.0, 1e-12) &&
                                      near(reference.acceleration[0], 0.0, 1e-12));
    report("状态为 Finished", player.state() == TrajectoryState::Finished);
    report("参考完成标志为真", player.isReferenceFinished());
    report("终点后保持位置", player.update(start + 900000000ULL, reference) &&
                                near(reference.position[0], 0.2, 1e-9));
    JointReference<kDof> published;
    report("参考快照可读取", player.copyCurrentReference(published) &&
                                near(published.position[0], 0.2, 1e-9));
    report("Finished 状态重复提交被拒绝", !player.submitTrajectory(view, 0));
    report("Finished 后可清除", player.clearTrajectory() &&
                                   player.state() == TrajectoryState::Empty);

    // 运行中禁止提交与清除。
    player.submitTrajectory(view, 0);
    player.startAt(0);
    player.update(0, reference);  // 进入 Running。
    report("Running 状态为真", player.state() == TrajectoryState::Running);
    report("Running 中提交被拒绝", !player.submitTrajectory(view, 0));
    report("Running 中清除被拒绝", !player.clearTrajectory());
    player.update(400000000ULL, reference);
    report("运行结束可清除", player.clearTrajectory());

    return true;
}

// 功能：核对双臂联合轨迹提交的原子性、同步启动与同时结束。
// 输入：无。输出：全部检查通过返回 true。
bool checkDualPlayer() {
    std::printf("双臂联合轨迹\n");

    DualArmControl<kDof>::Config config;
    config.left.period_s = 0.002;
    config.right.period_s = 0.002;
    for (size_t i = 0; i < kDof; ++i) {
        config.left.max_velocity[i] = 1.0;
        config.left.max_acceleration[i] = 2.0;
        config.right.max_velocity[i] = 1.0;
        config.right.max_acceleration[i] = 2.0;
    }
    DualArmControl<kDof> control(config);

    std::array<JointTrajectoryPoint<kTotalDof>, 2> points;
    points[0] = makePoint<kTotalDof>(0, 0.0);
    points[1] = makePoint<kTotalDof>(300000000ULL, 0.0);  // 300 ms。
    points[1].position[0] = 0.1;   // 左臂关节 1。
    points[1].position[7] = -0.08; // 右臂关节 1。
    JointTrajectoryView<kTotalDof> view;
    view.trajectory_id = 100;
    view.point_count = 2;
    view.points = points.data();

    report("联合轨迹提交成功", control.submitDualArmTrajectory(view));
    report("左臂为 Loaded", control.left().executionState() == TrajectoryState::Loaded);
    report("右臂为 Loaded", control.right().executionState() == TrajectoryState::Loaded);
    report("重复联合提交被拒绝", !control.submitDualArmTrajectory(view));

    const uint64_t start = 2000000ULL;
    report("同步启动成功", control.startSynchronized(start));
    report("两臂同一开始时间排程",
           control.left().executionState() == TrajectoryState::Scheduled &&
               control.right().executionState() == TrajectoryState::Scheduled);
    report("排程后再次同步启动被拒绝", !control.startSynchronized(start));

    JointState states[kTotalDof] = {};
    JointCommand commands[kTotalDof];
    const uint64_t sample_now = start + 150000000ULL;  // 150 ms。
    control.left().control(states, commands, sample_now);
    control.right().control(states + kDof, commands + kDof, sample_now);
    report("左臂中段采样有效", commands[0].valid && commands[0].position > 0.0 &&
                                  commands[0].position < 0.1);
    report("右臂中段采样有效", commands[kDof].valid && commands[kDof].position < 0.0 &&
                                  commands[kDof].position > -0.08);
    report("两臂采样时刻一致", control.left().executionProgress() > 0.49 &&
                                  control.left().executionProgress() < 0.51 &&
                                  control.right().executionProgress() > 0.49 &&
                                  control.right().executionProgress() < 0.51);

    control.left().control(states, commands, start + 300000000ULL);
    control.right().control(states + kDof, commands + kDof, start + 300000000ULL);
    report("左臂到达终点", near(commands[0].position, 0.1, 1e-9));
    report("右臂到达终点", near(commands[kDof].position, -0.08, 1e-9));
    report("双臂同时结束", control.isDualArmFinished());

    // 原子性：一只臂已有轨迹时联合提交必须整体失败，不能只发一半。
    control.left().clearTrajectory();
    control.right().clearTrajectory();
    std::array<JointTrajectoryPoint<kDof>, 2> left_points;
    left_points[0] = makePoint<kDof>(0, 0.0);
    left_points[1] = makePoint<kDof>(300000000ULL, 0.0);
    left_points[1].position[0] = 0.1;
    JointTrajectoryView<kDof> left_only;
    left_only.trajectory_id = 200;
    left_only.point_count = 2;
    left_only.points = left_points.data();
    report("单臂轨迹先提交", control.left().submitTrajectory(left_only));
    report("半臂占用时联合提交被拒绝", !control.submitDualArmTrajectory(view));
    report("失败后左臂保持原轨迹", control.left().currentTrajectoryId() == 200 &&
                                       control.left().executionState() == TrajectoryState::Loaded);
    report("失败后右臂仍为空", control.right().executionState() == TrajectoryState::Empty);
    control.left().clearTrajectory();

    return true;
}

// 功能：核对双臂轨迹经 ArmHal 环回执行：终点收敛、参考完成、无安全事件。
// 输入：无。输出：全部检查通过返回 true。
bool checkDualArmWithHal() {
    std::printf("双臂固定轨迹 + ArmHal 环回集成\n");

    RealManLoopbackTransport left_bus({1, 2, 3, 4, 5, 6, 7});
    RealManLoopbackTransport right_bus({1, 2, 3, 4, 5, 6, 7});
    std::vector<std::unique_ptr<RealManJointDriver>> storage;
    IJointDriver* drivers[kTotalDof] = {};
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
    ArmHal hal(hal_config, drivers, kTotalDof);
    report("HAL 初始化成功", hal.initializeAll() == DriverStatus::Ok);
    report("HAL 使能成功", hal.enableAll() == DriverStatus::Ok);

    DualArmControl<kDof>::Config control_config;
    control_config.left.period_s = hal_config.period_s;
    control_config.right.period_s = hal_config.period_s;
    for (size_t i = 0; i < kDof; ++i) {
        control_config.left.max_velocity[i] = 0.5;
        control_config.left.max_acceleration[i] = 2.0;
        control_config.right.max_velocity[i] = 0.5;
        control_config.right.max_acceleration[i] = 2.0;
    }
    DualArmControl<kDof> control(control_config);

    std::array<JointTrajectoryPoint<kTotalDof>, 2> points;
    points[0] = makePoint<kTotalDof>(0, 0.0);
    points[1] = makePoint<kTotalDof>(300000000ULL, 0.0);
    points[1].position.fill(0.0);
    for (size_t j = 0; j < kDof; ++j) {
        points[1].position[j] = 0.05;       // 左臂 +0.05 rad。
        points[1].position[kDof + j] = -0.04;  // 右臂 -0.04 rad。
    }
    JointTrajectoryView<kTotalDof> view;
    view.trajectory_id = 300;
    view.point_count = 2;
    view.points = points.data();
    report("联合轨迹提交成功", control.submitDualArmTrajectory(view));
    report("双臂同步启动成功", control.startSynchronizedNow());
    report("双臂回调启动成功", hal.start(&DualArmControl<kDof>::callback, &control));

    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    hal.stop();

    JointState states[kTotalDof] = {};
    hal.copyStates(states);
    bool left_ok = true;
    bool right_ok = true;
    for (size_t i = 0; i < kDof; ++i) {
        left_ok = left_ok && states[i].valid && near(states[i].position, 0.05, 0.01);
        right_ok = right_ok && states[kDof + i].valid &&
                   near(states[kDof + i].position, -0.04, 0.01);
    }
    report("左臂到达轨迹终点", left_ok);
    report("右臂到达轨迹终点", right_ok);
    report("双臂参考均已结束", control.isDualArmFinished());
    report("运行期间无安全事件", !hal.safetyTripped());
    const arm_hal::RealtimeLoop::Stats stats = hal.stats();
    std::printf("    周期数 %llu，最大单拍 %.1f us，超时 %llu 次\n",
                static_cast<unsigned long long>(stats.cycle_count),
                stats.max_exec_ns / 1000.0,
                static_cast<unsigned long long>(stats.overrun_count));

    return true;
}

}  // namespace

// 功能：L2 固定轨迹执行测试入口。
// 输入：无。输出：全部通过返回 0；任一检查失败返回 1。
int main() {
    checkQuinticHermite();
    checkValidator();
    checkSinglePlayer();
    checkDualPlayer();
    checkDualArmWithHal();
    std::printf("%s\n", g_all_ok ? "L2 固定轨迹测试全部通过" : "L2 固定轨迹测试存在失败项");
    return g_all_ok ? 0 : 1;
}
