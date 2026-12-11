// 差分逆运动学 + HAL + 睿尔曼驱动的整链集成验证。
// 链路：期望末端旋量 → 差分 IK（关节速度）→ HAL（幅值/加速度/位置边界约束）→ 驱动伺服帧
//       → 关节反馈 → 正运动学（末端实际速度）。
// 单位：关节位置 [rad]、关节速度 [rad/s]、末端线速度 [m/s]、时间 [s]/[us]。
#include "generated/left_arm_model.hpp"
#include "hal/arm_hal.hpp"
#include "hal/realman_joint_driver.hpp"
#include "realman_loopback_transport.hpp"

#include <arm_ctrl/kinematics/differential_ik.hpp>
#include <arm_ctrl/model/robot_model.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <thread>
#include <vector>

namespace {

using arm_ctrl::DifferentialIKDiagnostics;
using arm_ctrl::DifferentialIKParams;
using arm_ctrl::DifferentialIKStatus;
using arm_ctrl::JointVecFor;
using arm_ctrl::RobotModelFor;
using arm_ctrl::TwistVec;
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

constexpr int kDof = 7;
using ArmVec = JointVecFor<kDof>;

constexpr double kPi = 3.14159265358979323846;
constexpr double kPeriodS = 0.001;  // 1 kHz 控制周期。

// 全局判定：任一检查失败即整体失败。
bool g_all_ok = true;

// 功能：打印一项检查结果并累积总判定。
// 输入：name - 检查项名称；pass - 是否通过。输出：无。
void report(const char* name, bool pass) {
    std::printf("  [%s] %s\n", pass ? "通过" : "失败", name);
    g_all_ok = g_all_ok && pass;
}

// 功能：把关节角 [rad] 换算成模拟模块的位置原始值（0.0001°）。
// 输入：rad - 关节角 [rad]。输出：位置原始值。
int32_t radToRaw(double rad) {
    return static_cast<int32_t>(std::llround(rad * 180.0 / kPi * 1.0e4));
}

// 功能：把位置原始值（0.0001°）换算成关节角。
// 输入：raw - 位置原始值。输出：关节角 [rad]。
double rawToRad(int32_t raw) {
    return static_cast<double>(raw) * 1.0e-4 * kPi / 180.0;
}

// 功能：把伺服速度原始值（0.002 RPM/LSB）换算成关节角速度。
// 输入：raw - 速度原始值。输出：角速度 [rad/s]。
double speedRawToRadPerSec(int32_t raw) {
    return static_cast<double>(raw) * 0.002 * (2.0 * kPi / 60.0);
}

// 周期回调上下文：保存模型、期望旋量与各项统计。
struct IkContext {
    const RobotModelFor<kDof>* model = nullptr;      // 机械臂运动学模型。
    RealManLoopbackTransport* transport = nullptr;   // 环回模拟总线（读取实际下发值）。
    TwistVec desired_twist = TwistVec::Zero();       // 期望世界系末端旋量 [m/s; rad/s]。
    DifferentialIKParams params;                     // 差分 IK 参数。
    uint64_t warmup_cycles = 0;                      // 预热拍数，预热结束后才统计稳态指标。

    uint64_t cycle = 0;                              // 已执行的控制拍数。
    ArmVec last_dq_ik = ArmVec::Zero();              // 上一拍 IK 输出的关节速度 [rad/s]。
    bool has_last_dq = false;                        // 是否已有上一拍 IK 输出。

    double max_deviation = 0.0;                      // |实际下发 − IK 输出| 最大值 [rad/s]。
    double sum_deviation = 0.0;                      // 偏差累计值 [rad/s]。
    uint64_t deviation_samples = 0;                  // 偏差样本数。

    double max_dq_step = 0.0;                        // 相邻两拍 IK 输出的最大变化 [rad/s]。
    double max_abs_dq = 0.0;                         // IK 输出关节速度的最大幅值 [rad/s]。

    bool near_singular_seen = false;                 // 是否出现过近奇异诊断。
    double min_sigma = 1.0e9;                        // 观测到的最小奇异值。

    Eigen::Vector3d prev_tool = Eigen::Vector3d::Zero();  // 上一拍末端位置 [m]。
    bool has_prev_tool = false;                      // 是否已有上一拍末端位置。
    double ee_speed_sum = 0.0;                       // 稳态末端线速度累计 [m/s]。
    double ee_dir_error_sum = 0.0;                   // 稳态末端速度方向与期望方向夹角累计 [rad]。
    uint64_t ee_samples = 0;                         // 稳态末端速度样本数。
};

// 周期控制回调：差分 IK 求关节速度并以速度模式下发。
// 输入：user - IkContext 指针；states - 各关节最新状态；commands - 待填写指令；count - 关节数。
// 输出：无。
void ikCallback(void* user, const JointState* states, JointCommand* commands, size_t count) {
    auto* ctx = static_cast<IkContext*>(user);
    const bool steady = ctx->cycle >= ctx->warmup_cycles;

    // 1) 读取上一拍实际下发值，与上一拍 IK 输出比较，得到 HAL 约束引入的偏差。
    if (ctx->has_last_dq && steady) {
        double deviation = 0.0;
        for (size_t i = 0; i < count; ++i) {
            const double sent = speedRawToRadPerSec(
                ctx->transport->lastServoTargetRaw(static_cast<uint8_t>(i + 1)));
            deviation = std::max(deviation, std::abs(sent - ctx->last_dq_ik[static_cast<int>(i)]));
        }
        ctx->max_deviation = std::max(ctx->max_deviation, deviation);
        ctx->sum_deviation += deviation;
        ++ctx->deviation_samples;
    }

    // 2) 以实测关节角为参考做差分 IK。
    ArmVec q;
    for (size_t i = 0; i < count; ++i) {
        q[static_cast<int>(i)] = states[i].position;
    }
    ArmVec dq;
    DifferentialIKDiagnostics diagnostics;
    const DifferentialIKStatus status = arm_ctrl::differentialIK<kDof>(
        *ctx->model, q, ctx->desired_twist, dq, ctx->params, nullptr, {}, &diagnostics);
    if (status != DifferentialIKStatus::Solved) {
        dq.setZero();
    }

    // 3) 统计 IK 输出的连续性与幅值。
    if (ctx->has_last_dq && steady) {
        ctx->max_dq_step =
            std::max(ctx->max_dq_step, (dq - ctx->last_dq_ik).cwiseAbs().maxCoeff());
    }
    if (steady) {
        ctx->max_abs_dq = std::max(ctx->max_abs_dq, dq.cwiseAbs().maxCoeff());
    }
    if (diagnostics.near_singular) {
        ctx->near_singular_seen = true;
    }
    if (diagnostics.sigma_min > 0.0) {
        ctx->min_sigma = std::min(ctx->min_sigma, diagnostics.sigma_min);
    }

    // 4) 用正运动学估计末端实际线速度与方向误差。
    const auto kin = ctx->model->kinematics(q);
    const Eigen::Vector3d tool = kin.T_world_tool.translation();
    if (ctx->has_prev_tool && steady) {
        const Eigen::Vector3d velocity = (tool - ctx->prev_tool) / kPeriodS;
        const double speed = velocity.norm();
        const double desired_speed = ctx->desired_twist.head<3>().norm();
        ctx->ee_speed_sum += speed;
        if (speed > 1.0e-9 && desired_speed > 1.0e-9) {
            const double cosine =
                velocity.dot(ctx->desired_twist.head<3>()) / (speed * desired_speed);
            ctx->ee_dir_error_sum += std::acos(std::min(1.0, std::max(-1.0, cosine)));
        }
        ++ctx->ee_samples;
    }
    ctx->prev_tool = tool;
    ctx->has_prev_tool = true;

    // 5) 以速度模式下发 IK 关节速度；HAL 在下发前做幅值、加速度与位置边界约束。
    for (size_t i = 0; i < count; ++i) {
        commands[i].mode = ControlMode::Velocity;
        commands[i].velocity = dq[static_cast<int>(i)];
        commands[i].valid = true;
    }

    ctx->last_dq_ik = dq;
    ctx->has_last_dq = true;
    ++ctx->cycle;
}

// 恒定速度指令回调：每拍下发 0.5 rad/s，用于单关节速度跟踪验证。
// 输入：user - 未使用；states - 未使用；commands - 待填写指令；count - 关节数。输出：无。
void constantVelocityCallback(void* user, const JointState* states, JointCommand* commands,
                              size_t count) {
    (void)user;
    (void)states;
    for (size_t i = 0; i < count; ++i) {
        commands[i].mode = ControlMode::Velocity;
        commands[i].velocity = 0.5;
        commands[i].valid = true;
    }
}

// 7 关节 HAL 夹具：持有驱动对象与 HAL 实例。
struct HalFixture {
    std::vector<std::unique_ptr<RealManJointDriver>> storage;  // 驱动对象存储。
    IJointDriver* drivers[kDof] = {};                          // 驱动指针数组。
    ArmHalConfig config;                                       // HAL 配置。
    std::unique_ptr<ArmHal> hal;                               // HAL 实例。
};

// 功能：创建 7 关节驱动并按生成模型配置限位与速度上限。
// 输入：transport - 环回模拟总线；data - 生成模型数据；max_acceleration - 各轴最大角加速度 [rad/s²]。
// 输出：夹具对象（未初始化）。
HalFixture makeFixture(RealManLoopbackTransport& transport,
                       const arm_ctrl::RobotModelData<kDof>& data, double max_acceleration) {
    HalFixture fixture;
    for (int i = 0; i < kDof; ++i) {
        RealManJointConfig driver_config;
        driver_config.joint_id = static_cast<uint8_t>(i + 1);
        driver_config.torque_constant = 0.5;
        driver_config.reply_timeout_us = 500;
        fixture.storage.emplace_back(
            std::make_unique<RealManJointDriver>(transport, driver_config));
        fixture.drivers[i] = fixture.storage.back().get();

        arm_hal::JointLimits& limits = fixture.config.limits[i];
        limits.position_min = std::isfinite(data.lower_rad[i]) ? data.lower_rad[i] : -kPi;
        limits.position_max = std::isfinite(data.upper_rad[i]) ? data.upper_rad[i] : kPi;
        limits.max_velocity = data.velocity_rad_s[i] > 0.0 ? data.velocity_rad_s[i] : 3.0;
        limits.max_acceleration = max_acceleration;
    }
    fixture.config.period_s = kPeriodS;
    fixture.config.exchange_timeout_us = 500;
    fixture.config.thread_priority = 1;  // 提升实时线程优先级，避免被普通任务抢占。
    fixture.hal = std::make_unique<ArmHal>(fixture.config, fixture.drivers, kDof);
    return fixture;
}

// 功能：把 7 个模拟关节设置到指定关节角。
// 输入：transport - 环回模拟总线；q - 关节角 [rad]。输出：无。
void setJointPositions(RealManLoopbackTransport& transport, const ArmVec& q) {
    for (int i = 0; i < kDof; ++i) {
        transport.setPositionRaw(static_cast<uint8_t>(i + 1), radToRaw(q[i]));
    }
}

// 功能：在确定性伪随机候选构型中扫描，返回最小奇异值最大（远离奇异）或最小（接近奇异）的构型。
// 输入：model - 运动学模型；pick_worst - true 取最接近奇异的构型；sigma_out - 输出对应最小奇异值。
// 输出：选中的关节角 [rad]。
ArmVec scanConfig(const RobotModelFor<kDof>& model, bool pick_worst, double& sigma_out) {
    DifferentialIKParams params;
    params.compute_sigma_min = true;
    ArmVec best = ArmVec::Zero();
    sigma_out = pick_worst ? 1.0e9 : 0.0;
    uint32_t seed = 12345;
    for (int sample = 0; sample < 200; ++sample) {
        ArmVec q;
        for (int i = 0; i < kDof; ++i) {
            seed = seed * 1103515245u + 12345u;
            const double unit = static_cast<double>((seed >> 16) & 0x7FFF) / 32767.0;
            q[i] = (unit * 2.0 - 1.0) * 1.2;  // 在 ±1.2 rad 内取样，避开限位。
        }
        ArmVec dq;
        DifferentialIKDiagnostics diagnostics;
        arm_ctrl::differentialIK<kDof>(model, q, TwistVec::Zero(), dq, params, nullptr, {},
                                       &diagnostics);
        const bool better = pick_worst ? (diagnostics.sigma_min > 0.0 &&
                                           diagnostics.sigma_min < sigma_out)
                                       : (diagnostics.sigma_min > sigma_out);
        if (better) {
            sigma_out = diagnostics.sigma_min;
            best = q;
        }
    }
    return best;
}

// 功能：核对单关节速度跟踪：指令单位、反馈速度与位置积分。
// 输入：无。输出：无。
void checkSingleJointVelocityTracking() {
    std::printf("1. 单关节速度跟踪\n");

    RealManLoopbackTransport transport({1});
    RealManJointConfig driver_config;
    driver_config.joint_id = 1;
    driver_config.reply_timeout_us = 500;
    RealManJointDriver driver(transport, driver_config);
    IJointDriver* drivers[1] = {&driver};

    ArmHalConfig config;
    config.period_s = kPeriodS;
    config.limits[0].position_min = -3.0;
    config.limits[0].position_max = 3.0;
    config.limits[0].max_velocity = 5.0;
    config.limits[0].max_acceleration = 100.0;  // 0.1 rad/s 每拍，5 拍内达到目标速度。
    ArmHal hal(config, drivers, 1);
    hal.initializeAll();
    hal.setModeAll(ControlMode::Velocity);  // 模式必须在循环停止时预设。
    hal.enableAll();

    hal.start(&constantVelocityCallback, nullptr);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    hal.stop();

    JointState state;
    hal.copyStates(&state);
    const int32_t raw = transport.lastServoTargetRaw(1);
    const double commanded = speedRawToRadPerSec(raw);
    const double position = rawToRad(transport.positionRaw(1));
    std::printf("    下发原始值 %d（%.4f rad/s），反馈速度 %.4f rad/s，位置 %.4f rad\n", raw,
                commanded, state.velocity, position);

    report("下发速度与目标 0.5 rad/s 一致", std::abs(commanded - 0.5) < 1.0e-3);
    report("反馈速度与指令一致（单位换算链路正确）", std::abs(state.velocity - 0.5) < 0.02);
    report("位置按速度积分（0.3 s 约 0.15 rad）", position > 0.10 && position < 0.20);
}

// 功能：核对末端直线运动：期望末端速度经 IK 与 HAL 后能否正确实现。
// 输入：model - 运动学模型；data - 生成模型数据。输出：无。
void checkStraightLineMotion(const RobotModelFor<kDof>& model,
                             const arm_ctrl::RobotModelData<kDof>& data) {
    std::printf("2. 末端直线运动\n");

    RealManLoopbackTransport transport({1, 2, 3, 4, 5, 6, 7});
    HalFixture fixture = makeFixture(transport, data, 20.0);
    double sigma = 0.0;
    const ArmVec q_start = scanConfig(model, false, sigma);
    setJointPositions(transport, q_start);
    fixture.hal->initializeAll();
    fixture.hal->setModeAll(ControlMode::Velocity);  // 模式必须在循环停止时预设。
    fixture.hal->enableAll();

    IkContext context;
    context.model = &model;
    context.transport = &transport;
    context.params.compute_sigma_min = true;
    context.desired_twist << 0.05, 0.0, 0.0, 0.0, 0.0, 0.0;  // 世界系 X 方向 0.05 m/s。
    context.warmup_cycles = 300;  // 跳过加速度限幅引起的起步段。

    fixture.hal->start(&ikCallback, &context);
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));
    fixture.hal->stop();

    const double mean_speed =
        context.ee_samples > 0 ? context.ee_speed_sum / static_cast<double>(context.ee_samples) : 0.0;
    const double mean_dir_error = context.ee_samples > 0
                                      ? context.ee_dir_error_sum /
                                            static_cast<double>(context.ee_samples)
                                      : 0.0;
    const double mean_deviation =
        context.deviation_samples > 0
            ? context.sum_deviation / static_cast<double>(context.deviation_samples)
            : 0.0;
    std::printf("    起始最小奇异值 %.4f，稳态末端速度 %.4f m/s，方向误差 %.2f°，"
                "IK→HAL 平均偏差 %.4f rad/s\n",
                sigma, mean_speed, mean_dir_error * 180.0 / kPi, mean_deviation);

    report("末端速度达到期望值的 90% 以上", mean_speed > 0.045);
    report("末端速度方向误差小于 10°", mean_dir_error < 10.0 * kPi / 180.0);
    report("未触发安全事件", !fixture.hal->safetyTripped());
}

// 功能：核对奇异点附近运动：DLS 阻尼是否有效、关节速度是否连续。
// 输入：model - 运动学模型；data - 生成模型数据。输出：无。
void checkNearSingularMotion(const RobotModelFor<kDof>& model,
                             const arm_ctrl::RobotModelData<kDof>& data) {
    std::printf("3. 奇异点附近运动\n");

    RealManLoopbackTransport transport({1, 2, 3, 4, 5, 6, 7});
    HalFixture fixture = makeFixture(transport, data, 20.0);
    double sigma = 0.0;
    const ArmVec q_singular = scanConfig(model, true, sigma);
    setJointPositions(transport, q_singular);
    fixture.hal->initializeAll();
    fixture.hal->setModeAll(ControlMode::Velocity);  // 模式必须在循环停止时预设。
    fixture.hal->enableAll();

    // 3.1 阻尼有效性：同一构型与期望旋量下，比较默认阻尼与极小阻尼的关节速度幅值。
    DifferentialIKParams damped;
    damped.compute_sigma_min = true;
    DifferentialIKParams undamped = damped;
    undamped.lambda = 1.0e-6;
    TwistVec twist;
    twist << 0.05, 0.0, 0.0, 0.0, 0.0, 0.0;
    ArmVec dq_damped;
    ArmVec dq_undamped;
    DifferentialIKDiagnostics diag_damped;
    DifferentialIKDiagnostics diag_undamped;
    arm_ctrl::differentialIK<kDof>(model, q_singular, twist, dq_damped, damped, nullptr, {},
                                   &diag_damped);
    arm_ctrl::differentialIK<kDof>(model, q_singular, twist, dq_undamped, undamped, nullptr, {},
                                   &diag_undamped);
    std::printf("    近奇异构型最小奇异值 %.4f，阻尼 |dq| %.3f，无阻尼 |dq| %.3f rad/s\n", sigma,
                dq_damped.norm(), dq_undamped.norm());
    report("近奇异构型被诊断为近奇异", diag_damped.near_singular);
    report("DLS 阻尼有效抑制关节速度放大", dq_damped.norm() < dq_undamped.norm());

    // 3.2 连续性：在近奇异构型上闭环运行，观察相邻两拍 IK 输出的最大变化。
    IkContext context;
    context.model = &model;
    context.transport = &transport;
    context.params.compute_sigma_min = true;
    context.desired_twist = twist;
    context.warmup_cycles = 50;

    fixture.hal->start(&ikCallback, &context);
    std::this_thread::sleep_for(std::chrono::milliseconds(400));
    fixture.hal->stop();

    std::printf("    运行中最大 |dq| %.3f rad/s，相邻拍最大变化 %.3f rad/s\n",
                context.max_abs_dq, context.max_dq_step);
    report("近奇异附近关节速度有界", context.max_abs_dq < 10.0);
    report("关节速度连续（相邻拍变化小于 2 rad/s）", context.max_dq_step < 2.0);
    report("未触发安全事件", !fixture.hal->safetyTripped());
}

// 功能：核对关节限位附近运动：HAL 位置边界约束是否限制住 IK 输出并保持安全。
// 输入：model - 运动学模型；data - 生成模型数据。输出：无。
void checkNearLimitMotion(const RobotModelFor<kDof>& model,
                          const arm_ctrl::RobotModelData<kDof>& data) {
    std::printf("4. 关节限位附近运动\n");

    RealManLoopbackTransport transport({1, 2, 3, 4, 5, 6, 7});
    HalFixture fixture = makeFixture(transport, data, 20.0);
    double sigma = 0.0;
    ArmVec q_start = scanConfig(model, false, sigma);

    // 选一个限位最紧的关节，把它放到距上限 0.01 rad 处。
    int joint = 0;
    double margin = 1.0e9;
    for (int i = 0; i < kDof; ++i) {
        if (std::isfinite(data.upper_rad[i]) && data.upper_rad[i] < margin) {
            margin = data.upper_rad[i];
            joint = i;
        }
    }
    q_start[joint] = data.upper_rad[joint] - 0.01;
    setJointPositions(transport, q_start);
    fixture.hal->initializeAll();
    fixture.hal->setModeAll(ControlMode::Velocity);  // 模式必须在循环停止时预设。
    fixture.hal->enableAll();

    // 期望旋量取该关节对应的雅可比列，使 IK 输出近似只驱动该关节朝上限运动。
    const auto kin = model.kinematics(q_start);
    const auto jacobian = model.toolJacobian(kin);
    TwistVec twist = jacobian.col(joint);

    IkContext context;
    context.model = &model;
    context.transport = &transport;
    context.params.compute_sigma_min = true;
    context.desired_twist = twist;
    context.warmup_cycles = 0;

    fixture.hal->start(&ikCallback, &context);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    fixture.hal->stop();

    const double position = rawToRad(transport.positionRaw(static_cast<uint8_t>(joint + 1)));
    const double applied = speedRawToRadPerSec(
        transport.lastServoTargetRaw(static_cast<uint8_t>(joint + 1)));
    std::printf("    关节 %d 上限 %.4f rad，实际位置 %.4f rad，下发速度 %.4f rad/s，"
                "IK→HAL 最大偏差 %.4f rad/s\n",
                joint + 1, data.upper_rad[joint], position, applied, context.max_deviation);

    report("关节位置未越过上限", position <= data.upper_rad[joint] + 1.0e-3);
    report("HAL 边界约束实际改写了 IK 输出", context.max_deviation > 1.0e-3);
    report("未触发安全事件", !fixture.hal->safetyTripped());
}

// 功能：核对长时间 1 kHz 闭环运行的稳定性。
// 输入：model - 运动学模型；data - 生成模型数据。输出：无。
void checkLongRun(const RobotModelFor<kDof>& model, const arm_ctrl::RobotModelData<kDof>& data) {
    std::printf("5. 长时间 1 kHz 闭环运行（5 s）\n");

    RealManLoopbackTransport transport({1, 2, 3, 4, 5, 6, 7});
    HalFixture fixture = makeFixture(transport, data, 20.0);
    double sigma = 0.0;
    const ArmVec q_start = scanConfig(model, false, sigma);
    setJointPositions(transport, q_start);
    fixture.hal->initializeAll();
    fixture.hal->setModeAll(ControlMode::Velocity);  // 模式必须在循环停止时预设。
    fixture.hal->enableAll();

    IkContext context;
    context.model = &model;
    context.transport = &transport;
    context.params.compute_sigma_min = false;  // 长时间运行关闭奇异诊断，贴近实际控制配置。
    context.desired_twist << 0.03, 0.0, 0.0, 0.0, 0.0, 0.0;
    context.warmup_cycles = 100;

    fixture.hal->start(&ikCallback, &context);
    std::this_thread::sleep_for(std::chrono::milliseconds(5000));
    const arm_hal::RealtimeLoop::Stats stats = fixture.hal->stats();
    fixture.hal->stop();

    uint64_t max_comm_ns = 0;
    for (int i = 0; i < kDof; ++i) {
        max_comm_ns = std::max(max_comm_ns, fixture.hal->commStats(static_cast<size_t>(i)).max_ns);
    }
    const double mean_exec_us =
        stats.cycle_count > 0
            ? static_cast<double>(stats.total_exec_ns) / static_cast<double>(stats.cycle_count) /
                  1000.0
            : 0.0;
    std::printf("    周期数 %llu，超时 %llu 次，平均单拍 %.1f us，最大单拍 %.1f us，"
                "最大周期 %.1f us，单关节最大通信 %.1f us\n",
                static_cast<unsigned long long>(stats.cycle_count),
                static_cast<unsigned long long>(stats.overrun_count), mean_exec_us,
                stats.max_exec_ns / 1000.0, stats.max_period_ns / 1000.0, max_comm_ns / 1000.0);

    report("周期数接近 5 s × 1 kHz", stats.cycle_count > 4200 && stats.cycle_count < 5800);
    report("长时间运行未触发安全事件", !fixture.hal->safetyTripped());

    // 实时性指标只在 Release 构建下校验：Debug 未开优化，单拍耗时约为 Release 的 20 倍，
    // 必然触发大量周期超时，实时性结论只在 Release 成立。
#if defined(NDEBUG)
    // Windows 不是硬实时系统，偶发调度抖动属于预期；这里要求超时率低于 1%。
    report("周期超时率低于 1%", stats.overrun_count * 100 < stats.cycle_count);
    report("平均单拍耗时远低于周期预算", mean_exec_us < 200.0);
    report("最大单拍耗时低于周期预算", stats.max_exec_ns < 1000000);
    report("单关节通信耗时低于周期预算", max_comm_ns < 1000000);
#else
    std::printf("    [跳过] Debug 构建不校验实时性指标，请用 Release 评估 1 kHz 实时性\n");
#endif
}

}  // namespace

// 功能：IK + HAL + 驱动整链集成验证入口。
// 输入：无。输出：全部通过返回 0；任一检查失败返回 1。
int main() {
    const auto& data = school_model::left_arm();
    const RobotModelFor<kDof> model(data.params);

    checkSingleJointVelocityTracking();
    checkStraightLineMotion(model, data);
    checkNearSingularMotion(model, data);
    checkNearLimitMotion(model, data);
    checkLongRun(model, data);

    std::printf("%s\n", g_all_ok ? "IK+HAL 集成验证全部通过" : "IK+HAL 集成验证存在失败项");
    return g_all_ok ? 0 : 1;
}
