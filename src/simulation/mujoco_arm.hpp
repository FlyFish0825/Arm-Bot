// MuJoCo 虚拟关节驱动。与板端共用 IJointDriver 和 SI 单位，14 轴按左七右七排列。
// 同一仿真线程先锁存整组电机指令，再统一积分，避免不同关节读取到不同拍的状态。
#pragma once

#include "hal/arm_hal.hpp"
#include "school_arm.hpp"

#include <array>
#include <cmath>
#include <stdexcept>

namespace arm_sim {

// 沿用 HAL 的驱动状态、控制模式和数据契约，均为无所有权的值类型。
using arm_hal::DriverStatus;
using arm_hal::ControlMode;
using arm_hal::JointState;
using arm_hal::JointCommand;

// 电机坐标与模型坐标的互逆符号，和上位机关节映射一致；功率共轭力矩也同向变换。
inline constexpr std::array<int, school::kDof> direction{
    1, -1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, 1, 1
};

// 虚拟单轴伺服，只在仿真线程读写；无通信总线，HAL 使用逐轴同步交换。
class VirtualJoint final : public arm_hal::IJointDriver {
public:
    uint8_t id = 0;         // 所在臂内的模块号 1～7，构造整机时绑定。
    JointState state{};     // 本拍开始的电机坐标反馈 [rad、rad/s、N·m]。
    JointCommand target{};  // 驱动最后接受的有效目标，空指令沿用上一拍。

    // 功能：初始化轴。输入：无。输出：进入位置模式并按当前实测位置保持。
    DriverStatus initialize() override {
        state.valid = true;
        return setMode(ControlMode::Position);
    }

    // 功能：打开虚拟伺服。输入：无。输出：初始化前拒绝，成功时消除旧目标。
    DriverStatus enable() override {
        if (!state.valid) return DriverStatus::NotInitialized;
        state.enabled = true;
        return setMode(state.mode);
    }

    // 功能：关闭轴输出。输入：无。输出：丢弃旧指令并返回成功。
    DriverStatus disable() override {
        state.enabled = false;
        target = {};
        return DriverStatus::Ok;
    }

    // 功能：模拟急停。输入：无。输出：关闭驱动，锁定状态由 HAL 管理。
    DriverStatus emergencyStop() override { return disable(); }

    // 功能：判断模式是否可执行。输入：value 为期望模式。输出：支持时返回真。
    bool supportsMode(ControlMode value) const override {
        return value == ControlMode::Position || value == ControlMode::Velocity ||
               value == ControlMode::Torque || value == ControlMode::Idle;
    }

    // 功能：切换驱动模式。输入：value 为闭环类型。输出：非法模式拒绝，成功后重新置目标。
    DriverStatus setMode(ControlMode value) override {
        if (!supportsMode(value)) return DriverStatus::Unsupported;
        target = {};
        target.mode = state.mode = value;
        target.position = state.position;
        target.valid = state.enabled && value != ControlMode::Idle;
        return DriverStatus::Ok;
    }

    // 功能：读取当前位置等反馈。输入：无。输出：写回 out，初始化前返回未就绪。
    DriverStatus readState(JointState& out) override {
        out = state;
        return state.valid ? DriverStatus::Ok : DriverStatus::NotInitialized;
    }

    // 功能：锁存单轴指令。输入：cmd 为电机坐标指令，空指令只查询。输出：拒绝模式不符或非有限值。
    DriverStatus sendCommand(const JointCommand& cmd, bool* sent = nullptr) override {
        if (sent) *sent = false;
        if (!cmd.valid || cmd.mode == ControlMode::Idle) return DriverStatus::Ok;
        if (!state.enabled || cmd.mode != state.mode || !std::isfinite(cmd.position) ||
            !std::isfinite(cmd.velocity) || !std::isfinite(cmd.torque)) return DriverStatus::Rejected;
        target = cmd;
        if (sent) *sent = true;
        return DriverStatus::Ok;
    }

    // 功能：同步交换。输入：cmd 为本拍指令。输出：out 为本拍积分前反馈，失败返回驱动错误。
    DriverStatus exchange(const JointCommand& cmd, JointState& out) override {
        const auto result = sendCommand(cmd);
        return result == DriverStatus::Ok ? readState(out) : result;
    }

    // 功能：写电机角度 q [rad]。输出：接收结果。
    DriverStatus setPosition(double q) override {
        return sendCommand({q, 0, 0, ControlMode::Position, true});
    }
    // 功能：写电机速度 dq [rad/s]。输出：接收结果。
    DriverStatus setVelocity(double dq) override {
        return sendCommand({0, dq, 0, ControlMode::Velocity, true});
    }
    // 功能：写电机力矩 tau [N·m]。输出：接收结果。
    DriverStatus setTorque(double tau) override {
        return sendCommand({0, 0, tau, ControlMode::Torque, true});
    }

    // 功能：查询驱动故障。输入：无。输出：code 为虚拟故障码，默认零。
    DriverStatus readFault(uint16_t& code) override {
        code = state.fault_code;
        return DriverStatus::Ok;
    }
    // 功能：复位驱动故障。输入：无。输出：清空故障标志并返回成功。
    DriverStatus resetFault() override {
        state.fault = false;
        state.fault_code = 0;
        return DriverStatus::Ok;
    }
    // 功能：读取同步诊断。输入：无。输出：out 为反馈，未建模的电压、温度为零。
    DriverStatus queryDiagnostics(JointState& out) override { return readState(out); }
    // 功能：报告异步诊断能力。输入：无。输出：无总线，返回不支持。
    DriverStatus sendDiagnosticsQuery() override { return DriverStatus::Unsupported; }
    // 功能：报告总线能力。输入：无。输出：空指针选择同步交换。
    arm_hal::ICanFdTransport* transport() override { return nullptr; }
    // 功能：忽略外部帧。输入：帧及反馈引用。输出：不更新反馈，返回未处理。
    arm_hal::FeedbackKind parseFeedback(const arm_hal::CanFdFrame&, JointState&) override {
        return arm_hal::FeedbackKind::None;
    }
    // 功能：查询模式。输入：无。输出：本轴驱动模式。
    ControlMode mode() const override { return state.mode; }
    // 功能：查询模块号。输入：无。输出：臂内编号 1～7。
    uint8_t jointId() const override { return id; }
    // 功能：兼容 HAL 超时设置。输入：时限 [us]。输出：内存交换无等待，忽略该值。
    void setReplyTimeoutUs(uint32_t) override {}
};

// 双臂仿真设备，借用场景并独占 14 个驱动与 HAL；实例随场景复位重建。
class MujocoArm {
public:
    // 功能：按模型行程初始化并使能全部虚拟轴。输入：arm 为已加载场景，mode 为驱动模式。
    // 输出：就绪的同步设备；任一轴初始化失败则抛出异常。
    explicit MujocoArm(school::SchoolArm& arm, ControlMode mode = ControlMode::Position)
        : arm_(arm) {
        auto& config = config_;
        config.period_s = arm.dt();
        config.batch_feedback = false;
        config.timeout_policy = arm_hal::CommandTimeoutPolicy::Stop;
        std::array<arm_hal::IJointDriver*, school::kDof> drivers{};
        const auto* model = arm.model();
        for (int i = 0; i < school::kDof; ++i) {
            joints_[i].id = static_cast<uint8_t>(i % 7 + 1);
            drivers[i] = &joints_[i];
            const int id = mj_name2id(model, mjOBJ_JOINT, school::kJointNames[i]);
            const double a = direction[i] * model->jnt_range[2 * id];
            const double b = direction[i] * model->jnt_range[2 * id + 1];
            config.limits[i].position_min = std::min(a, b);
            config.limits[i].position_max = std::max(a, b);
            config.limits[i].max_torque = arm.torqueLimit()[i];
        }
        hal_ = std::make_unique<arm_hal::ArmHal>(config, drivers.data(), drivers.size());
        sample();
        if (hal_->initializeAll() != DriverStatus::Ok || hal_->setModeAll(mode) != DriverStatus::Ok ||
            hal_->enableAll() != DriverStatus::Ok || hal_->readAll(nullptr) != DriverStatus::Ok) {
            throw std::runtime_error("Virtual HAL initialization failed");
        }
    }

    // 功能：执行一拍完整闭环。输入：callback、user 与实机 HAL 一致，回调逐轴填写本拍指令。
    // 输出：推进一个模型步长并刷新反馈；故障、非有限结果或时钟回退时抛出异常。
    void step(arm_hal::ArmControlCallback callback, void* user) {
        if (!hal_->stepOnce(callback, user) || hal_->safetyState() != arm_hal::SafetyState::Ready) {
            throw std::runtime_error("Virtual HAL stopped: " +
                                     std::string(arm_hal::toString(hal_->tripInfo().reason)));
        }
        const auto bias = arm_.bias();  // 模型坐标下重力与速度偏置 [N·m]。
        school::Vector torque = school::Vector::Zero();
        for (int i = 0; i < school::kDof; ++i) {
            const auto& joint = joints_[i];
            const auto& cmd = joint.target;
            if (!joint.state.enabled || !cmd.valid) continue;
            // 位置和速度内环采用近似伺服；力矩模式将控制器输出原样映射到执行器。
            double effort = direction[i] * cmd.torque;
            if (cmd.mode == ControlMode::Position) {
                effort = bias[i] + direction[i] *
                    (150.0 * (cmd.position - joint.state.position) - 15.0 * joint.state.velocity);
            } else if (cmd.mode == ControlMode::Velocity) {
                effort = bias[i] + direction[i] * 15.0 * (cmd.velocity - joint.state.velocity);
            }
            const double limit = arm_.torqueLimit()[i];
            torque[i] = std::clamp(effort, -limit, limit);
        }
        const double before = arm_.time();
        arm_.stepTorque(torque);
        if (arm_.time() <= before || !arm_.q().allFinite() || !arm_.dq().allFinite()) {
            throw std::runtime_error("Invalid MuJoCo integration step");
        }
        sample();
        if (hal_->readAll(nullptr) != DriverStatus::Ok) {
            throw std::runtime_error("Virtual feedback unavailable");
        }
    }

    // 功能：查询模型转换后的电机行程。输入：i 为轴号 0～13。输出：与 HAL 相同的限位，越界抛异常。
    const arm_hal::JointLimits& limits(size_t i) const {
        if (i >= joints_.size()) throw std::out_of_range("Joint index");
        return config_.limits[i];
    }

    // 功能：查询轴快照。输入：i 为左七右七的零基序号。输出：只读驱动引用，越界抛出异常。
    const VirtualJoint& joint(size_t i) const { return joints_.at(i); }

private:
    // 功能：同步所有反馈到同一物理时刻。输入：无。输出：更新电机坐标状态与仿真时间戳。
    void sample() {
        const auto snapshot = arm_.state();
        for (int i = 0; i < school::kDof; ++i) {
            auto& state = joints_[i].state;
            state.position = direction[i] * snapshot.q[i];
            state.velocity = direction[i] * snapshot.dq[i];
            state.torque = direction[i] * arm_.lastTorque()[i];
            state.timestamp_ns = static_cast<uint64_t>(std::llround(snapshot.time * 1e9));
        }
    }

    school::SchoolArm& arm_;  // 借用的物理场景，必须长于驱动生命周期。
    std::array<VirtualJoint, school::kDof> joints_{};  // 14 个同步驱动，按板端顺序。
    arm_hal::ArmHalConfig config_;  // 模型行程与执行器限幅，供界面和 HAL 共用。
    std::unique_ptr<arm_hal::ArmHal> hal_;  // 先于驱动析构，单线程定步调用。
};

}  // namespace arm_sim
