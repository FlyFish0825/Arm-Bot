// 柔顺控制增量模块回归：平滑摩擦、速度跟踪与制动、同拍可行状态反馈。
// 全部运动学量使用世界系，单位为 m、rad、s、N、N·m；无需实机或 URDF。
#include "arm_ctrl/control/admittance_controller.hpp"
#include "arm_ctrl/control/impedance_controller.hpp"
#include "arm_ctrl/control/safety_velocity_qp.hpp"
#include "arm_ctrl/control/smooth_friction.hpp"
#include "arm_ctrl/control/velocity_reference.hpp"
#include "arm_ctrl/supervision/qp_command_gate.hpp"
#include "test_support.hpp"
#include <cmath>
#include <limits>

namespace {
using namespace arm_ctrl;

// 功能：验证独立回调与实际阻抗入口，含过零连续、禁用、非法参数；无输入，失败终止测试。
void checkFriction() {
    const auto unit = JointVecFor<3>::Ones().eval();
    SmoothFrictionFor<3> model(unit, 0.1 * unit, 0.02 * unit, 0.5);
    ImpedanceParamsFor<3> p;
    p.friction_model = &SmoothFrictionFor<3>::evaluate;
    p.friction_user = &model;
    ImpedanceControllerFor<3> controller(p);
    ImpedanceInputFor<3> in;
    in.current_pose = in.target_pose = Pose::Identity();
    in.dq << -0.02, 0.0, 0.02;
    JointVecFor<3> tau;
    require(controller.update(in, tau) == ImpedanceStatus::Ok, "smooth friction update");
    require(std::abs(tau[2] - 0.5 * (std::tanh(1.0) + 0.002)) < 1e-12 &&
            tau[0] == -tau[2] && tau[1] == 0.0, "smooth friction curve");
    in.dq[2] = 1e-12;
    require(controller.update(in, tau) == ImpedanceStatus::Ok && std::abs(tau[2]) < 3e-11, "zero crossing");
    p.friction_user = nullptr;
    controller.setParams(p);
    require(controller.update(in, tau) == ImpedanceStatus::Ok && tau.isZero(0.0), "null friction context");
    bool rejected = false;
    try { SmoothFrictionFor<3> bad(unit, unit, 0.0 * unit, 0.5); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "invalid smoothing width");
}

// 功能：对实际求解器逐拍下发正、负方向速度，验证加速、停车、锁定及碰撞边界；无输入，失败终止。
void checkVelocityQP() {
    constexpr double dt = 0.01;  // 周期 [s]。
    JointLimitsFor<2> limits;
    limits.position_min.setConstant(-1.0);
    limits.position_max.setConstant(1.0);
    limits.max_velocity.setConstant(2.0);
    limits.max_acceleration.setConstant(1.5);
    MultiArmVelocityQP<1, 1, 2> qp(dt, {limits});
    decltype(qp)::Input input{};
    auto& task = input.arms[0];
    task.J.topRows<2>().setIdentity();
    task.motion_bounds.emplace();
    auto& b = *task.motion_bounds;
    b.margin.setConstant(0.05);
    b.brake_fraction = 0.6;
    for (double sign : {1.0, -1.0}) {
        task.q.setZero();
        b.previous_dq.setZero();
        task.desired_twist.head<2>().setConstant(sign * 3.0);
        for (int tick = 0; tick < 350; ++tick) {
            const auto result = qp.solve(input);
            require(result.status == VelocityQPStatus::Solved, "braking trajectory infeasible");
            require((result.dq - b.previous_dq).cwiseAbs().maxCoeff() <= 1.5 * dt + 1e-7, "acceleration bound");
            task.q += dt * result.dq;
            b.previous_dq = result.dq;
            require(task.q.cwiseAbs().maxCoeff() <= 0.95 + 1e-8, "position margin");
            require(0.95 - sign * task.q[0] + 1e-7 >= result.dq[0] * result.dq[0] / (2.0 * 0.9),
                    "insufficient braking distance after accepted step");
        }
        require(std::abs(task.q[0] - sign * 0.95) < 1e-5 && b.previous_dq.norm() < 1e-5, "stop at limit");
    }

    task.q.setZero();
    b.previous_dq.setZero();
    task.desired_twist[0] = 2.0;
    input.contact_count = 1;
    input.contacts[0].row[0] = -1.0;
    input.contacts[0].lower_bound = 0.0;
    input.contacts[0].soft = false;
    const auto stopped = qp.solve(input);
    require(stopped.status == VelocityQPStatus::Solved && stopped.dq[0] <= 1e-7,
            "collision row and acceleration box");
    input.contacts[0].lower_bound = 0.5;
    require(qp.solve(input).status == VelocityQPStatus::Infeasible, "conflicting hard bounds");
    input.contact_count = 0;
    task.locked = true;
    task.known_dq[0] = 0.5;
    require(qp.solve(input).status == VelocityQPStatus::Infeasible, "locked arm speed");
    task.locked = false;
    b.previous_dq[0] = std::numeric_limits<double>::quiet_NaN();
    require(qp.solve(input).status == VelocityQPStatus::InvalidInput, "nonfinite previous command");
}

// 功能：检查不同轴数的双臂在单一 QP 内共享跨臂约束，同时分别满足本臂加速度限制。
// 输入：无；第二条臂锁定在已知速度 [rad/s]。输出：约束行或速度界失效时终止。
void checkDualArmBounds() {
    JointLimitsFor<2> left;
    left.position_min.setConstant(-1.0);
    left.position_max.setOnes();
    left.max_velocity.setOnes();
    left.max_acceleration.setOnes();
    JointLimitsFor<1> right;
    right.position_min[0] = -1.0;
    right.position_max[0] = right.max_velocity[0] = right.max_acceleration[0] = 1.0;
    JointGroupVelocityQP<1, 2, 1> qp(0.01, {left, right});
    decltype(qp)::Input input{};
    auto& first = std::get<0>(input.arms);
    auto& second = std::get<1>(input.arms);
    first.J(0, 0) = 1.0;
    first.desired_twist[0] = 1.0;
    first.motion_bounds.emplace();
    second.motion_bounds.emplace();
    second.locked = true;
    second.known_dq[0] = 0.006;
    input.contact_count = 1;
    input.contacts[0].row << -1.0, 0.0, 1.0;
    input.contacts[0].soft = false;
    const auto result = qp.solve(input);
    require(result.status == VelocityQPStatus::Solved && std::abs(result.dq[0] - 0.006) < 1e-7 &&
            std::abs(result.dq[2] - 0.006) < 1e-7, "dual-arm hard collision bound");
    first.motion_bounds->previous_dq[0] = 0.2;
    require(qp.solve(input).status == VelocityQPStatus::Infeasible, "dual-arm acceleration conflict");
}

// 功能：建立非单位基准位姿，核对速度反馈与世界系误差；无输入，断言失败时终止。
void checkTracking() {
    Pose reference = Pose::Identity();
    reference.linear() = Eigen::AngleAxisd(0.8, Eigen::Vector3d::UnitX()).toRotationMatrix();
    Pose goal = reference;
    goal.translation().x() += 0.1;
    goal.linear() = Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitZ()) * reference.linear();
    TwistVec cmd;
    Vec6 gain = Vec6::Constant(2.0);
    require(trackingTwist(goal, reference, TwistVec::Ones(), gain, cmd), "tracking inputs");
    require(std::abs(cmd[0] - 1.2) < 1e-12 && std::abs(cmd[5] - 0.6) < 1e-12, "world tracking");
    const TwistVec saved = cmd;
    gain[0] = -1.0;
    require(!trackingTwist(goal, reference, TwistVec::Zero(), gain, cmd) && cmd == saved, "tracking rollback");
}

// 功能：在自由运行、受阻、解除约束和错误反馈下验证同拍回拉与旋量重建；无输入，失败终止。
void checkPullback() {
    AdmittanceParams p;
    p.dt_s = 0.01;
    p.max_vel_trans = 0.15;
    p.max_vel_rot = 0.4;
    AdmittanceController controller(p), free(p);
    Pose base = Pose::Identity();
    base.linear() = Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitY()).toRotationMatrix();
    require(controller.reset(base) && free.reset(base), "reset");
    AdmittancePullback feedback;
    feedback.gain = 8.0;
    feedback.max_linear = 0.04;
    feedback.max_angular = 0.1;
    Pose target = base, expected = base;
    TwistVec twist, other;
    WrenchVec wrench = WrenchVec::Zero();
    wrench[0] = 2.0;
    wrench[5] = 4.0;
    NoEigenMalloc guard;
    for (int tick = 0; tick < 30; ++tick) {
        feedback.feasible_pose = target;
        require(controller.updateWithFeedback(wrench, feedback, target, twist) == AdmittanceStatus::Ok &&
                free.update(wrench, expected, other) == AdmittanceStatus::Ok, "free update");
        require(target.matrix().isApprox(expected.matrix(), 1e-12) && twist.isApprox(other, 1e-12),
                "synchronized reference changed free trajectory");
    }
    feedback.feasible_pose = target;  // 参考被约束挡住，虚拟动力学持续受外力。
    for (int tick = 0; tick < 500; ++tick) {
        const Pose previous = target;
        require(controller.updateWithFeedback(wrench, feedback, target, twist) == AdmittanceStatus::Ok, "blocked update");
        require(((target.translation() - previous.translation()) / p.dt_s - twist.head<3>()).norm() < 1e-10,
                "pullback translation reconstruction");
        const double speed = twist.tail<3>().norm();
        Eigen::Matrix3d reconstructed = previous.linear();
        if (speed > 0.0) reconstructed = Eigen::AngleAxisd(speed * p.dt_s, twist.tail<3>() / speed) * previous.linear();
        require((reconstructed - target.linear()).norm() < 1e-11, "pullback rotation reconstruction");
        require((target.translation() - feedback.feasible_pose.translation()).norm() < 0.01 &&
                Eigen::AngleAxisd(target.linear() * feedback.feasible_pose.linear().transpose()).angle() < 0.025,
                "virtual reference ran away");
    }
    const Vec6 saved = controller.displacement();
    const TwistVec last = twist;
    const Pose before = target;
    feedback.max_linear = -1.0;
    require(controller.updateWithFeedback(wrench, feedback, target, twist) == AdmittanceStatus::InvalidInput &&
            controller.displacement() == saved && controller.velocity() == last &&
            twist == last && target.matrix() == before.matrix(), "feedback rollback");
    feedback.max_linear = 0.04;
    for (int tick = 0; tick < 30; ++tick) {
        feedback.feasible_pose = target;
        require(controller.updateWithFeedback(wrench, feedback, target, twist) == AdmittanceStatus::Ok, "release");
        require(twist.head<3>().norm() <= p.max_vel_trans + 1e-12 &&
                twist.tail<3>().norm() <= p.max_vel_rot + 1e-12, "release speed cap");
    }
    require(target.translation().x() > before.translation().x() + 0.02, "no motion after release");
}

// 功能：跨 π 后从另一侧的等价姿态参考回拉，检查漂移连续性和旋转校正速率。
// 输入：无；先绕 Z 积分至 3.2 rad 再切换参考。输出：回拉未沿短弧执行时终止。
void checkRotationBranch() {
    AdmittanceParams p;
    p.dt_s = 0.1;
    p.max_vel_rot = 1.0;
    AdmittanceController c(p);
    Pose target = Pose::Identity();
    require(c.reset(target), "rotation branch reset");
    WrenchVec wrench = WrenchVec::Zero();
    wrench[5] = 10.0;
    TwistVec twist;
    for (int tick = 0; tick < 32; ++tick) {
        require(c.update(wrench, target, twist) == AdmittanceStatus::Ok, "rotation build-up");
    }
    c.freeze();
    c.resume();
    AdmittancePullback feedback;
    feedback.gain = 2.0;
    feedback.max_angular = 0.2;
    feedback.feasible_pose.linear() = Eigen::AngleAxisd(3.05, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    require(c.updateWithFeedback(WrenchVec::Zero(), feedback, target, twist) == AdmittanceStatus::Ok &&
            std::abs(c.displacement()[5] - 3.18) < 1e-12 && std::abs(twist[5] + 0.2) < 1e-12,
            "rotation branch jumped across pi");
}

// 功能：用单转轴的解析 FK/J 验证导纳、速度闭环和实际 QP 依靠数据组合。
// 输入：无；先用硬约束挡住转动，再注入不可行约束并解除。输出：失败时终止测试。
void checkConstrainedReference() {
    AdmittanceParams p;
    p.dt_s = 0.01;
    p.max_vel_rot = 0.2;
    AdmittanceController controller(p);
    Pose accepted = Pose::Identity();  // 上一次被接受的虚拟工具目标。
    require(controller.reset(accepted), "initial reference");
    JointLimitsFor<1> limits;
    limits.position_min[0] = -1.0;
    limits.position_max[0] = 1.0;
    limits.max_velocity[0] = 0.5;
    limits.max_acceleration[0] = 2.0;
    MultiArmVelocityQP<1, 1, 1> qp(p.dt_s, {limits});
    decltype(qp)::Input input{};
    auto& task = input.arms[0];
    task.J(5, 0) = 1.0;  // 世界系 Z 转轴，TCP 在轴线上。
    task.motion_bounds.emplace();
    input.contacts[0].row[0] = -1.0;
    input.contacts[0].soft = false;
    AdmittancePullback feedback;
    feedback.gain = 8.0;
    feedback.max_angular = 0.1;
    WrenchVec wrench = WrenchVec::Zero();
    wrench[5] = 3.0;
    const Vec6 tracking_gain = Vec6::Constant(4.0);  // 测试用世界系速度跟踪增益 [1/s]。
    QPCommandGateFor<1> gate; // 本示例用解析仿真提供已停止确认；实机由反馈与驱动保护层确认。
    NoEigenMalloc guard;
    for (int tick = 0; tick < 180; ++tick) {
        feedback.feasible_pose.linear() = Eigen::AngleAxisd(task.q[0], Eigen::Vector3d::UnitZ()).toRotationMatrix();
        if (tick == 101) {
            // 仿真中此前硬约束使关节始终静止；撤除冲突后以已知实际位姿重建参考。
            accepted = feedback.feasible_pose;
            require(controller.reset(accepted) && gate.rearm(true, task.motion_bounds->previous_dq, 1e-7),
                    "explicit rearm after protection");
        }
        auto trial = controller;  // 下游接受后提交这一拍的虚拟状态。
        Pose next;
        TwistVec feedforward;
        require(trial.updateWithFeedback(wrench, feedback, next, feedforward) == AdmittanceStatus::Ok,
                "admittance trial");
        require(trackingTwist(accepted, feedback.feasible_pose, feedforward, tracking_gain, task.desired_twist),
                "velocity reference");
        input.contact_count = tick <= 100 ? 1 : 0;
        input.contacts[0].lower_bound = tick == 100 ? 1.0 : 0.0;
        const auto result = qp.solve(input);
        // 制动单独求解，保留本拍的关节边界和硬碰撞行。
        const auto decision = gate.dispatch(result, task.q, p.dt_s, false, [&] { return qp.solveBrake(input); });
        if (tick == 100) {
            require(result.status == VelocityQPStatus::Infeasible && decision.action == MotionAction::Protect &&
                    !decision.reference && !gate.allowIntegration(), "no feasible brake: request drive protection");
            continue;
        }
        require(decision.action == MotionAction::Track && decision.reference, "valid reference rejected");
        controller = trial;
        accepted = next;
        task.q = decision.reference->q;
        task.motion_bounds->previous_dq = decision.reference->dq;
        if (tick < 100) {
            require(task.q[0] <= 1e-7 && controller.displacement()[5] < 0.025, "blocked lag");
        }
    }
    require(task.q[0] > 0.05, "reference did not advance on release");
}
}  // namespace

// 功能：执行全部增量控制测试；无输入，全部通过时返回 0。
int main() {
    checkFriction();
    checkVelocityQP();
    checkDualArmBounds();
    checkTracking();
    checkPullback();
    checkRotationBranch();
    checkConstrainedReference();
    return 0;
}
