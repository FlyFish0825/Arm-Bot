// 第二阶段独立及组合验证：关节导纳、外力矩估计、参数渐变、模式交接、漂移与 QP 停止。
// 全部为固定周期软件测试；位置/速度为关节 rad、rad/s，力矩为 N·m。
#include "arm_ctrl/control/joint_admittance_controller.hpp"
#include "arm_ctrl/control/admittance_controller.hpp"
#include "arm_ctrl/control/external_torque_observer.hpp"
#include "arm_ctrl/control/parameter_ramp.hpp"
#include "arm_ctrl/control/impedance_controller.hpp"
#include "arm_ctrl/control/position_controller.hpp"
#include "arm_ctrl/supervision/drift_freeze.hpp"
#include "arm_ctrl/supervision/mode_transition.hpp"
#include "arm_ctrl/supervision/qp_command_gate.hpp"
#include "test_support.hpp"
#include <limits>

namespace {
using namespace arm_ctrl;

// 功能：构造对称关节限位与标称运动能力；无输入，返回用于软件验证的 N 轴约束。
template<int N>
JointLimitsFor<N> limits() {
    JointLimitsFor<N> l;
    l.position_min.setConstant(-1); l.position_max.setOnes();
    l.max_velocity.setConstant(2); l.max_acceleration.setConstant(2);
    return l;
}

// 功能：验证电流符号、滤波响应、动态死区与有条件学习，再用观测力矩驱动真实关节导纳入口。
// 输入：无；输出：数值不符时终止测试。
void checkObserverAndJoint() {
    TorqueObserverParamsFor<2> p;
    p.nm_per_amp << 2, -3;
    p.filter_time = 0;
    ExternalTorqueObserverFor<2> observer(0.01, p);
    JointVecFor<2> model, current, dq, estimate;
    model << 5, 4; current << 2, -1; dq.setZero();
    require(observer.update(model, current, dq, estimate) && estimate.isApprox(JointVecFor<2>::Ones()), "signed residual");
    JointAdmittanceGainsFor<2> gains;
    gains.D.setConstant(10); gains.K.setConstant(25);
    JointAdmittanceControllerFor<2> joint(0.01, gains, limits<2>());
    ArmStateFor<2> reference;
    require(!joint.update(estimate, reference) && joint.reset(reference), "joint reset");
    {
        NoEigenMalloc guard;
        for (int i = 0; i < 500; ++i) require(joint.update(estimate, reference), "joint admittance");
    }
    require((reference.q.array() - 0.04).abs().maxCoeff() < 1e-8 && reference.dq.norm() < 1e-7, "joint F/K");
    const auto previous = reference;
    require(joint.update(estimate, reference, true) && reference.q == previous.q && reference.dq.isZero(0), "joint paused");
    auto unstable = gains; unstable.D[1] = 201;
    require(!joint.setGains(unstable), "joint unstable gains");
    gains.D.setZero(); gains.K.setZero();
    require(joint.setGains(gains), "joint free mass");
    estimate.setConstant(100);
    for (int i = 0; i < 100; ++i) require(joint.update(estimate, reference), "joint limit");
    require(reference.q == limits<2>().position_max && reference.dq.isZero(0), "no outward feedforward");
    estimate.setConstant(-1);
    require(joint.update(estimate, reference) && reference.dq[0] < 0 && reference.q[0] < 1, "immediate reversal");
    const auto good = reference;
    estimate[1] = std::numeric_limits<double>::quiet_NaN();
    require(!joint.update(estimate, reference) && reference.q == good.q && reference.dq == good.dq, "joint rollback");

    p.static_zone.setConstant(0.5); p.moving_zone.setConstant(0.1);
    p.bias_time = 0.1; p.filter_time = 0.01 / std::log(2.0);
    ExternalTorqueObserverFor<2> filtered(0.01, p);
    require(filtered.update(model, current, dq, estimate) && estimate.isZero(1e-12), "filter and static deadzone");
    for (int i = 0; i < 200; ++i) require(filtered.update(model, current, dq, estimate), "contact hold");
    require(filtered.bias().isZero(0) && std::abs(estimate[0] - 0.5) < 1e-10, "sustained contact preserved");
    dq.setOnes();
    require(filtered.update(model, current, dq, estimate, true) && estimate[0] > 0.89 && filtered.bias().isZero(0),
            "moving threshold and learning gate");
    dq.setZero();
    for (int i = 0; i < 200; ++i) require(filtered.update(model, current, dq, estimate, true), "unloaded learning");
    require(filtered.bias().isApprox(JointVecFor<2>::Ones(), 1e-8) && estimate.isZero(0), "bias converged");
    const auto saved = filtered.bias();
    estimate.setConstant(9); current[1] = std::numeric_limits<double>::max();
    require(!filtered.update(model, current, dq, estimate, true) && filtered.bias() == saved &&
            (estimate.array() == 9).all(), "observer overflow rollback");
}

// 功能：验证六维笛卡尔参数组的中间稳定性及在线改目标，非法目标和中间值均须原子拒绝。
// 输入：无；输出：任一速率、端点或回滚行为错误时终止。
void checkRamp() {
    // 输入：三个标量依次为测试用各向同性 M/D/K；输出：固定周期六轴增益能否生效。
    auto valid = [](const JointVecFor<3>& v) {
        const Vec6 m = Vec6::Constant(v[0]), d = Vec6::Constant(v[1]), k = Vec6::Constant(v[2]);
        return validAdmittanceGains(m, d, k, 0.01);
    };
    JointVecFor<3> start, target, rate; start << 1, 10, 100; target << 2, 30, 200; rate << 2, 5, 100;
    ParameterRampFor<3, decltype(valid)> ramp(start, rate, valid);
    AdmittanceParams p; p.dt_s = 0.01;
    AdmittanceController adm(p);
    require(ramp.request(target), "ramp target");
    for (int i = 0; i < 450; ++i) {
        const auto before = ramp.applied();
        require(ramp.step(0.01), "ramp step");
        require(((ramp.applied()-before).cwiseAbs().array() <= rate.array()*0.01+1e-12).all(), "ramp slew");
        p.M.setConstant(ramp.applied()[0]); p.D.setConstant(ramp.applied()[1]); p.K.setConstant(ramp.applied()[2]);
        adm.setGains(p);
    }
    require(ramp.applied() == target && ramp.request(start), "ramp endpoint and retarget");
    target[1] = 1e8;
    require(!ramp.request(target) && ramp.requested() == start, "reject unstable request");
    // 输入：标量参数；输出：中间禁区以外合法，用于验证失败时不提交。
    auto permitted = [](const JointVecFor<1>& v) { return v[0] != 0.5; };
    ParameterRampFor<1, decltype(permitted)> split(JointVecFor<1>::Zero(), JointVecFor<1>::Ones(), permitted);
    require(split.request(JointVecFor<1>::Ones()) && !split.step(0.5) && split.applied().isZero(0), "midpoint rejection");
}

// 功能：遍历五种模式的所有交接，检查起始总力矩、暂停标志、终点及中途重定向。
// 输入：无；输出：断言失败时终止；驱动统一接受各轴力矩。
void checkModes() {
    const ComplianceMode modes[] = {ComplianceMode::Position, ComplianceMode::JointAdmittance, ComplianceMode::CartesianAdmittance,
                                    ComplianceMode::JointImpedance, ComplianceMode::CartesianImpedance};
    ArmStateFor<2> measured; measured.q.setConstant(0.3); measured.dq.setConstant(-0.2);
    for (auto from : modes) for (auto to : modes) {
        ModeTransitionFor<2> handoff(from);
        ArmStateFor<2> reference;
        JointVecFor<2> last = JointVecFor<2>::Constant(-2), tau;
        const JointVecFor<2> gain = JointVecFor<2>::Ones();
        const JointVecFor<2> feed = JointVecFor<2>::Constant(4);
        // 输入：目标模式与实测状态；输出：把关节参考初始化到该状态并确认模式。
        auto seed = [&](ComplianceMode m, const ArmStateFor<2>& current) { reference = current; return m == to; };
        require(handoff.begin(to, measured, last, 0.04, seed), "mode seed");
        int integrations = 0;
        // 输入：模式及积分许可；输出：总力矩及计算状态，暂停期间仅计算伺服与前馈。
        auto evaluate = [&](ComplianceMode m, bool advance, JointVecFor<2>& out) {
            integrations += advance;
            return m == to && jointServoTorque(reference, measured, gain, gain, feed, out);
        };
        for (int tick = 0; tick < 5; ++tick) {
            require(handoff.step(0.01, evaluate, tau) && integrations == 0, "paused handoff");
            if (tick == 0) require(tau == last, "first command discontinuity");
            require(tau.minCoeff() >= -2 && tau.maxCoeff() <= 4, "handoff overshoot");
        }
        require(tau == feed && !handoff.blending() && handoff.step(0.01, evaluate, tau) && integrations == 1,
                "handoff endpoint and resume");
        require(handoff.begin(to, measured, last, 0.1, seed) && handoff.step(0.02, evaluate, tau) &&
                handoff.step(0.02, evaluate, tau), "interrupted transition");
        const auto sent = tau;
        require(handoff.begin(to, measured, sent, 0.2, seed) && handoff.step(0.02, evaluate, tau) &&
                tau == sent, "reseed from actual last command");
    }
}

// 功能：用真实的位置插补、两类导纳与阻抗接口串行交接同一个单轴力矩端口。
// 输入：无；夹具使用绕 Z 的解析 FK，停留于 0.1 rad。输出：任一适配器失效或首拍跳变时终止。
void checkControllerAdapters() {
    constexpr double dt = 0.002;
    auto l = limits<1>(); l.max_jerk[0] = 10;
    ArmStateFor<1> measured, ref; measured.q[0] = 0.1;
    JointMotionStateFor<1> position_ref;
    PositionControllerFor<1> position(dt, l);
    JointAdmittanceControllerFor<1> joint(dt, {}, l);
    AdmittanceController cart(AdmittanceParams{});
    ImpedanceParamsFor<1> gains; gains.K[5] = 2;
    ImpedanceControllerFor<1> impedance(gains);
    ImpedanceInputFor<1> imp;
    imp.current_pose = Pose::Identity();
    imp.current_pose.linear() = Eigen::AngleAxisd(measured.q[0], Eigen::Vector3d::UnitZ()).toRotationMatrix();
    imp.J(5,0) = 1;
    const JointVecFor<1> kp = JointVecFor<1>::Constant(10), kd = JointVecFor<1>::Ones();
    const JointVecFor<1> gravity = JointVecFor<1>::Constant(0.15);
    const JointVecFor<1> external = JointVecFor<1>::Constant(0.3);
    ModeTransitionFor<1> handoff(ComplianceMode::Position);
    JointVecFor<1> sent = gravity;
    // 切换回调：从同一实测状态和 FK 初始化目标模式，返回复位是否成功。
    auto seed = [&](ComplianceMode mode, const ArmStateFor<1>& state) {
        ref = state;
        position_ref.q = state.q; position_ref.dq = state.dq;
        imp.target_pose = imp.current_pose;
        if (mode == ComplianceMode::Position)
            return position.reset(position_ref) && position.setTarget(JointVecFor<1>::Constant(0.2));
        if (mode == ComplianceMode::JointAdmittance) return joint.reset(state);
        if (mode == ComplianceMode::CartesianAdmittance) return cart.reset(imp.current_pose);
        return true;
    };
    // 力矩适配回调：暂停时只计算当前参考的总力矩，交接完成后才推进目标；返回计算状态。
    auto evaluate = [&](ComplianceMode mode, bool advance, JointVecFor<1>& out) {
        if (mode == ComplianceMode::CartesianImpedance) {
            imp.gravity_nm = gravity;
            if (advance) imp.target_pose.linear() = Eigen::AngleAxisd(0.15, Eigen::Vector3d::UnitZ()).toRotationMatrix();
            return impedance.update(imp, out) == ImpedanceStatus::Ok;
        }
        if (advance && mode == ComplianceMode::Position) {
            const auto status = position.update(position_ref);
            if (status != PositionStepStatus::Working && status != PositionStepStatus::Finished) return false;
            ref.q = position_ref.q; ref.dq = position_ref.dq;
        } else if (advance && mode == ComplianceMode::JointAdmittance) {
            if (!joint.update(external, ref)) return false;
        } else if (advance && mode == ComplianceMode::CartesianAdmittance) {
            Pose target;
            TwistVec twist;
            WrenchVec wrench = WrenchVec::Zero(); wrench[5] = external[0];
            if (cart.update(wrench, target, twist) != AdmittanceStatus::Ok) return false;
            ref.q[0] = std::atan2(target.linear()(1,0), target.linear()(0,0));
            ref.dq[0] = twist[5];
        } else if (advance && mode == ComplianceMode::JointImpedance) {
            ref.q[0] = 0.15;
        }
        return jointServoTorque(ref, measured, kp, kd, gravity, out);
    };
    for (auto mode : {ComplianceMode::JointAdmittance, ComplianceMode::CartesianAdmittance,
                      ComplianceMode::JointImpedance, ComplianceMode::CartesianImpedance, ComplianceMode::Position}) {
        const auto previous = sent;
        require(handoff.begin(mode, measured, sent, 2 * dt, seed), "seed real controller");
        for (int tick = 0; tick < 10; ++tick) {
            require(handoff.step(dt, evaluate, sent), "common torque adapter");
            if (tick == 0) require(sent == previous, "real handoff first sample");
        }
        require(sent[0] > gravity[0], "destination controller advances after handoff");
    }
}

// 功能：验证漂移滞回、冻结时继续回拉，以及接触期间禁止解冻；无输入，失败终止。
void checkDrift() {
    DriftFreeze gate(0.02, 0.005, 0.15, 0.03, 0.03);
    require(!gate.update(0.03, 0, 0.01, true) && !gate.update(0, 0, 0.01, true), "reset drift timer");
    for (int i = 0; i < 2; ++i) require(!gate.update(0.03, 0, 0.01, true), "drift dwell");
    require(gate.update(0.03, 0, 0.01, true), "freeze");
    AdmittanceController adm(AdmittanceParams{});
    Pose x = Pose::Identity(); adm.reset(x);
    AdmittancePullback f; f.gain = 8; f.max_linear = 0.05; f.feasible_pose.translation().x() = 0.03;
    WrenchVec wrench = WrenchVec::Zero(); wrench[1] = 10;
    TwistVec v;
    for (int i = 0; i < 900; ++i) {
        f.suspend_dynamics = gate.update((x.translation()-f.feasible_pose.translation()).norm(), 0, 0.002, false);
        require(f.suspend_dynamics && adm.updateWithFeedback(wrench, f, x, v) == AdmittanceStatus::Ok, "pull while suspended");
    }
    require(x.translation().x() > 0.025 && x.translation().y() == 0, "only pullback moved");
    require(!gate.update(0.004, 0.02, 0.002, true), "release");
    f.suspend_dynamics = false;
    require(adm.updateWithFeedback(wrench, f, x, v) == AdmittanceStatus::Ok && v[1] > 0, "dynamics resumed");
}

// 功能：在非零初速下验证真正的受约束制动、软约束授权和保护锁存；无输入，失败终止。
void checkBrake() {
    const auto l = limits<1>();
    MultiArmVelocityQP<1, 1, 1> qp(0.1, {l});
    decltype(qp)::Input in{};
    auto& t = in.arms[0]; t.J(0,0) = 1; t.motion_bounds.emplace();
    auto& b = *t.motion_bounds; b.previous_dq[0] = 0.5; b.brake_fraction = 0.5;
    QPCommandGateFor<1> gate;
    VelocityQPResultFor<1> failed;
    failed.status = VelocityQPStatus::Infeasible;
    failed.dq[0] = 0.5; // 故意给失败结果残留旧速，门控必须忽略。
    // 输入：本拍的实时输入由闭包捕获；输出：保留全部约束、以静止为目标的制动解。
    auto brake = [&] { return qp.solveBrake(in); };
    auto act = gate.dispatch(failed, t.q, 0.1, false, brake);
    require(act.action == MotionAction::Brake && act.reference && std::abs(act.reference->dq[0] - 0.4) < 1e-7 &&
            std::abs(act.reference->q[0] - 0.04) < 1e-7 && !gate.allowIntegration(), "first deceleration");
    require(!gate.rearm(true, b.previous_dq, 1e-5), "moving rearm");
    for (int i=0; i<4; ++i) {
        t.q = act.reference->q; b.previous_dq = act.reference->dq;
        act = gate.continueBraking(t.q, 0.1, brake);
        require(act.action == MotionAction::Brake && act.reference &&
                std::abs(act.reference->dq[0] - std::max(0.0, 0.3 - 0.1*i)) < 1e-7, "brake to rest");
    }
    require(gate.rearm(true, act.reference->dq, 1e-6), "stopped rearm");
    t.q.setZero(); b.previous_dq[0] = 0.5;
    in.contact_count = 1; in.contacts[0].row[0] = 1; in.contacts[0].lower_bound = 0.5; in.contacts[0].soft = false;
    require(brake().status == VelocityQPStatus::Infeasible, "cannot keep sending old speed");
    act = gate.dispatch(failed, t.q, 0.1, false, brake);
    require(act.action == MotionAction::Protect && !act.reference, "no feasible brake");
    failed.status = VelocityQPStatus::Solved;
    require(!gate.dispatch(failed, t.q, 0.1, true, brake).reference, "protection latched");
    require(gate.rearm(true, JointVecFor<1>::Zero(), 1e-6), "explicit rearm");
    in.contact_count = 0;
    failed.status = VelocityQPStatus::SoftConstraintViolated;
    require(gate.dispatch(failed, t.q, 0.1, true, brake).action == MotionAction::Track, "authorized soft");
    require(gate.dispatch(failed, t.q, 0.1, false, brake).action == MotionAction::Brake, "rejected soft");
    failed.status = VelocityQPStatus::SolverFailure;
    require(!gate.dispatch(failed, t.q, 0.1, false, brake).reference, "solver failure");

    // 制动能力很小时，真实可行的减速量可以小于求解容差；不应误判为重发旧速。
    auto slow = l;
    slow.max_acceleration[0] = 0.00001;
    MultiArmVelocityQP<1, 1, 1> slow_qp(0.1, {slow});
    b.brake_fraction = 1;
    b.previous_dq[0] = 0.001;
    const auto gentle = slow_qp.solveBrake(in);
    require(gentle.status == VelocityQPStatus::Solved && std::abs(gentle.dq[0] - 0.000999) < 1e-8,
            "resolvable sub-tolerance deceleration");
}
} // namespace

// 功能：运行第二阶段回归；无输入，全部通过返回 0。
int main() {
    checkObserverAndJoint();
    checkRamp();
    checkModes();
    checkControllerAdapters();
    checkDrift();
    checkBrake();
    return 0;
}
