// 全库组合零堆内存分配回归测试（仅 MinGW x64 下通过链接器 --wrap 钩子运行）：
// 验证 RBDL + Ruckig + DAQP（含单/双/三臂及 6+7+8 混合 QP）、差分 IK、盒约束 QP 逆解、笛卡尔轨迹、
// 力矩变化率限制、关节导纳、外力矩观测、参数渐变、平滑摩擦、导纳回拉、漂移冻结、模式交接与 QP 命令门控
// 在初始化完成后连续 1000 步不产生任何堆分配。
#include "arm_ctrl/control/admittance_controller.hpp"
#include "arm_ctrl/control/cartesian_trajectory.hpp"
#include "arm_ctrl/control/external_torque_observer.hpp"
#include "arm_ctrl/control/joint_admittance_controller.hpp"
#include "arm_ctrl/control/parameter_ramp.hpp"
#include "arm_ctrl/control/position_controller.hpp"
#include "arm_ctrl/control/safety_velocity_qp.hpp"
#include "arm_ctrl/control/smooth_friction.hpp"
#include "arm_ctrl/control/torque_rate_limiter.hpp"
#include "arm_ctrl/control/velocity_reference.hpp"
#include "arm_ctrl/kinematics/box_qp_ik.hpp"
#include "arm_ctrl/kinematics/differential_ik.hpp"
#include "arm_ctrl/model/robot_model.hpp"
#include "arm_ctrl/supervision/drift_freeze.hpp"
#include "arm_ctrl/supervision/mode_transition.hpp"
#include "arm_ctrl/supervision/qp_command_gate.hpp"
#include "serial_chain_fixture.hpp"
#include "test_support.hpp"

#include <cstddef>

namespace {

bool counting = false;       // 分配计数开关：仅在主控制循环验证期间开启。
std::size_t allocations = 0; // 统计在开启期间拦截到的 C/C++ 堆分配次数。

// 功能：在计数激活时累加一次堆分配计数。
void countAllocation() {
    if (counting) {
        ++allocations;
    }
}

// 参数渐变用的恒真校验器：只要求候选值有限，不分配内存、不抛异常。
struct FiniteValidator {
    // 功能：判断候选参数是否全部有限。
    // 输入：value - 候选参数向量。
    // 输出：全部有限返回 true。
    bool operator()(const arm_ctrl::JointVec& value) const { return value.allFinite(); }
};

// 多轴混合探测夹具：封装单条 JointCount 轴臂的模型、插补器与目标生成逻辑。
template <int JointCount>
struct AxisProbe {
    arm_ctrl::RobotModelFor<JointCount> model{arm_ctrl::test::serialChain<JointCount>()};  // 运动学模型。
    arm_ctrl::JointLimitsFor<JointCount> limits = arm_ctrl::test::limitsFor(model);         // 关节限位。
    arm_ctrl::PositionControllerFor<JointCount> position{0.002, limits};                    // Ruckig 插补器。
    arm_ctrl::JointMotionStateFor<JointCount> ref{model.home()};                            // 当前参考状态。

    // 功能：重置插补起点并设定末轴 +0.2 rad 目标。
    AxisProbe() {
        auto target = model.home();
        target[JointCount - 1] += 0.2;
        require(position.reset(ref) && position.setTarget(target), "could not initialize multi-axis OTG");
    }

    // 功能：推进一步插补，并用最新构型填充对应的速度 QP 任务结构体。
    // 输入/输出：task - 写入 q、工具雅可比 J 与期望旋量 desired_twist；返回值 - 插补正常进行或完成返回 true。
    bool step(arm_ctrl::ArmVelocityTaskFor<JointCount>& task) {
        const auto status = position.update(ref);
        const auto kin = model.kinematics(ref.q);
        task.q = ref.q;
        task.J = model.toolJacobian(kin);
        task.desired_twist = task.J * ref.dq;
        return status == arm_ctrl::PositionStepStatus::Working || status == arm_ctrl::PositionStepStatus::Finished;
    }
};

}  // namespace

// GNU/MinGW 链接器重定位静态库对 C 分配器（malloc/calloc/realloc）及 C++ new（_Znwy/_Znay）的调用。
extern "C" {
void* __real_malloc(std::size_t);
void* __real_calloc(std::size_t, std::size_t);
void* __real_realloc(void*, std::size_t);
void* __real__Znwy(std::size_t);
void* __real__Znay(std::size_t);

void* __wrap_malloc(std::size_t size) {
    countAllocation();
    return __real_malloc(size);
}
void* __wrap_calloc(std::size_t count, std::size_t size) {
    countAllocation();
    return __real_calloc(count, size);
}
void* __wrap_realloc(void* buffer, std::size_t size) {
    countAllocation();
    return __real_realloc(buffer, size);
}
void* __wrap__Znwy(std::size_t size) {
    countAllocation();
    return __real__Znwy(size);
}
void* __wrap__Znay(std::size_t size) {
    countAllocation();
    return __real__Znay(size);
}
}

// 功能：先自检分配拦截钩子确实生效，再在 1000 个实时控制步内校验全部路径零堆分配。
// 输入：无。
// 输出：1000 步全部成功且拦截到 0 次分配时返回 0，否则终止测试。
int main() {
    using namespace arm_ctrl;
    constexpr double dt = 0.002;
    const RobotModel robot;

    JointLimits limits;
    limits.position_min = -robot.angleLimits();
    limits.position_max = robot.angleLimits();
    limits.max_velocity.setConstant(2.0);
    limits.max_acceleration.setConstant(10.0);
    limits.max_jerk.setConstant(80.0);

    // 1. 在计数开始前完成所有控制器、模型和 QP 工作区构造。
    PositionController trajectory(dt, limits);
    SafetyVelocityQP qp(dt, {limits, limits});
    MultiArmVelocityQP<1, 0> single_qp(dt, {limits});
    MultiArmVelocityQP<3, 24> three_qp(dt, {limits, limits, limits});
    AxisProbe<7> seven;
    AxisProbe<8> eight;
    using MixedQP = JointGroupVelocityQP<16, 6, 7, 8>;
    MixedQP mixed_qp(dt, {limits, seven.limits, eight.limits});
    JointMotionState ref{robot.home()};
    require(trajectory.reset(ref), "allocation test trajectory initialization failed");
    JointVec target = robot.home();
    target[1] += 0.35;
    require(trajectory.setTarget(target), "allocation test target rejected");

    // 1b. 新增模块同样在计数前构造并完成复位。
    BoxQPIK box_ik;
    CartesianTrajectory cartesian(dt, CartesianLimits{});
    TorqueRateLimitParamsFor<kArmDof> rate_params;
    rate_params.max_rate.setConstant(500.0);
    TorqueRateLimiterFor<kArmDof> torque_limiter(rate_params);
    JointAdmittanceGainsFor<kArmDof> joint_admittance_gains;
    JointAdmittanceControllerFor<kArmDof> joint_admittance(dt, joint_admittance_gains, limits);
    TorqueObserverParamsFor<kArmDof> observer_params;
    ExternalTorqueObserverFor<kArmDof> observer(dt, observer_params);
    ParameterRampFor<kArmDof, FiniteValidator> ramp(JointVec::Zero(), JointVec::Constant(1.0),
                                                   FiniteValidator{});
    DriftFreeze drift(0.05, 0.02, 0.1, 0.05, 0.5);
    ModeTransitionFor<kArmDof> transition(ComplianceMode::Position);
    QPCommandGateFor<kArmDof> gate;
    SmoothFrictionFor<kArmDof> friction(JointVec::Constant(0.5), JointVec::Constant(0.1),
                                        JointVec::Constant(0.05), 0.8);
    AdmittanceController admittance(AdmittanceParams{});

    const Pose home_pose = robot.kinematics(robot.home()).T_world_tool;
    Pose ik_target = home_pose;
    ik_target.translation().x() += 0.01;  // 让盒约束 QP 逆解真正走迭代与 QP 求解路径。
    Pose cartesian_target = home_pose;
    cartesian_target.translation().y() -= 0.05;
    const ArmStateFor<kArmDof> measured{robot.home(), JointVec::Zero()};
    require(cartesian.reset(home_pose) && cartesian.setTarget(cartesian_target),
            "cartesian trajectory initialization failed");
    require(torque_limiter.reset(JointVec::Zero()), "torque rate limiter reset failed");
    require(joint_admittance.reset(measured), "joint admittance reset failed");
    require(observer.reset(), "torque observer reset failed");
    require(ramp.request(JointVec::Constant(0.5)), "parameter ramp request failed");
    require(admittance.reset(home_pose), "admittance reset failed");
    require(transition.begin(ComplianceMode::JointImpedance, measured, JointVec::Zero(), 0.5,
                             [](ComplianceMode, const ArmStateFor<kArmDof>&) { return true; }),
            "mode transition begin failed");

    // 2. 防止分配钩子未被正确链接时测试误通过：主动 malloc 一次确认计数加 1。
    void* (*volatile allocator)(std::size_t) = &std::malloc;
    counting = true;
    void* probe = allocator(16);
    counting = false;
    std::free(probe);
    require(allocations == 1, "allocation counting hook was not active");

    // 3. 开启计数并连续运行 1000 步三库组合调用，验证运行期零堆内存分配。
    allocations = 0;
    counting = true;
    bool valid = true;
    DualArmQPInput request;
    request.contact_count = 1;
    request.contacts[0].row[0] = -1.0;
    request.contacts[0].row[kArmDof] = 1.0;
    MultiArmVelocityQP<1, 0>::Input single_request{};
    MultiArmVelocityQP<3, 24>::Input three_request{};
    three_request.contact_count = 1;
    three_request.contacts[0].row[0] = -1.0;
    three_request.contacts[0].row[2 * kArmDof] = 1.0;
    three_request.arms[1].locked = true;
    MixedQP::Input mixed_input{};
    JointVec dq_differential;
    JointVec q_ik;
    Pose cartesian_pose;
    TwistVec cartesian_twist;
    JointVec tau_limited;
    JointVec torque_estimate;
    JointVec friction_tau;
    JointVec transition_tau;
    ArmStateFor<kArmDof> joint_admittance_out;
    Pose admittance_pose;
    TwistVec admittance_twist;
    TwistVec tracking_twist;
    AdmittancePullback feedback;
    feedback.gain = 5.0;
    feedback.max_linear = 0.05;
    feedback.max_angular = 0.2;
    for (int i = 0; i < 1000; ++i) {
        const auto step = trajectory.update(ref);
        const auto kin = robot.kinematics(ref.q);
        const auto J = robot.toolJacobian(kin);
        const auto G = robot.gravity(kin);
        const auto M = robot.massMatrix(kin);
        const Eigen::Vector3d p = kin.T_world_link[2].translation();
        const auto Jp = robot.pointJacobian(kin, 2, p);
        const auto differential_status = differentialIK(robot, ref.q, J * ref.dq, dq_differential);
        for (auto& arm : request.arms) {
            arm.q = ref.q;
            arm.J = J;
        }
        request.arms[0].desired_twist = J * ref.dq;
        request.contacts[0].lower_bound = (i % 2 == 0) ? 0.10 : 0.20;
        const auto solution = qp.solve(request);
        single_request.arms[0] = request.arms[0];
        const auto single_solution = single_qp.solve(single_request);
        three_request.arms[0] = request.arms[0];
        three_request.arms[2] = request.arms[1];
        three_request.contacts[0].lower_bound = request.contacts[0].lower_bound;
        const auto three_solution = three_qp.solve(three_request);
        std::get<0>(mixed_input.arms) = request.arms[0];
        const bool mixed_ready = seven.step(std::get<1>(mixed_input.arms)) &&
                                 eight.step(std::get<2>(mixed_input.arms));
        const auto mixed_solution = mixed_qp.solve(mixed_input);

        // 新增模块的每拍调用。
        const auto ik_status = box_ik.solve(robot, ik_target, ref.q, q_ik);
        const auto cartesian_status = cartesian.update(cartesian_pose, cartesian_twist);
        const bool limiter_ok = torque_limiter.update(G, dt, tau_limited);
        const bool joint_admittance_ok = joint_admittance.update(G, joint_admittance_out);
        const bool observer_ok = observer.update(G, JointVec::Zero(), ref.dq, torque_estimate);
        const bool ramp_ok = ramp.step(dt);
        const bool drift_frozen = drift.update(0.0, 0.0, dt, true);
        const bool transition_ok = transition.step(
            dt, [](ComplianceMode, bool, JointVec& tau) { tau.setZero(); return true; },
            transition_tau);
        SmoothFrictionFor<kArmDof>::evaluate(ref.dq, &friction, friction_tau);
        const bool tracking_ok = trackingTwist(cartesian_pose, kin.T_world_tool, cartesian_twist,
                                               Vec6::Constant(5.0), tracking_twist);
        feedback.feasible_pose = kin.T_world_tool;
        const auto admittance_status =
            admittance.updateWithFeedback(WrenchVec::Zero(), feedback, admittance_pose, admittance_twist);
        const auto decision = gate.dispatch(single_solution, ref.q, dt, true, [&]() {
            return single_qp.solveBrake(single_request);
        });

        if ((step != PositionStepStatus::Working && step != PositionStepStatus::Finished) ||
            !G.allFinite() || !M.allFinite() || !Jp.allFinite() ||
            differential_status != DifferentialIKStatus::Solved || !dq_differential.allFinite() ||
            solution.status != VelocityQPStatus::Solved ||
            single_solution.status != VelocityQPStatus::Solved ||
            three_solution.status != VelocityQPStatus::Solved || !mixed_ready ||
            mixed_solution.status != VelocityQPStatus::Solved ||
            (ik_status != BoxQPIKStatus::Converged && ik_status != BoxQPIKStatus::MaxIterations) ||
            !q_ik.allFinite() ||
            (cartesian_status != CartesianStepStatus::Working &&
             cartesian_status != CartesianStepStatus::Finished) ||
            !limiter_ok || !joint_admittance_ok || !observer_ok || !ramp_ok || !transition_ok ||
            !tracking_ok || !friction_tau.allFinite() || drift_frozen ||
            (admittance_status != AdmittanceStatus::Ok &&
             admittance_status != AdmittanceStatus::Leashed) ||
            decision.action != MotionAction::Track || !decision.reference.has_value()) {
            valid = false;
            break;
        }
    }

    // 4. 单独覆盖受控停止路径：门控进入制动后每拍重新规划，验证该分支同样零堆分配。
    single_request.arms[0].motion_bounds.emplace();
    single_request.arms[0].motion_bounds->previous_dq = ref.dq;
    for (int i = 0; i < 100 && valid; ++i) {
        const auto decision = gate.continueBraking(ref.q, dt, [&]() {
            return single_qp.solveBrake(single_request);
        });
        if (decision.action == MotionAction::Protect) {
            valid = false;
        }
    }
    counting = false;
    require(valid, "one of the library calls failed in the combined allocation test");
    std::cout << "RBDL + Ruckig + DAQP (including 6 + 7 + 8 joints) + compliance/supervision modules, "
              << "1000 steps: " << allocations << " intercepted allocations\n";
    require(allocations == 0, "a tested library path allocated heap memory after initialization");
    return 0;
}
