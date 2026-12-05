// 多自由度模板泛化与异构多臂联合 QP 单元测试：
// 验证 7 轴、8 轴下的 FK/雅可比/动力学/IK/Ruckig/DAQP 全链路，以及 6+7+8 轴（21 变量）异构混合 QP。
#include "arm_ctrl/kinematics/inverse_kinematics.hpp"
#include "arm_ctrl/control/position_controller.hpp"
#include "arm_ctrl/control/safety_velocity_qp.hpp"
#include "serial_chain_fixture.hpp"
#include "test_support.hpp"

#include <cmath>
#include <tuple>

using namespace arm_ctrl;

namespace {

// 功能：对任意关节数 JointCount 的串联机械臂运行全套模块端到端验证（零堆分配）。
// 输入：模板参数 JointCount - 待测自由度数（如 7 或 8）。
// 输出：无（失败时由 require 终止测试）。
template <int JointCount>
void checkChain() {
    using Vector = JointVecFor<JointCount>;
    const RobotModelFor<JointCount> model(test::serialChain<JointCount>());
    const auto limits = test::limitsFor(model);
    PositionControllerFor<JointCount> position(0.002, limits);
    [[maybe_unused]] const NoEigenMalloc guard;

    // 1. 中心差分核对 6 x JointCount 工具雅可比及末连杆点雅可比。
    const Vector q = model.home();
    const auto kin = model.kinematics(q);
    const auto J = model.toolJacobian(kin);
    static_assert(decltype(J)::RowsAtCompileTime == 6 && decltype(J)::ColsAtCompileTime == JointCount);
    constexpr double h = 1e-6;
    for (int axis = 0; axis < JointCount; ++axis) {
        const Vector increment = h * Vector::Unit(axis);
        const auto plus = model.kinematics(q + increment);
        const auto minus = model.kinematics(q - increment);
        const Eigen::Vector3d fd = (plus.T_world_tool.translation() - minus.T_world_tool.translation()) / (2*h);
        require((fd - J.col(axis).template head<3>()).norm() < 1e-8,
                "tool Jacobian failed finite differences");
    }

    const Eigen::Vector3d p_tool = kin.T_world_tool.translation();
    const auto Jp = model.pointJacobian(kin, JointCount - 1, p_tool);
    require(Jp.isApprox(J.template topRows<3>(), 1e-12), "point Jacobian ignored the last joint");

    // 2. 验证逆动力学分解一致性。
    const Vector dq = Vector::LinSpaced(-0.2, 0.3);
    const Vector ddq = Vector::LinSpaced(0.2, -0.1);
    const Vector tau = model.inverseDynamics(kin, dq, ddq);
    const Vector reconstructed = model.massMatrix(kin) * ddq + model.velocityBias(kin, dq) + model.gravity(kin);
    require(tau.isApprox(reconstructed, 1e-11), "dynamics decomposition disagrees");

    // 3. 验证冗余非方阵工具雅可比（JointCount > 6）在三种 DLS 模式下的多初值 IK 收敛性。
    const Vector known_target = q + 0.06 * Vector::Unit(JointCount - 1);
    const Pose target = model.kinematics(known_target).T_world_tool;
    IKParamsFor<JointCount> settings;
    std::mt19937 rng(71);
    for (const auto mode : {IKMode::FixedDLS, IKMode::AdaptiveDLS, IKMode::SelectiveDLS}) {
        Vector solution;
        require(inverseKinematicsMultiStart(model, target, q, q, solution, rng, mode, settings) == IKStatus::Converged,
                "non-square tool Jacobian IK failed");
        const Pose found = model.kinematics(solution).T_world_tool;
        require((target.translation() - found.translation()).norm() < settings.pos_tol &&
                Eigen::AngleAxisd(target.linear() * found.linear().transpose()).angle() < settings.rot_tol,
                "IK solution exceeds tool pose tolerances");
    }

    // 4. 验证多轴 Ruckig 插补到达末轴目标。
    const Vector position_target = q + 0.2 * Vector::Unit(JointCount - 1);
    JointMotionStateFor<JointCount> ref{q};
    require(position.reset(ref) && position.setTarget(position_target), "could not start interpolator");
    PositionStepStatus status = PositionStepStatus::Working;
    for (int i = 0; i < 2000 && status == PositionStepStatus::Working; ++i) {
        status = position.update(ref);
    }
    require(status == PositionStepStatus::Finished && ref.q.isApprox(position_target, 1e-9) &&
            ref.dq.isZero(1e-9) && ref.ddq.isZero(1e-9), "interpolator did not finish last-axis motion");

    // 5. 验证单臂 JointCount 轴速度 QP 能正确执行末轴不等式硬约束。
    MultiArmVelocityQP<1, 1, JointCount> qp(0.002, {limits});
    typename MultiArmVelocityQP<1, 1, JointCount>::Input input{};
    input.arms[0].q = q;
    input.arms[0].J = J;
    input.contact_count = 1;
    input.contacts[0].row[JointCount - 1] = 1.0;
    input.contacts[0].lower_bound = 0.2;
    input.contacts[0].soft = false;
    const auto out = qp.solve(input);
    require(out.status == VelocityQPStatus::Solved && out.dq.size() == JointCount &&
            out.dq[JointCount - 1] >= 0.2 - 2e-6, "single-arm QP ignored the last-axis constraint");
    std::cout << JointCount << " joints: FK, Jacobians, dynamics, IK, Ruckig and DAQP passed\n";
}

// 功能：验证 6 轴 + 7 轴 + 8 轴异构多臂联合速度 QP（JointGroupVelocityQP<2, 6, 7, 8>）的偏移、锁定与耦合约束。
// 输入：无。
// 输出：无（失败时由 require 终止）。
void checkMixedQP() {
    const RobotModel model6;
    const RobotModelFor<7> model7(test::serialChain<7>());
    const RobotModelFor<8> model8(test::serialChain<8>());
    using QP = JointGroupVelocityQP<2, 6, 7, 8>;
    QP qp(0.002, {test::limitsFor(model6), test::limitsFor(model7), test::limitsFor(model8)});
    QP::Input input{};
    auto& a = std::get<0>(input.arms);
    auto& b = std::get<1>(input.arms);
    auto& c = std::get<2>(input.arms);
    a.q = model6.home();
    b.q = model7.home();
    c.q = model8.home();
    a.J = model6.toolJacobian(model6.kinematics(a.q));
    b.J = model7.toolJacobian(model7.kinematics(b.q));
    c.J = model8.toolJacobian(model8.kinematics(c.q));
    b.locked = true;
    b.known_dq[6] = 0.18;

    static_assert(QP::jointOffset<0>() == 0 && QP::jointOffset<1>() == 6 && QP::jointOffset<2>() == 13);
    static_assert(QP::jointCount<1>() == 7 && QP::jointCount<2>() == 8);
    // 添加跨第 0 臂（6 轴）与第 2 臂（8 轴）的线性耦合硬约束：dq_8[7] - dq_6[0] >= 0.25。
    auto& row = input.contacts[0];
    row.row[0] = -1.0;
    row.row[QP::jointOffset<2>() + 7] = 1.0;
    row.lower_bound = 0.25;
    row.soft = false;
    input.contact_count = 1;

    const auto out = qp.solve(input);
    static_assert(decltype(out.dq)::SizeAtCompileTime == 21);
    require(out.status == VelocityQPStatus::Solved && row.row.dot(out.dq) >= 0.25 - 2e-6 &&
            out.dq.segment<7>(QP::jointOffset<1>()).isApprox(b.known_dq, 1e-8),
            "mixed-arm QP did not preserve offsets, constraint, or locked velocity");
    std::cout << "6 + 7 + 8 joints: 21-variable coupled DAQP passed\n";
}

}  // namespace

// 功能：依次执行 7 轴、8 轴及 6+7+8 轴异构联合测试。
// 输入：无。
// 输出：全部通过返回 0，失败则终止。
int main() {
    checkChain<7>();
    checkChain<8>();
    checkMixedQP();
    return 0;
}
