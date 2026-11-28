#include "arm_ctrl/inverse_kinematics.hpp"
#include "arm_ctrl/position_controller.hpp"
#include "arm_ctrl/safety_velocity_qp.hpp"
#include "serial_chain_fixture.hpp"
#include "test_support.hpp"

#include <cmath>
#include <tuple>

using namespace arm_ctrl;

namespace {

template <int JointCount>
void checkChain() {
    using Vector = JointVecFor<JointCount>;
    const RobotModelFor<JointCount> model(test::serialChain<JointCount>());
    const auto limits = test::limitsFor(model);
    PositionControllerFor<JointCount> position(0.002, limits);
    [[maybe_unused]] const NoEigenMalloc guard;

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

    const Vector dq = Vector::LinSpaced(-0.2, 0.3);
    const Vector ddq = Vector::LinSpaced(0.2, -0.1);
    const Vector tau = model.inverseDynamics(kin, dq, ddq);
    const Vector reconstructed = model.massMatrix(kin) * ddq + model.velocityBias(kin, dq) + model.gravity(kin);
    require(tau.isApprox(reconstructed, 1e-11), "dynamics decomposition disagrees");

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

    const Vector position_target = q + 0.2 * Vector::Unit(JointCount - 1);
    JointMotionStateFor<JointCount> ref{q};
    require(position.reset(ref) && position.setTarget(position_target), "could not start interpolator");
    PositionStepStatus status = PositionStepStatus::Working;
    for (int i = 0; i < 2000 && status == PositionStepStatus::Working; ++i) {
        status = position.update(ref);
    }
    require(status == PositionStepStatus::Finished && ref.q.isApprox(position_target, 1e-9) &&
            ref.dq.isZero(1e-9) && ref.ddq.isZero(1e-9), "interpolator did not finish last-axis motion");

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

int main() {
    checkChain<7>();
    checkChain<8>();
    checkMixedQP();
}
