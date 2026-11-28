#include "arm_ctrl/robot_model.hpp"
#include "test_support.hpp"

#include <Eigen/Cholesky>
#include <cmath>

using namespace arm_ctrl;

namespace {

double potentialEnergy(const ArmKinematics& kin, const ArmParams& params) {
    const auto& g = params.gravity_world_m_s2;
    double energy = 0.0;
    for (int i = 0; i < kArmDof; ++i) {
        const auto& link = params.joints[i].link;
        const auto& c = link.com_m;
        const Eigen::Vector3d com = kin.T_world_link[i] * Eigen::Vector3d(c[0], c[1], c[2]);
        energy -= link.mass_kg * Eigen::Vector3d(g[0], g[1], g[2]).dot(com);
    }
    return energy;
}

void verifyModel(const ArmParams& params, const JointVec& q) {
    constexpr double h = 1e-6;
    const RobotModel model(params);
    [[maybe_unused]] const NoEigenMalloc guard;
    const auto kin = model.kinematics(q);
    const auto tool_j = model.toolJacobian(kin);
    const auto gravity = model.gravity(kin);
    const Eigen::Vector3d local_point(0.03, -0.02, 0.045);

    for (int i = 0; i < kArmDof; ++i) {
        const JointVec delta = h * JointVec::Unit(i);
        const auto plus = model.kinematics(q + delta);
        const auto minus = model.kinematics(q - delta);
        const Eigen::Vector3d v = (plus.T_world_tool.translation() - minus.T_world_tool.translation()) / (2*h);
        const Eigen::AngleAxisd rotation(plus.T_world_tool.linear() * minus.T_world_tool.linear().transpose());
        const Eigen::Vector3d w = rotation.axis() * (rotation.angle() / (2*h));
        require((tool_j.col(i).head<3>() - v).norm() < 1e-8, "tool linear Jacobian failed finite differences");
        require((tool_j.col(i).tail<3>() - w).norm() < 1e-8, "tool angular Jacobian failed finite differences");

        for (int link = 0; link < kArmDof; ++link) {
            const Eigen::Vector3d p = kin.T_world_link[link] * local_point;
            const auto J = model.pointJacobian(kin, link, p);
            const Eigen::Vector3d derivative =
                (plus.T_world_link[link] * local_point - minus.T_world_link[link] * local_point) / (2*h);
            require((J.col(i) - derivative).norm() < 1e-8, "link point Jacobian failed finite differences");
            if (i > link) {
                require(J.col(i).isZero(0.0), "downstream joint moved an upstream point");
            }
        }

        const double dU = (potentialEnergy(plus, params) - potentialEnergy(minus, params)) / (2*h);
        require(std::abs(dU - gravity[i]) < 1e-7, "gravity differs from potential-energy gradient");
    }

    const JointVec dq = JointVec::LinSpaced(-0.8, 0.9);
    const JointVec ddq = JointVec::LinSpaced(1.0, -0.7);
    const JointMatrix M = model.massMatrix(kin);
    require(M.isApprox(M.transpose(), 1e-12), "mass matrix must be symmetric");
    require(Eigen::LLT<JointMatrix>(M).info() == Eigen::Success, "mass matrix must be positive definite");
    const JointVec reconstructed = M * ddq + model.velocityBias(kin, dq) + gravity;
    require(model.inverseDynamics(kin, dq, ddq).isApprox(reconstructed, 1e-12),
            "inverse-dynamics decomposition disagrees");
}

}  // namespace

int main() {
    JointVec q;
    q << -0.3, -1.2, 1.15, -1.4, 0.7, 0.5;
    verifyModel(ArmParams{}, q);

    // 用有平移、有倾斜的底座核对世界系变换与重力投影。
    ArmParams tilted;
    const Eigen::Quaterniond R(Eigen::AngleAxisd(0.57, Eigen::Vector3d::UnitX()));
    tilted.base_pose_in_world = {{0.7, -0.4, 0.2}, {R.w(), R.x(), R.y(), R.z()}};
    verifyModel(tilted, q);

    ArmParams identity;
    identity.base_pose_in_world = {{0.0, 0.0, 0.0}, ur5e_params::identity_quat};
    Pose base = Pose::Identity();
    base.linear() = R.toRotationMatrix();
    base.translation() = Eigen::Vector3d(0.7, -0.4, 0.2);
    const RobotModel local_model(identity);
    const RobotModel world_model(tilted);
    [[maybe_unused]] const NoEigenMalloc guard;
    const auto local = local_model.kinematics(q);
    const auto world = world_model.kinematics(q);
    require(world.T_world_tool.isApprox(base * local.T_world_tool, 1e-13), "tool ignores base placement");
}
