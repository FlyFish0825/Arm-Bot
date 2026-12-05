// RobotModel 运动学与动力学单元测试：
// 通过中心有限差分验证工具雅可比、连杆点雅可比、重力势能梯度、质量矩阵对称正定性及逆动力学分解。
#include "arm_ctrl/model/robot_model.hpp"
#include "test_support.hpp"

#include <Eigen/Cholesky>
#include <cmath>

using namespace arm_ctrl;

namespace {

// 功能：计算机械臂全部连杆在世界坐标系下的总重力势能 U(q) = -Σ m_i * g^T * p_com,i。
// 输入：kin - 运动学快照（提供各连杆世界系位姿）；params - 机械臂参数（提供质量、质心与重力）。
// 输出：总重力势能 [J]。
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

// 功能：在指定参数与关节构型 q 下全面校验 RobotModel 各接口的数值正确性与零堆分配约束。
// 输入：params - 机械臂建模参数；q - 测试关节位置 [rad]。
// 输出：无（任意精度校验失败由 require 终止测试）。
void verifyModel(const ArmParams& params, const JointVec& q) {
    constexpr double h = 1e-6;  // 中心有限差分步长 [rad]。
    const RobotModel model(params);
    [[maybe_unused]] const NoEigenMalloc guard;
    const auto kin = model.kinematics(q);
    const auto tool_j = model.toolJacobian(kin);
    const auto gravity = model.gravity(kin);
    const Eigen::Vector3d local_point(0.03, -0.02, 0.045);  // 连杆局部偏置测试点 [m]。

    // 1. 逐轴对比工具雅可比、连杆点雅可比及重力项与中心有限差分结果。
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
                // 下游关节（i > link）转动不能影响上游连杆上点的线速度。
                require(J.col(i).isZero(0.0), "downstream joint moved an upstream point");
            }
        }

        const double dU = (potentialEnergy(plus, params) - potentialEnergy(minus, params)) / (2*h);
        require(std::abs(dU - gravity[i]) < 1e-7, "gravity differs from potential-energy gradient");
    }

    // 2. 验证质量矩阵 M(q) 对称正定，以及 RNEA 与 M(q)ddq + C(q,dq)dq + G(q) 分解恒等。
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

// 功能：分别在默认底座和倾斜平移底座下校验模型动力学，并验证底座外参刚体变换一致性。
// 输入：无。
// 输出：全部断言通过返回 0，失败则终止。
int main() {
    JointVec q;
    q << -0.3, -1.2, 1.15, -1.4, 0.7, 0.5;
    verifyModel(ArmParams{}, q);

    // 用有平移、有倾斜的底座核对世界系变换与重力投影。
    ArmParams tilted;
    const Eigen::Quaterniond R(Eigen::AngleAxisd(0.57, Eigen::Vector3d::UnitX()));
    tilted.base_pose_in_world = {{0.7, -0.4, 0.2}, {R.w(), R.x(), R.y(), R.z()}};
    verifyModel(tilted, q);

    // 校验底座放置变换 base * local.T_world_tool 与带底座模型直接输出完全一致。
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
    return 0;
}
