#include "arm_ctrl/robot_model.hpp"

#include <rbdl/rbdl.h>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace arm_ctrl::detail {
namespace {

Eigen::Vector3d vector(const ur5e_params::Vec3& v) {
    return {v[0], v[1], v[2]};
}

Eigen::Matrix3d rotation(const ur5e_params::Quaternion& q) {
    const Eigen::Quaterniond quaternion(q[0], q[1], q[2], q[3]);
    const double norm = quaternion.norm();
    if (!std::isfinite(norm) || norm == 0.0) {
        throw std::invalid_argument("Invalid model quaternion");
    }
    return quaternion.normalized().toRotationMatrix();
}

Pose pose(const PoseSpec& params) {
    Pose result = Pose::Identity();
    result.linear() = rotation(params.quat_wxyz);
    result.translation() = vector(params.xyz_m);
    if (!result.translation().allFinite()) {
        throw std::invalid_argument("Invalid model translation");
    }
    return result;
}

}  // namespace

struct RobotModelBackend::Impl {
    RigidBodyDynamics::Model model;
    std::vector<unsigned int> bodies;
    Pose T_world_base;
    Pose T_flange_tool;
    RigidBodyDynamics::Math::VectorNd q, dq, ddq, tau;
    const RigidBodyDynamics::Math::VectorNd zero;
    RigidBodyDynamics::Math::MatrixNd point_jac, tool_jac, mass;
    bool kinematics_valid = false;

    Impl(int count, const JointSpec* chain, const PoseSpec& base,
         const PoseSpec& tool, const ur5e_params::Vec3& gravity)
        : bodies(count), T_world_base(pose(base)), T_flange_tool(pose(tool)),
          q(count), dq(count), ddq(count), tau(count),
          zero(RigidBodyDynamics::Math::VectorNd::Zero(count)),
          point_jac(3, count), tool_jac(kCartesianDof, count), mass(count, count) {
        using namespace RigidBodyDynamics;
        model.gravity = T_world_base.linear().transpose() * vector(gravity);
        if (!model.gravity.allFinite()) {
            throw std::invalid_argument("Invalid model gravity");
        }

        unsigned int parent = 0;
        for (int i = 0; i < count; ++i) {
            const JointSpec& joint = chain[i];
            const Eigen::Vector3d axis = vector(joint.axis_in_link);
            const double axis_norm = axis.norm();
            const Eigen::Vector3d com = vector(joint.link.com_m);
            const Eigen::Vector3d principal = vector(joint.link.principal_inertia_kg_m2);
            if (!std::isfinite(axis_norm) || axis_norm == 0.0 ||
                !com.allFinite() || !principal.allFinite() || (principal.array() < 0.0).any() ||
                !std::isfinite(joint.link.mass_kg) || joint.link.mass_kg < 0.0 ||
                !std::isfinite(joint.angle_limit_rad) || joint.angle_limit_rad <= 0.0) {
                throw std::invalid_argument("Invalid revolute joint model data");
            }
            const Pose offset = pose(joint.link_pose_at_zero);
            const Eigen::Matrix3d R = rotation(joint.link.inertia_quat_wxyz);
            const Math::Matrix3d inertia = R * principal.asDiagonal() * R.transpose();
            const Math::Vector3d com_rbdl = com;
            const Body body(joint.link.mass_kg, com_rbdl, inertia);
            const Joint hinge(JointTypeRevolute, axis / axis_norm);
            parent = model.AddBody(parent, Math::SpatialTransform(offset.linear().transpose(),
                                                                  offset.translation()),
                                   hinge, body, joint.name ? joint.name : "");
            bodies[i] = parent;
        }
        assert(model.q_size == bodies.size() && model.qdot_size == bodies.size());
    }

    void updateKinematics(Eigen::Ref<const Eigen::VectorXd> angles) {
        if (!kinematics_valid || (q.array() != angles.array()).any()) {
            q = angles;
            RigidBodyDynamics::UpdateKinematics(model, q, zero, zero);
            kinematics_valid = true;
        }
    }
};

RobotModelBackend::RobotModelBackend(int joints, const JointSpec* chain, const PoseSpec& base,
                                     const PoseSpec& tool, const ur5e_params::Vec3& gravity)
    : impl_(std::make_unique<Impl>(joints, chain, base, tool, gravity)) {}

RobotModelBackend::~RobotModelBackend() = default;

void RobotModelBackend::kinematics(Eigen::Ref<const Eigen::VectorXd> q, Pose* links, Pose& tool) const {
    using namespace RigidBodyDynamics;
    auto& work = *impl_;
    work.updateKinematics(q);
    for (std::size_t i = 0; i < work.bodies.size(); ++i) {
        Pose T_base_link = Pose::Identity();
        T_base_link.translation() = CalcBodyToBaseCoordinates(work.model, work.q, work.bodies[i],
                                                              Math::Vector3d::Zero(), false);
        T_base_link.linear() = CalcBodyWorldOrientation(work.model, work.q, work.bodies[i], false).transpose();
        links[i] = work.T_world_base * T_base_link;
    }
    tool = links[work.bodies.size() - 1] * work.T_flange_tool;
}

void RobotModelBackend::pointJacobian(Eigen::Ref<const Eigen::VectorXd> q, int link_index,
                                      const Eigen::Vector3d& point_in_link,
                                      Eigen::Ref<Eigen::Matrix<double, 3, Eigen::Dynamic>> out) const {
    auto& work = *impl_;
    work.updateKinematics(q);
    work.point_jac.setZero();
    RigidBodyDynamics::CalcPointJacobian(work.model, work.q, work.bodies[link_index],
                                          point_in_link, work.point_jac, false);
    for (Eigen::Index i = 0; i < out.cols(); ++i) {
        out.col(i) = work.T_world_base.linear() * work.point_jac.col(i).head<3>();
    }
}

void RobotModelBackend::toolJacobian(Eigen::Ref<const Eigen::VectorXd> q,
                                     Eigen::Ref<Eigen::Matrix<double, kCartesianDof, Eigen::Dynamic>> out) const {
    auto& work = *impl_;
    work.updateKinematics(q);
    work.tool_jac.setZero();
    RigidBodyDynamics::CalcPointJacobian6D(work.model, work.q, work.bodies.back(),
                                           work.T_flange_tool.translation(), work.tool_jac, false);
    // RBDL 为 [角; 线]，对外改为世界系 [线; 角]。
    for (Eigen::Index i = 0; i < out.cols(); ++i) {
        out.col(i).head<3>() = work.T_world_base.linear() * work.tool_jac.col(i).tail<3>();
        out.col(i).tail<3>() = work.T_world_base.linear() * work.tool_jac.col(i).head<3>();
    }
}

void RobotModelBackend::inverseDynamics(Eigen::Ref<const Eigen::VectorXd> q,
                                        Eigen::Ref<const Eigen::VectorXd> dq,
                                        Eigen::Ref<const Eigen::VectorXd> ddq,
                                        Eigen::Ref<Eigen::VectorXd> tau) const {
    auto& work = *impl_;
    work.q = q;
    work.dq = dq;
    work.ddq = ddq;
    RigidBodyDynamics::InverseDynamics(work.model, work.q, work.dq, work.ddq, work.tau);
    work.kinematics_valid = false;
    tau = work.tau;
}

void RobotModelBackend::massMatrix(Eigen::Ref<const Eigen::VectorXd> q, Eigen::Ref<Eigen::MatrixXd> out) const {
    auto& work = *impl_;
    work.updateKinematics(q);
    work.mass.setZero();
    RigidBodyDynamics::CompositeRigidBodyAlgorithm(work.model, work.q, work.mass, false);
    out = work.mass;
}

}  // namespace arm_ctrl::detail
