#pragma once

#include "arm_ctrl/ctrl_types.hpp"
#include "arm_ctrl/robot_params.hpp"

#include <cassert>
#include <memory>

namespace arm_ctrl {
namespace detail {

// 预分配的 RBDL 工作区。Ref 只借用调用方的定长输出。
class RobotModelBackend {
public:
    RobotModelBackend(int joints, const JointSpec* chain, const PoseSpec& base,
                      const PoseSpec& tool, const ur5e_params::Vec3& gravity);
    ~RobotModelBackend();

    void kinematics(Eigen::Ref<const Eigen::VectorXd> q, Pose* links, Pose& tool) const;
    void pointJacobian(Eigen::Ref<const Eigen::VectorXd> q, int link_index,
                       const Eigen::Vector3d& point_in_link,
                       Eigen::Ref<Eigen::Matrix<double, 3, Eigen::Dynamic>> out) const;
    void toolJacobian(Eigen::Ref<const Eigen::VectorXd> q,
                      Eigen::Ref<Eigen::Matrix<double, kCartesianDof, Eigen::Dynamic>> out) const;
    void inverseDynamics(Eigen::Ref<const Eigen::VectorXd> q,
                         Eigen::Ref<const Eigen::VectorXd> dq,
                         Eigen::Ref<const Eigen::VectorXd> ddq,
                         Eigen::Ref<Eigen::VectorXd> tau) const;
    void massMatrix(Eigen::Ref<const Eigen::VectorXd> q, Eigen::Ref<Eigen::MatrixXd> out) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace detail

// 固定底座转轴串联臂。每条臂构造一个实例，由所属控制线程调用。
template <int JointCount>
class RobotModelFor {
public:
    static constexpr int kJointCount = JointCount;
    using Params = ArmParamsFor<JointCount>;
    using Vector = JointVecFor<JointCount>;
    using Matrix = JointMatrixFor<JointCount>;
    using Kinematics = ArmKinematicsFor<JointCount>;

    // 默认六轴构型使用 UR5e 参数。其他构型在构造前填齐对应关节数的 params.joints。
    explicit RobotModelFor(const Params& params = Params{})
        : backend_(JointCount, params.joints.data(), params.base_pose_in_world,
                   params.tool_pose_in_flange, params.gravity_world_m_s2),
          home_(Eigen::Map<const Vector>(params.home_rad.data())) {
        for (int i = 0; i < JointCount; ++i) {
            angle_limits_[i] = params.joints[i].angle_limit_rad;
        }
    }

    const Vector& angleLimits() const { return angle_limits_; }
    const Vector& home() const { return home_; }

    Kinematics kinematics(const Vector& q) const {
        Kinematics result;
        result.q = q;
        backend_.kinematics(q, result.T_world_link.data(), result.T_world_tool);
        return result;
    }

    // 世界系点位置。link_index 为对应子连杆下标，范围 [0, JointCount)。
    PointJacobianFor<JointCount> pointJacobian(const Kinematics& kin, int link_index,
                                               const Eigen::Vector3d& point_world) const {
        assert(link_index >= 0 && link_index < JointCount);
        PointJacobianFor<JointCount> result;
        const Eigen::Vector3d point_in_link = kin.T_world_link[link_index].inverse() * point_world;
        backend_.pointJacobian(kin.q, link_index, point_in_link, result);
        return result;
    }

    // 6 × JointCount。上三行世界系线速度，下三行为世界系角速度。
    ToolJacobianFor<JointCount> toolJacobian(const Kinematics& kin) const {
        ToolJacobianFor<JointCount> result;
        backend_.toolJacobian(kin.q, result);
        return result;
    }

    Vector inverseDynamics(const Kinematics& kin, const Vector& dq, const Vector& ddq) const {
        Vector result;
        backend_.inverseDynamics(kin.q, dq, ddq, result);
        return result;
    }

    Vector gravity(const Kinematics& kin) const {
        return inverseDynamics(kin, Vector::Zero(), Vector::Zero());
    }

    Vector velocityBias(const Kinematics& kin, const Vector& dq) const {
        return inverseDynamics(kin, dq, Vector::Zero()) - gravity(kin);
    }

    Matrix massMatrix(const Kinematics& kin) const {
        Matrix result;
        backend_.massMatrix(kin.q, result);
        return result;
    }

private:
    detail::RobotModelBackend backend_;
    Vector home_;
    Vector angle_limits_;
};

using RobotModel = RobotModelFor<kArmDof>;

}  // namespace arm_ctrl
