// 机械臂运动学与刚体动力学 RBDL 后端实现：
// 负责刚体树搭建、世界系位姿/雅可比变换、RNEA 逆动力学及 CRBA 质量矩阵计算，并在构造时预分配全部工作区。
#include "arm_ctrl/model/robot_model.hpp"

#include <rbdl/rbdl.h>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace arm_ctrl::detail {
namespace {

// 功能：将定长 3 元数组转换为 Eigen::Vector3d。
// 输入：v - 长度为 3 的 std::array<double, 3>。
// 输出：对应的三维列向量。
Eigen::Vector3d vector(const ur5e_params::Vec3& v) {
    return {v[0], v[1], v[2]};
}

// 功能：将 WXYZ 四元数数组校验并归一化后转换为 3x3 旋转矩阵。
// 输入：q - {w, x, y, z} 排列的四元数数组。
// 输出：正交旋转矩阵；若四元数含非有限值或模长为零则抛出 std::invalid_argument。
Eigen::Matrix3d rotation(const ur5e_params::Quaternion& q) {
    const Eigen::Quaterniond quaternion(q[0], q[1], q[2], q[3]);
    const double norm = quaternion.norm();
    if (!std::isfinite(norm) || norm == 0.0) {
        throw std::invalid_argument("Invalid model quaternion");
    }
    return quaternion.normalized().toRotationMatrix();
}

// 功能：将纯数据位姿规格 PoseSpec 转换为 Eigen::Isometry3d 刚体变换并校验平移有限性。
// 输入：params - 含 xyz_m [m] 与 quat_wxyz 的 PoseSpec。
// 输出：合法的 Eigen::Isometry3d；平移出现 NaN/Inf 时抛出 std::invalid_argument。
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

// RobotModelBackend 私有实现结构体：持有 RBDL 模型树、安装外参及预分配计算缓冲区。
struct RobotModelBackend::Impl {
    RigidBodyDynamics::Model model;               // RBDL 刚体树模型（底座坐标系作为 RBDL 根系）。
    std::vector<unsigned int> bodies;             // 各转动关节子连杆在 RBDL 中的 body ID（按底座到末端排序）。
    Pose T_world_base;                            // 底座相对世界坐标系的固定变换 [m]。
    Pose T_flange_tool;                           // 工具点相对末轴法兰的固定变换 [m]。
    RigidBodyDynamics::Math::VectorNd q;          // 缓存的关节位置向量 [rad]。
    RigidBodyDynamics::Math::VectorNd dq;         // 预分配逆动力学关节速度缓冲 [rad/s]。
    RigidBodyDynamics::Math::VectorNd ddq;        // 预分配逆动力学关节加速度缓冲 [rad/s²]。
    RigidBodyDynamics::Math::VectorNd tau;        // 预分配逆动力学输出力矩缓冲 [N·m]。
    const RigidBodyDynamics::Math::VectorNd zero; // 零速度/零加速度常量向量，供纯运动学更新使用。
    RigidBodyDynamics::Math::MatrixNd point_jac;  // 预分配点雅可比工作矩阵（3 x N）。
    RigidBodyDynamics::Math::MatrixNd tool_jac;   // 预分配 6D 工具雅可比工作矩阵（6 x N）。
    RigidBodyDynamics::Math::MatrixNd mass;       // 预分配质量矩阵工作缓冲（N x N）。
    bool kinematics_valid = false;                // 当前 RBDL 内部连杆运动学缓存是否与 q 一致。

    // 功能：构建 RBDL 串联转动关节树，校验全部物理参数并预先分配工作区内存。
    // 输入/输出参数语义见 RobotModelBackend 构造函数声明。
    Impl(int count, const JointSpec* chain, const PoseSpec& base,
         const PoseSpec& tool, const ur5e_params::Vec3& gravity)
        : bodies(count), T_world_base(pose(base)), T_flange_tool(pose(tool)),
          q(count), dq(count), ddq(count), tau(count),
          zero(RigidBodyDynamics::Math::VectorNd::Zero(count)),
          point_jac(3, count), tool_jac(kCartesianDof, count), mass(count, count) {
        using namespace RigidBodyDynamics;
        // 将世界系重力旋入 RBDL 底座坐标系（因为 RBDL 以 base 为根坐标系）。
        model.gravity = T_world_base.linear().transpose() * vector(gravity);
        if (!model.gravity.allFinite()) {
            throw std::invalid_argument("Invalid model gravity");
        }

        unsigned int parent = 0;  // RBDL 根刚体（id=0）代表底座。
        for (int i = 0; i < count; ++i) {
            const JointSpec& joint = chain[i];
            const Eigen::Vector3d axis = vector(joint.axis_in_link);
            const double axis_norm = axis.norm();
            const Eigen::Vector3d com = vector(joint.link.com_m);
            const Eigen::Vector3d principal = vector(joint.link.principal_inertia_kg_m2);
            // 严格校验转轴、质心、质量、主惯量及限位合法性。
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
            // RBDL SpatialTransform 使用父到子旋转转置（E = R_parent_child^T）与平移 r。
            parent = model.AddBody(parent, Math::SpatialTransform(offset.linear().transpose(),
                                                                  offset.translation()),
                                   hinge, body, joint.name ? joint.name : "");
            bodies[i] = parent;
        }
        assert(model.q_size == bodies.size() && model.qdot_size == bodies.size());
    }

    // 功能：若关节角相对缓存发生变化或缓存失效，则刷新 RBDL 正运动学状态。
    // 输入：angles - 待更新的关节角向量 [rad]。
    // 输出：无（更新成员 q 与 kinematics_valid）。
    void updateKinematics(Eigen::Ref<const Eigen::VectorXd> angles) {
        if (!kinematics_valid || (q.array() != angles.array()).any()) {
            q = angles;
            RigidBodyDynamics::UpdateKinematics(model, q, zero, zero);
            kinematics_valid = true;
        }
    }
};

// 功能：构造函数实现（创建 Impl 并完成 RBDL 建模与预分配）。
RobotModelBackend::RobotModelBackend(int joints, const JointSpec* chain, const PoseSpec& base,
                                     const PoseSpec& tool, const ur5e_params::Vec3& gravity)
    : impl_(std::make_unique<Impl>(joints, chain, base, tool, gravity)) {}

RobotModelBackend::~RobotModelBackend() = default;

// 功能：计算各连杆与工具点在世界坐标系中的位姿，详见 RobotModelBackend::kinematics 声明。
void RobotModelBackend::kinematics(Eigen::Ref<const Eigen::VectorXd> q, Pose* links, Pose& tool) const {
    using namespace RigidBodyDynamics;
    auto& work = *impl_;
    work.updateKinematics(q);
    for (std::size_t i = 0; i < work.bodies.size(); ++i) {
        Pose T_base_link = Pose::Identity();
        T_base_link.translation() = CalcBodyToBaseCoordinates(work.model, work.q, work.bodies[i],
                                                              Math::Vector3d::Zero(), false);
        // CalcBodyWorldOrientation 返回 base<-link 旋转的转置（R_link_base），再转置回 R_base_link。
        T_base_link.linear() = CalcBodyWorldOrientation(work.model, work.q, work.bodies[i], false).transpose();
        links[i] = work.T_world_base * T_base_link;
    }
    tool = links[work.bodies.size() - 1] * work.T_flange_tool;
}

// 功能：计算连杆局部点在世界坐标系下的线速度雅可比，详见 RobotModelBackend::pointJacobian 声明。
void RobotModelBackend::pointJacobian(Eigen::Ref<const Eigen::VectorXd> q, int link_index,
                                      const Eigen::Vector3d& point_in_link,
                                      Eigen::Ref<Eigen::Matrix<double, 3, Eigen::Dynamic>> out) const {
    auto& work = *impl_;
    work.updateKinematics(q);
    work.point_jac.setZero();
    RigidBodyDynamics::CalcPointJacobian(work.model, work.q, work.bodies[link_index],
                                          point_in_link, work.point_jac, false);
    // 将 RBDL 输出的底座系雅可比列矢量旋转到世界坐标系。
    for (Eigen::Index i = 0; i < out.cols(); ++i) {
        out.col(i) = work.T_world_base.linear() * work.point_jac.col(i).head<3>();
    }
}

// 功能：计算工具端在世界坐标系下的六维几何雅可比，详见 RobotModelBackend::toolJacobian 声明。
void RobotModelBackend::toolJacobian(Eigen::Ref<const Eigen::VectorXd> q,
                                     Eigen::Ref<Eigen::Matrix<double, kCartesianDof, Eigen::Dynamic>> out) const {
    auto& work = *impl_;
    work.updateKinematics(q);
    work.tool_jac.setZero();
    RigidBodyDynamics::CalcPointJacobian6D(work.model, work.q, work.bodies.back(),
                                           work.T_flange_tool.translation(), work.tool_jac, false);
    // RBDL 空间雅可比行序为 [角速度; 线速度]，对外统一重排为世界系 [线速度; 角速度]。
    for (Eigen::Index i = 0; i < out.cols(); ++i) {
        out.col(i).head<3>() = work.T_world_base.linear() * work.tool_jac.col(i).tail<3>();
        out.col(i).tail<3>() = work.T_world_base.linear() * work.tool_jac.col(i).head<3>();
    }
}

// 功能：使用 RNEA 计算逆动力学关节力矩，详见 RobotModelBackend::inverseDynamics 声明。
void RobotModelBackend::inverseDynamics(Eigen::Ref<const Eigen::VectorXd> q,
                                        Eigen::Ref<const Eigen::VectorXd> dq,
                                        Eigen::Ref<const Eigen::VectorXd> ddq,
                                        Eigen::Ref<Eigen::VectorXd> tau) const {
    auto& work = *impl_;
    work.q = q;
    work.dq = dq;
    work.ddq = ddq;
    RigidBodyDynamics::InverseDynamics(work.model, work.q, work.dq, work.ddq, work.tau);
    // InverseDynamics 会把非零 dq/ddq 写入 RBDL 运动学状态，因此使纯零速运动学缓存失效。
    work.kinematics_valid = false;
    tau = work.tau;
}

// 功能：使用 CRBA 计算关节空间质量矩阵，详见 RobotModelBackend::massMatrix 声明。
void RobotModelBackend::massMatrix(Eigen::Ref<const Eigen::VectorXd> q, Eigen::Ref<Eigen::MatrixXd> out) const {
    auto& work = *impl_;
    work.updateKinematics(q);
    work.mass.setZero();
    RigidBodyDynamics::CompositeRigidBodyAlgorithm(work.model, work.q, work.mass, false);
    out = work.mass;
}

}  // namespace arm_ctrl::detail
