// 机械臂运动学与刚体动力学模型封装（基于 RBDL）：
// 提供世界系连杆/工具正运动学、点/工具雅可比、重力项、速度偏置力、质量矩阵及完整逆动力学计算。
#pragma once

#include "arm_ctrl/ctrl_types.hpp"
#include "arm_ctrl/model/robot_params.hpp"

#include <cassert>
#include <memory>

namespace arm_ctrl {
namespace detail {

// 预分配工作区的 RBDL 后端封装类（通过 PIMPL 隔离 RBDL 头文件依赖）。
// 所有计算均借用调用方的定长输出缓冲区，在完成构造后运行期不分配堆内存；非线程安全。
class RobotModelBackend {
public:
    // 功能：根据转动关节链参数、底座/工具外参与重力方向构造并初始化 RBDL 刚体树与工作区。
    // 输入：
    //   joints  - 独立转动关节数；
    //   chain   - 长度为 joints 的关节规格数组指针（底座到末端顺序）；
    //   base    - 底座相对世界坐标系的安装位姿；
    //   tool    - 工具点相对末轴法兰的固定位姿；
    //   gravity - 世界系重力加速度向量 [m/s²]。
    // 输出：构造完成的后端实例；若四元数/平移/质量/惯量/转轴/限位非法则抛出 std::invalid_argument。
    RobotModelBackend(int joints, const JointSpec* chain, const PoseSpec& base,
                      const PoseSpec& tool, const ur5e_params::Vec3& gravity);
    ~RobotModelBackend();

    // 功能：计算指定关节角下所有子连杆及工具末端点在世界系中的位姿。
    // 输入：q - 关节角向量 [rad]（长度为 joints）。
    // 输出：links - 长度为 joints 的数组指针，写入各子连杆世界位姿；tool - 写入工具末端世界位姿 [m]。
    void kinematics(Eigen::Ref<const Eigen::VectorXd> q, Pose* links, Pose& tool) const;

    // 功能：计算指定连杆上某固定局部点在世界坐标系中的线速度雅可比矩阵（3 x joints）。
    // 输入：
    //   q             - 关节角向量 [rad]；
    //   link_index    - 连杆索引，范围 [0, joints)；
    //   point_in_link - 目标点在 link_index 局部坐标系中的位置 [m]。
    // 输出：out - 写入 3 x joints 世界系线速度雅可比矩阵。
    void pointJacobian(Eigen::Ref<const Eigen::VectorXd> q, int link_index,
                       const Eigen::Vector3d& point_in_link,
                       Eigen::Ref<Eigen::Matrix<double, 3, Eigen::Dynamic>> out) const;

    // 功能：计算工具末端点在世界坐标系中的六维几何雅可比矩阵（6 x joints，[线速度; 角速度]）。
    // 输入：q - 关节角向量 [rad]。
    // 输出：out - 写入 6 x joints 世界系工具雅可比矩阵。
    void toolJacobian(Eigen::Ref<const Eigen::VectorXd> q,
                      Eigen::Ref<Eigen::Matrix<double, kCartesianDof, Eigen::Dynamic>> out) const;

    // 功能：使用递归牛顿-欧拉法（RNEA）计算给定运动学状态下的关节驱动广义力矩 τ = M(q)ddq + C(q,dq)dq + G(q)。
    // 输入：q - 关节角 [rad]；dq - 关节角速度 [rad/s]；ddq - 关节角加速度 [rad/s²]。
    // 输出：tau - 写入各关节所需广义力矩向量 [N·m]。
    void inverseDynamics(Eigen::Ref<const Eigen::VectorXd> q,
                         Eigen::Ref<const Eigen::VectorXd> dq,
                         Eigen::Ref<const Eigen::VectorXd> ddq,
                         Eigen::Ref<Eigen::VectorXd> tau) const;

    // 功能：使用复合刚体算法（CRBA）计算当前构型下的关节空间惯性（质量）矩阵 M(q)。
    // 输入：q - 关节角向量 [rad]。
    // 输出：out - 写入 joints x joints 对称正定质量矩阵 [kg·m²]。
    void massMatrix(Eigen::Ref<const Eigen::VectorXd> q, Eigen::Ref<Eigen::MatrixXd> out) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;  // 隐藏 RBDL Model 与预分配工作区实现。
};

}  // namespace detail

// 固定底座转轴串联机械臂模型模板类（按轴数 JointCount 提供强类型定长接口）。
// 设计约束：内部后端含可变运动学缓存，非线程安全；每条机械臂在所属控制线程中独占一个实例。
template <int JointCount>
class RobotModelFor {
public:
    static constexpr int kJointCount = JointCount;            // 编译期关节自由度数。
    using Params = ArmParamsFor<JointCount>;                  // 构造参数类型。
    using Vector = JointVecFor<JointCount>;                   // 定长关节向量类型。
    using Matrix = JointMatrixFor<JointCount>;                // 定长关节方阵类型。
    using Kinematics = ArmKinematicsFor<JointCount>;          // 运动学快照类型。

    // 功能：使用给定的整机建模参数构造机械臂模型（六轴默认采用 UR5e 预设，其余轴数须在 params.joints 中填齐）。
    // 输入：params - 含安装外参、重力、home 零位及各轴连杆/惯性/限位规格的 ArmParamsFor 对象。
    // 输出：初始化完成的模型对象；参数非法时由底层 backend_ 抛出 std::invalid_argument。
    explicit RobotModelFor(const Params& params = Params{})
        : backend_(JointCount, params.joints.data(), params.base_pose_in_world,
                   params.tool_pose_in_flange, params.gravity_world_m_s2),
          home_(Eigen::Map<const Vector>(params.home_rad.data())) {
        for (int i = 0; i < JointCount; ++i) {
            angle_limits_[i] = params.joints[i].angle_limit_rad;
        }
    }

    // 功能：返回模型各轴的对称位置限位幅值向量 [rad]（有效区间为 [-angleLimits, +angleLimits]）。
    const Vector& angleLimits() const { return angle_limits_; }

    // 功能：返回模型默认起始（home）关节角向量 [rad]。
    const Vector& home() const { return home_; }

    // 功能：计算指定关节角 q 对应的全部连杆及工具末端世界系位姿，打包为运动学快照。
    // 输入：q - 关节角向量 [rad]。
    // 输出：包含 q、T_world_link 与 T_world_tool 的 ArmKinematicsFor 对象。
    Kinematics kinematics(const Vector& q) const {
        Kinematics result;
        result.q = q;
        backend_.kinematics(q, result.T_world_link.data(), result.T_world_tool);
        return result;
    }

    // 功能：计算某连杆上世界系定点 point_world 处的 3 x JointCount 线速度雅可比矩阵。
    // 输入：
    //   kin         - 与当前关节角对应的运动学快照；
    //   link_index  - 目标连杆索引，范围 [0, JointCount)；
    //   point_world - 目标点在世界坐标系中的位置 [m]。
    // 输出：3 x JointCount 世界系点雅可比矩阵（v_world = J_point * dq）。
    PointJacobianFor<JointCount> pointJacobian(const Kinematics& kin, int link_index,
                                               const Eigen::Vector3d& point_world) const {
        assert(link_index >= 0 && link_index < JointCount);
        PointJacobianFor<JointCount> result;
        // 先将世界系目标点反变换到连杆局部坐标系，再交由 RBDL 计算局部点雅可比并旋回世界系。
        const Eigen::Vector3d point_in_link = kin.T_world_link[link_index].inverse() * point_world;
        backend_.pointJacobian(kin.q, link_index, point_in_link, result);
        return result;
    }

    // 功能：计算工具末端点在世界坐标系中的 6 x JointCount 几何雅可比矩阵（上三行线速度，下三行角速度）。
    // 输入：kin - 当前构型运动学快照。
    // 输出：6 x JointCount 世界系工具雅可比矩阵（twist_world = J_tool * dq）。
    ToolJacobianFor<JointCount> toolJacobian(const Kinematics& kin) const {
        ToolJacobianFor<JointCount> result;
        backend_.toolJacobian(kin.q, result);
        return result;
    }

    // 功能：计算给定关节位置、速度与加速度下的刚体逆动力学广义力矩 τ = M(q)ddq + C(q,dq)dq + G(q)。
    // 输入：kin - 含关节位置 q [rad] 的运动学快照；dq - 角速度 [rad/s]；ddq - 角加速度 [rad/s²]。
    // 输出：JointCount 维广义关节力矩向量 [N·m]。
    Vector inverseDynamics(const Kinematics& kin, const Vector& dq, const Vector& ddq) const {
        Vector result;
        backend_.inverseDynamics(kin.q, dq, ddq, result);
        return result;
    }

    // 功能：计算当前构型下的静态重力补偿力矩 G(q)。
    // 输入：kin - 当前构型运动学快照。
    // 输出：JointCount 维重力补偿力矩向量 [N·m]（保持静止所需力矩）。
    Vector gravity(const Kinematics& kin) const {
        return inverseDynamics(kin, Vector::Zero(), Vector::Zero());
    }

    // 功能：计算科氏力与离心力耦合项 C(q, dq) * dq（不含重力项）。
    // 输入：kin - 当前构型运动学快照；dq - 当前关节角速度 [rad/s]。
    // 输出：JointCount 维速度相关偏置力矩向量 [N·m]。
    Vector velocityBias(const Kinematics& kin, const Vector& dq) const {
        return inverseDynamics(kin, dq, Vector::Zero()) - gravity(kin);
    }

    // 功能：计算当前构型下的关节空间质量（惯性）矩阵 M(q)。
    // 输入：kin - 当前构型运动学快照。
    // 输出：JointCount x JointCount 对称正定质量矩阵 [kg·m²]。
    Matrix massMatrix(const Kinematics& kin) const {
        Matrix result;
        backend_.massMatrix(kin.q, result);
        return result;
    }

private:
    detail::RobotModelBackend backend_;  // 底层 RBDL 计算后端。
    Vector home_;                        // 默认起始关节角 [rad]。
    Vector angle_limits_;                // 各轴对称位置限位幅值 [rad]。
};

// 默认六轴机械臂模型类型别名。
using RobotModel = RobotModelFor<kArmDof>;

}  // namespace arm_ctrl
