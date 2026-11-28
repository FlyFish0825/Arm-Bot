#pragma once

// ============================================================================
// 第 1 层：跨模块共享的纯数据类型
//
// 本文件只定义固定尺寸的类型别名与纯数据结构，不含任何算法逻辑。
// 第 2 层的算法模块之间只通过这里的数据结构交换信息，严禁互相包含。
// 所有位姿、速度、力均在世界坐标系下表达（另有注释说明者除外）。
// ============================================================================

#include "arm_ctrl/ctrl_config.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>

namespace arm_ctrl {

// ---- 关节空间与笛卡尔空间的固定尺寸类型 ----

template <int JointCount>
using JointVecFor = Eigen::Matrix<double, JointCount, 1>;

using JointVec = JointVecFor<kArmDof>;

// 同轴数多臂关节向量，按调用方给出的手臂顺序排列。
template <int ArmCount, int JointCount = kArmDof>
using ArmJointVec = JointVecFor<JointCount * ArmCount>;

using DualJointVec = ArmJointVec<kNumArms>;

template <int JointCount>
using JointMatrixFor = Eigen::Matrix<double, JointCount, JointCount>;

using JointMatrix = JointMatrixFor<kArmDof>;

// 笛卡尔空间六维速度/误差：[线速度 m/s; 角速度 rad/s]，或对应的位姿误差。
using TwistVec = Eigen::Matrix<double, kCartesianDof, 1>;

// 笛卡尔空间六维力/力矩：[力 N; 力矩 N·m]，世界系。
using WrenchVec = Eigen::Matrix<double, kCartesianDof, 1>;

// 上三行线速度、下三行角速度，均在世界系。列数随关节数变化。
template <int JointCount>
using ToolJacobianFor = Eigen::Matrix<double, kCartesianDof, JointCount>;

template <int JointCount>
using PointJacobianFor = Eigen::Matrix<double, 3, JointCount>;

using ToolJacobian = ToolJacobianFor<kArmDof>;
using PointJacobian = PointJacobianFor<kArmDof>;

// 齐次变换（4x4）：由子坐标系映射到父/世界坐标系，平移 [m]。
using Pose = Eigen::Isometry3d;

// 单个关节链的运动约束：位置/速度/加速度/jerk 上下限。
template <int JointCount>
struct JointLimitsFor {
    JointVecFor<JointCount> position_min = JointVecFor<JointCount>::Zero();      // [rad]
    JointVecFor<JointCount> position_max = JointVecFor<JointCount>::Zero();      // [rad]
    JointVecFor<JointCount> max_velocity = JointVecFor<JointCount>::Zero();      // [rad/s]
    JointVecFor<JointCount> max_acceleration = JointVecFor<JointCount>::Zero();  // [rad/s²]
    JointVecFor<JointCount> max_jerk = JointVecFor<JointCount>::Zero();          // [rad/s³]
};
using JointLimits = JointLimitsFor<kArmDof>;

// 单臂传感器反馈：位置与速度。
template <int JointCount>
struct ArmStateFor {
    JointVecFor<JointCount> q = JointVecFor<JointCount>::Zero();   // [rad]
    JointVecFor<JointCount> dq = JointVecFor<JointCount>::Zero();  // [rad/s]
};
using ArmState = ArmStateFor<kArmDof>;

// 单臂运动学缓存：由 RobotModel::kinematics 一次算好，供下游模块只读消费。
template <int JointCount>
struct ArmKinematicsFor {
    std::array<Pose, JointCount> T_world_link;  // 各关节子连杆的世界系位姿。
    Pose T_world_tool;                          // 工具点的世界系位姿。
    JointVecFor<JointCount> q;                   // 生成该缓存时的关节角 [rad]。
};
using ArmKinematics = ArmKinematicsFor<kArmDof>;

}  // namespace arm_ctrl
