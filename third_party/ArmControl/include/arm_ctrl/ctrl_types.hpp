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

// 单臂 JointCount 轴关节空间列向量类型别名（常用单位：[rad]、[rad/s]、[N·m]）。
template <int JointCount>
using JointVecFor = Eigen::Matrix<double, JointCount, 1>;

// 默认六轴单臂关节向量类型别名。
using JointVec = JointVecFor<kArmDof>;

// 同轴数多臂拼接关节向量类型别名，按调用方给出的手臂顺序排列。
template <int ArmCount, int JointCount = kArmDof>
using ArmJointVec = JointVecFor<JointCount * ArmCount>;

// 默认双六轴机械臂拼接关节向量类型别名（12 维）。
using DualJointVec = ArmJointVec<kNumArms>;

// 单臂 JointCount x JointCount 关节空间方阵类型别名（如质量矩阵 [kg·m²]）。
template <int JointCount>
using JointMatrixFor = Eigen::Matrix<double, JointCount, JointCount>;

// 默认六轴关节空间方阵类型别名。
using JointMatrix = JointMatrixFor<kArmDof>;

// 笛卡尔空间六维速度/位姿误差旋量：[线速度 m/s (或位置误差 m); 角速度 rad/s (或轴角误差 rad)]，世界系。
using TwistVec = Eigen::Matrix<double, kCartesianDof, 1>;

// 笛卡尔空间六维通用列向量（分量含义由使用场景决定，如导纳增益、漂移等），世界系。
using Vec6 = Eigen::Matrix<double, kCartesianDof, 1>;

// 笛卡尔空间六维广义力/力矩：[力 N; 力矩 N·m]，世界系。
using WrenchVec = Eigen::Matrix<double, kCartesianDof, 1>;

// 工具雅可比矩阵（6 x JointCount）：上三行线速度、下三行角速度，均在世界系；列数随关节数变化。
template <int JointCount>
using ToolJacobianFor = Eigen::Matrix<double, kCartesianDof, JointCount>;

// 連杆空间点线速度雅可比矩阵（3 x JointCount），世界系。
template <int JointCount>
using PointJacobianFor = Eigen::Matrix<double, 3, JointCount>;

// 默认六轴工具与点雅可比类型别名。
using ToolJacobian = ToolJacobianFor<kArmDof>;
using PointJacobian = PointJacobianFor<kArmDof>;

// 齐次刚体变换（Eigen 3D 等距变换）：由子坐标系映射到父/世界坐标系，平移单位 [m]。
using Pose = Eigen::Isometry3d;

// 单个关节链的运动学物理约束：位置/速度/加速度/加加速度（jerk）上下限。
template <int JointCount>
struct JointLimitsFor {
    JointVecFor<JointCount> position_min = JointVecFor<JointCount>::Zero();      // 各轴最小位置下限 [rad]。
    JointVecFor<JointCount> position_max = JointVecFor<JointCount>::Zero();      // 各轴最大位置上限 [rad]。
    JointVecFor<JointCount> max_velocity = JointVecFor<JointCount>::Zero();      // 各轴最大角速度幅值 [rad/s]（须 > 0）。
    JointVecFor<JointCount> max_acceleration = JointVecFor<JointCount>::Zero();  // 各轴最大角加速度幅值 [rad/s²]（须 > 0）。
    JointVecFor<JointCount> max_jerk = JointVecFor<JointCount>::Zero();          // 各轴最大加加速度幅值 [rad/s³]（须 > 0）。
};
// 默认六轴运动限制类型别名。
using JointLimits = JointLimitsFor<kArmDof>;

// 单臂关节传感器瞬时反馈：关节位置与角速度。
template <int JointCount>
struct ArmStateFor {
    JointVecFor<JointCount> q = JointVecFor<JointCount>::Zero();   // 实测关节位置 [rad]。
    JointVecFor<JointCount> dq = JointVecFor<JointCount>::Zero();  // 实测关节角速度 [rad/s]。
};
// 默认六轴传感器状态类型别名。
using ArmState = ArmStateFor<kArmDof>;

// 单臂正运动学缓存快照：由 RobotModelFor::kinematics() 一次算好，供雅可比与动力学等下游接口只读消费。
template <int JointCount>
struct ArmKinematicsFor {
    std::array<Pose, JointCount> T_world_link;  // 各转动关节子连杆相对世界系的位姿（下标 0..JointCount-1）。
    Pose T_world_tool;                          // 工具末端点（TCP）相对世界系的位姿 [m]。
    JointVecFor<JointCount> q;                  // 生成本缓存快照时对应的关节角向量 [rad]。
};
// 默认六轴运动学缓存类型别名。
using ArmKinematics = ArmKinematicsFor<kArmDof>;

}  // namespace arm_ctrl
