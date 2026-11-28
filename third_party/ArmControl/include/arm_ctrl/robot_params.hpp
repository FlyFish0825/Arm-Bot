#pragma once

// ============================================================================
// 第 1 层：UR5e 机械臂物理参数
//
// UR5e 默认参数取自 Menagerie 模型数据。
// 约定：
//   - 位姿 Pose 表示"子坐标系相对父坐标系"的变换，四元数顺序为 WXYZ；
//   - 关节转轴在子连杆坐标系中表达，且经过该连杆坐标系原点；
//   - 惯量以绕质心的三个主惯量给出，再经惯性四元数旋转到连杆坐标系。
// 其他转轴串联臂通过 ArmParamsFor<N> 提供自己的参数。
// ============================================================================

#include <array>
#include "arm_ctrl/ctrl_config.hpp"

namespace arm_ctrl::ur5e_params {

using Vec3 = std::array<double, 3>;
using Quaternion = std::array<double, 4>;  // 单位四元数，顺序为 WXYZ。

// 刚体位姿（纯数据）：平移 + 单位四元数旋转。
struct Pose {
    Vec3 xyz_m;                 // 平移 [m]，在父坐标系中表达
    Quaternion quat_wxyz;       // 旋转（WXYZ 顺序，需为单位四元数）
};

// 单个连杆的质量与惯性参数。
// 组装方式：I_link = R_principal * diag(principal_inertia) * R_principal^T。
struct LinkInertia {
    double mass_kg;                      // 连杆质量 [kg]
    Vec3 com_m;                          // 质心在连杆坐标系中的坐标 [m]
    Vec3 principal_inertia_kg_m2;        // 绕质心的三个主惯量 [kg·m²]
    Quaternion inertia_quat_wxyz;        // 惯性主轴坐标系相对连杆坐标系的定向（WXYZ）
};

// 单个转动关节及其子连杆的完整描述。
struct Joint {
    const char* name;                    // 关节名，便于标记模型中的关节。
    Pose link_pose_at_zero;              // q = 0 时子连杆相对父连杆的位姿
    Vec3 axis_in_link;                   // 转轴单位向量，在子连杆坐标系中表达，经过其原点
    LinkInertia link;                    // 子连杆质量与惯性
    double angle_limit_rad;              // 对称物理限位 [-limit, +limit] [rad]
    double torque_limit_nm;              // 对称驱动力矩限位 [-limit, +limit] [N·m]
};

// ---- 系统级常量 ----

// 仿真/控制周期 [s]：500 Hz。
inline constexpr double timestep_s = 0.002;

// 世界系重力加速度 [m/s²]。
inline constexpr Vec3 gravity_world_m_s2{0.0, 0.0, -9.81};

// 每轴电机等效附加惯量 [kg·m²]。需要计入时，由调用方补到刚体模型结果。
inline constexpr double joint_armature_kg_m2 = 0.1;
inline constexpr std::array<double, kArmDof> home_rad{
    -1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0
};

// ---- 安装外参 / 固定位姿 ----

inline constexpr double sqrt_half = 0.7071067811865475;
inline constexpr Quaternion identity_quat{1.0, 0.0, 0.0, 0.0};
inline constexpr Pose identity_pose{{0.0, 0.0, 0.0}, identity_quat};

// 默认底座在世界系中的位姿，绕 Z 轴旋转 180°。
inline constexpr Pose base_pose_in_world{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, -1.0}};

// 底座本体的质量与惯性（固定不动的基座，参与动力学一致性检查）。
inline constexpr LinkInertia base_inertia{
    4.0, {0.0, 0.0, 0.0}, {0.00443333156, 0.00443333156, 0.0072}, identity_quat
};

// 工具点相对法兰（wrist_3_link）的固定偏置：沿 y 平移 0.1 m 并旋转。
inline constexpr Pose tool_pose_in_flange{
    {0.0, 0.1, 0.0}, {-sqrt_half, sqrt_half, 0.0, 0.0}
};

// 六个关节链参数，从 J1（肩部偏航）到 J6（腕部转动）排列，下标 0..5。
// 每个条目的字段顺序：
//   name            关节名
//   link_pose_at_zero  q=0 时子连杆相对父连杆的位姿
//   axis_in_link     转轴方向（子连杆系）
//   link             子连杆质量/质心/主惯量/惯性定向
//   angle_limit_rad  对称位置限位
//   torque_limit_nm  对称力矩限位
inline constexpr std::array<Joint, kArmDof> joints{{
    {
        "shoulder_pan_joint",
        {{0.0, 0.0, 0.163}, identity_quat},
        {0.0, 0.0, 1.0},
        {3.7, {0.0, 0.0, 0.0}, {0.0102675, 0.0102675, 0.00666}, identity_quat},
        6.28319, 150.0
    },
    {
        "shoulder_lift_joint",
        {{0.0, 0.138, 0.0}, {sqrt_half, 0.0, sqrt_half, 0.0}},
        {0.0, 1.0, 0.0},
        {8.393, {0.0, 0.0, 0.2125}, {0.133886, 0.133886, 0.0151074}, identity_quat},
        6.28319, 150.0
    },
    {
        "elbow_joint",
        {{0.0, -0.131, 0.425}, identity_quat},
        {0.0, 1.0, 0.0},
        {2.275, {0.0, 0.0, 0.196}, {0.0311796, 0.0311796, 0.004095}, identity_quat},
        3.1415, 150.0
    },
    {
        "wrist_1_joint",
        {{0.0, 0.0, 0.392}, {sqrt_half, 0.0, sqrt_half, 0.0}},
        {0.0, 1.0, 0.0},
        {1.219, {0.0, 0.127, 0.0}, {0.0025599, 0.0025599, 0.0021942}, identity_quat},
        6.28319, 28.0
    },
    {
        "wrist_2_joint",
        {{0.0, 0.127, 0.0}, identity_quat},
        {0.0, 0.0, 1.0},
        {1.219, {0.0, 0.0, 0.1}, {0.0025599, 0.0025599, 0.0021942}, identity_quat},
        6.28319, 28.0
    },
    {
        "wrist_3_joint",
        {{0.0, 0.0, 0.1}, identity_quat},
        {0.0, 1.0, 0.0},
        {0.1889, {0.0, 0.0771683, 0.0}, {0.000132134, 0.0000990863, 0.0000990863},
         {sqrt_half, 0.0, 0.0, sqrt_half}},
        6.28319, 28.0
    }
}};

}  // namespace ur5e_params

namespace arm_ctrl {

using JointSpec = ur5e_params::Joint;
using PoseSpec = ur5e_params::Pose;
using LinkInertiaSpec = ur5e_params::LinkInertia;

// 六轴默认取 UR5e 预设。其他轴数由调用方完整填写 joints，底座与工具偏置默认单位变换。
template <int JointCount>
struct ArmParamsFor {
    static_assert(JointCount > 0, "JointCount must be positive");
    double timestep_s = ur5e_params::timestep_s;
    double joint_armature_kg_m2 = JointCount == kArmDof ? ur5e_params::joint_armature_kg_m2 : 0.0;
    ur5e_params::Vec3 gravity_world_m_s2 = ur5e_params::gravity_world_m_s2;
    std::array<double, JointCount> home_rad = [] {
        if constexpr (JointCount == kArmDof) {
            return ur5e_params::home_rad;
        } else {
            return std::array<double, JointCount>{};
        }
    }();
    PoseSpec base_pose_in_world = JointCount == kArmDof ?
        ur5e_params::base_pose_in_world : ur5e_params::identity_pose;
    PoseSpec tool_pose_in_flange = JointCount == kArmDof ?
        ur5e_params::tool_pose_in_flange : ur5e_params::identity_pose;
    std::array<JointSpec, JointCount> joints = [] {
        if constexpr (JointCount == kArmDof) {
            return ur5e_params::joints;
        } else {
            return std::array<JointSpec, JointCount>{};
        }
    }();
};

using ArmParams = ArmParamsFor<kArmDof>;

}  // namespace arm_ctrl
