#pragma once

// ============================================================================
// 第 1 层：机械臂建模参数规格与 UR5e 默认预设
//
// UR5e 默认参数取自 MuJoCo Menagerie 模型数据。
// 约定：
//   - 位姿 Pose 表示“子坐标系相对父坐标系”的刚体变换，四元数顺序为 WXYZ；
//   - 关节转轴在子连杆坐标系中表达，且经过该连杆坐标系原点；
//   - 惯量以绕质心的三个主惯量给出，再经惯性四元数旋转到连杆坐标系。
// 其他转轴串联臂（如 7 轴/8 轴）通过 ArmParamsFor<N> 提供自己的参数。
// ============================================================================

#include <array>
#include "arm_ctrl/ctrl_config.hpp"

namespace arm_ctrl::ur5e_params {

// 三维实数向量类型别名（常用于平移 [m]、转轴方向、重力 [m/s²] 或主惯量 [kg·m²]）。
using Vec3 = std::array<double, 3>;
// 单位四元数类型别名，元素顺序固定为 {w, x, y, z}。
using Quaternion = std::array<double, 4>;

// 刚体位姿规格（纯 POD 数据）：平移 + 单位四元数旋转。
struct Pose {
    Vec3 xyz_m;                 // 平移向量 [m]，在父坐标系中表达。
    Quaternion quat_wxyz;       // 旋转四元数（WXYZ 顺序，需为非零单位四元数）。
};

// 单个连杆的质量与刚体惯性参数。
// 组装方式：I_link = R_principal * diag(principal_inertia) * R_principal^T。
struct LinkInertia {
    double mass_kg;                      // 连杆质量 [kg]（须 >= 0）。
    Vec3 com_m;                          // 质心在当前子连杆局部坐标系中的坐标 [m]。
    Vec3 principal_inertia_kg_m2;        // 绕质心的三个主转动惯量 [kg·m²]（各分量须 >= 0）。
    Quaternion inertia_quat_wxyz;        // 惯性主轴坐标系相对当前连杆坐标系的定向（WXYZ）。
};

// 单个转动关节及其子连杆的完整物理与限位描述。
struct Joint {
    const char* name;                    // 关节名称指针（仅作标记；生命周期须长于模型构建期或由外部持有）。
    Pose link_pose_at_zero;              // 关节角 q = 0 时，子连杆相对父连杆（或底座）的静止位姿。
    Vec3 axis_in_link;                   // 转轴方向向量（非零），在子连杆局部坐标系中表达并过其原点。
    LinkInertia link;                    // 子连杆质量与刚体惯性参数。
    double angle_limit_rad;              // 对称物理位置限位 [-limit, +limit] [rad]（须 > 0）。
    double torque_limit_nm;              // 对称驱动力矩限位 [-limit, +limit] [N·m]（>= 0）。
};

// ---- 系统级常量 ----

// 默认仿真与实时控制周期 [s]（500 Hz）。
inline constexpr double timestep_s = 0.002;

// 世界系重力加速度矢量 [m/s²]。
inline constexpr Vec3 gravity_world_m_s2{0.0, 0.0, -9.81};

// 默认电机转子折算附加惯量 [kg·m²]；需要计入时由调用方补偿到刚体惯性结果。
inline constexpr double joint_armature_kg_m2 = 0.1;

// UR5e 默认零位/安全起始姿态关节角 [rad]（J1..J6）。
inline constexpr std::array<double, kArmDof> home_rad{
    -1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0
};

// ---- 安装外参 / 固定位姿 ----

inline constexpr double sqrt_half = 0.7071067811865475;            // 1/sqrt(2)，对应 90° 旋转的四元数分量。
inline constexpr Quaternion identity_quat{1.0, 0.0, 0.0, 0.0};     // 单位旋转四元数（WXYZ）。
inline constexpr Pose identity_pose{{0.0, 0.0, 0.0}, identity_quat};  // 单位刚体变换。

// 默认 UR5e 底座在世界系中的安装位姿（原点处绕 Z 轴旋转 180°）。
inline constexpr Pose base_pose_in_world{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, -1.0}};

// 底座本体的质量与惯性（固定基座，用于建模参数完整性与一致性检查）。
inline constexpr LinkInertia base_inertia{
    4.0, {0.0, 0.0, 0.0}, {0.00443333156, 0.00443333156, 0.0072}, identity_quat
};

// 默认 UR5e 工具点（TCP）相对末轴法兰（wrist_3_link）的固定偏置：沿 Y 平移 0.1 m 并旋转。
inline constexpr Pose tool_pose_in_flange{
    {0.0, 0.1, 0.0}, {-sqrt_half, sqrt_half, 0.0, 0.0}
};

// UR5e 六个转动关节链预设参数，从 J1（肩部偏航）到 J6（腕部转动）排列，下标 0..5。
// 每个条目的字段顺序：
//   name               关节名
//   link_pose_at_zero  q=0 时子连杆相对父连杆的位姿
//   axis_in_link       转轴方向（子连杆系）
//   link               子连杆质量/质心/主惯量/惯性定向
//   angle_limit_rad    对称位置限位 [rad]
//   torque_limit_nm    对称力矩限位 [N·m]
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

// 第 1 层公开参数结构别名：屏蔽 ur5e_params 命名空间细节。
using JointSpec = ur5e_params::Joint;
using PoseSpec = ur5e_params::Pose;
using LinkInertiaSpec = ur5e_params::LinkInertia;

// 机械臂整机建模与控制初始化参数结构体（按轴数 JointCount 实例化）。
// 六轴默认取 UR5e 预设；其他轴数由调用方完整填写 joints，底座与工具偏置默认取单位变换。
template <int JointCount>
struct ArmParamsFor {
    static_assert(JointCount > 0, "JointCount must be positive");
    double timestep_s = ur5e_params::timestep_s;                  // 控制周期 [s]。
    double joint_armature_kg_m2 = JointCount == kArmDof ?         // 等效转子附加惯量 [kg·m²]。
        ur5e_params::joint_armature_kg_m2 : 0.0;
    ur5e_params::Vec3 gravity_world_m_s2 = ur5e_params::gravity_world_m_s2;  // 世界系重力加速度 [m/s²]。
    std::array<double, JointCount> home_rad = [] {                // 默认起始姿态关节角 [rad]。
        if constexpr (JointCount == kArmDof) {
            return ur5e_params::home_rad;
        } else {
            return std::array<double, JointCount>{};
        }
    }();
    PoseSpec base_pose_in_world = JointCount == kArmDof ?         // 底座相对世界坐标系的固定安装位姿。
        ur5e_params::base_pose_in_world : ur5e_params::identity_pose;
    PoseSpec tool_pose_in_flange = JointCount == kArmDof ?        // 工具末端相对末轴法兰的固定外参偏置。
        ur5e_params::tool_pose_in_flange : ur5e_params::identity_pose;
    std::array<JointSpec, JointCount> joints = [] {               // 按底座到末端顺序排列的转动关节规格数组。
        if constexpr (JointCount == kArmDof) {
            return ur5e_params::joints;
        } else {
            return std::array<JointSpec, JointCount>{};
        }
    }();
};

// 默认六轴机械臂整机参数类型别名。
using ArmParams = ArmParamsFor<kArmDof>;

}  // namespace arm_ctrl
