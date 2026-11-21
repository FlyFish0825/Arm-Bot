#pragma once

#include <array>
#include <cstddef>

namespace ur5e_params {

using Vec3 = std::array<double, 3>;
using Quaternion = std::array<double, 4>;  // 单位四元数，顺序为 WXYZ。

struct Pose {
    Vec3 xyz_m;
    Quaternion quat_wxyz;
};

struct LinkInertia {
    double mass_kg;
    Vec3 com_m;                          // 质心在连杆坐标系中的坐标。
    Vec3 principal_inertia_kg_m2;         // 绕质心的三个主惯量。
    Quaternion inertia_quat_wxyz;        // 惯性坐标系相对连杆坐标系的定向。
};

struct Joint {
    const char* name;
    Pose link_pose_at_zero;              // q = 0 时子连杆相对父连杆的位姿。
    Vec3 axis_in_link;                   // 转轴在子连杆坐标系中表达，经过其原点。
    LinkInertia link;
    double angle_limit_rad;              // 对称物理限位 [-limit, +limit]。
    double torque_limit_nm;              // 对称驱动力矩限位 [-limit, +limit]。
};

// 数据取自 models/ur5e/ur5e.xml，坐标系与该仿真模型一致。
inline constexpr std::size_t dof = 6;
inline constexpr double timestep_s = 0.002;
inline constexpr Vec3 gravity_world_m_s2{0.0, 0.0, -9.81};
inline constexpr double joint_armature_kg_m2 = 0.1;  // 每轴的等效附加惯量。
inline constexpr std::array<double, dof> home_rad{
    -1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0
};

inline constexpr double sqrt_half = 0.7071067811865475;
inline constexpr Quaternion identity_quat{1.0, 0.0, 0.0, 0.0};
inline constexpr Pose base_pose_in_world{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, -1.0}};
inline constexpr LinkInertia base_inertia{
    4.0, {0.0, 0.0, 0.0}, {0.00443333156, 0.00443333156, 0.0072}, identity_quat
};
inline constexpr Pose tool_pose_in_flange{
    {0.0, 0.1, 0.0}, {-sqrt_half, sqrt_half, 0.0, 0.0}
};

// 从 J1 到 J6 排列。数组下标从 0 开始。
inline constexpr std::array<Joint, dof> joints{{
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
