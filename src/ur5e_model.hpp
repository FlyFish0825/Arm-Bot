#pragma once

#include <array>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include "params.hpp"  // 你原来的参数文件，原封不动





namespace ur5e {



struct Params {
    double timestep_s = ur5e_params::timestep_s;
    double joint_armature_kg_m2 = ur5e_params::joint_armature_kg_m2;
    ur5e_params::Vec3 gravity_world_m_s2 = ur5e_params::gravity_world_m_s2;
    std::array<double, ur5e_params::dof> home_rad = ur5e_params::home_rad;

    ur5e_params::Pose base_pose_in_world = ur5e_params::base_pose_in_world;
    ur5e_params::LinkInertia base_inertia = ur5e_params::base_inertia;
    ur5e_params::Pose tool_pose_in_flange = ur5e_params::tool_pose_in_flange;
    std::array<ur5e_params::Joint, ur5e_params::dof> joints = ur5e_params::joints;
};



//起一个别名，方便后续写 Eigen 变量
inline constexpr std::size_t dof = ur5e_params::dof;
using Vector6d = Eigen::Matrix<double, dof, 1>;       
using Matrix6d = Eigen::Matrix<double, dof, dof>;  // 算 6x6 雅可比矩阵时直接用


// 单个连杆的惯性参数（全 Eigen 版）
struct LinkInertiaModel {
    double mass_kg;
    Eigen::Vector3d com_m;
    Eigen::Matrix3d inertia_kg_m2;  // 已经算好的 3x3 惯性张量矩阵
};

// 单个关节参数（全 Eigen 版）
struct JointModel {
    const char* name;
    Eigen::Isometry3d T_parent_to_link;  // q = 0 时的 4x4 齐次变换矩阵
    Eigen::Vector3d axis_in_link;        // 转轴向量
    LinkInertiaModel link;
    double angle_limit_rad;
    double torque_limit_nm;
};

// 整台机器人的参数包（初始化一次，全局复用）
struct UR5eModel {
    double timestep_s;
    double joint_armature_kg_m2;
    Eigen::Vector3d gravity_world;
    Vector6d home_rad;

    Eigen::Isometry3d base_pose_in_world;
    LinkInertiaModel base_inertia;
    Eigen::Isometry3d tool_pose_in_flange;

    std::array<JointModel, ur5e_params::dof> joints;

    // 构造函数：程序启动时自动把 ur5e_params 全部转成 Eigen 变量存好
    explicit UR5eModel(const Params& p = Params{}) {
        timestep_s           = p.timestep_s;
        joint_armature_kg_m2 = p.joint_armature_kg_m2;
        gravity_world        = makeVec3(p.gravity_world_m_s2);
        home_rad             = makeVec6(p.home_rad);

        base_pose_in_world   = makePose(p.base_pose_in_world);
        base_inertia         = makeInertia(p.base_inertia);
        tool_pose_in_flange  = makePose(p.tool_pose_in_flange);

        for (std::size_t i = 0; i < ur5e_params::dof; ++i) {
            const auto& src = p.joints[i];
            auto& dst       = joints[i];

            dst.name             = src.name;
            dst.T_parent_to_link = makePose(src.link_pose_at_zero);
            dst.axis_in_link     = makeVec3(src.axis_in_link);
            dst.link             = makeInertia(src.link);
            dst.angle_limit_rad  = src.angle_limit_rad;
            dst.torque_limit_nm  = src.torque_limit_nm;
        }
    
    }

private:
    // 下面全是极简辅助函数，直接新建 Eigen 变量，不用任何 Map

    static Eigen::Vector3d makeVec3(const ur5e_params::Vec3& v) {
        return Eigen::Vector3d(v[0], v[1], v[2]);
    }

    static Vector6d makeVec6(const std::array<double, ur5e_params::dof>& arr) {
        Vector6d v;
        for (std::size_t i = 0; i < ur5e_params::dof; ++i) {
            v(i) = arr[i];
        }
        return v;
    }

    static Eigen::Quaterniond makeQuat(const ur5e_params::Quaternion& q) {
        // 你的顺序是 WXYZ，正好对应 Eigen::Quaterniond(w, x, y, z)
        return Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized();
    }

    static Eigen::Isometry3d makePose(const ur5e_params::Pose& p) {
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.translation() = makeVec3(p.xyz_m);
        T.linear()      = makeQuat(p.quat_wxyz).toRotationMatrix();
        return T;
    }

    static LinkInertiaModel makeInertia(const ur5e_params::LinkInertia& in) {
        Eigen::Matrix3d R = makeQuat(in.inertia_quat_wxyz).toRotationMatrix();
        Eigen::Vector3d diag = makeVec3(in.principal_inertia_kg_m2);

        LinkInertiaModel out;
        out.mass_kg       = in.mass_kg;
        out.com_m         = makeVec3(in.com_m);
        out.inertia_kg_m2 = R * diag.asDiagonal() * R.transpose();  //局部连杆坐标系的转动惯量矩阵
        return out;
    }
};

}  // namespace ur5e