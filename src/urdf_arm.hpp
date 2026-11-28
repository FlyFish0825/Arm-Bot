// 将 URDF 的一条串联关节链转换为 ArmControl 运动学参数，独立于仿真环境。
// 导入结果以指定的底座连杆为参考，长度用米，角度用弧度，姿态四元数按 WXYZ 排列。
#pragma once

#include <arm_ctrl/robot_params.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace arm_urdf {

// 保留 URDF 的关节名和原始位置上下限，供调用方按实际范围检查角度。
struct JointInfo {
    std::string name;
    // 连续转动关节用负无穷和正无穷表示没有位置上下限。
    double lower_rad = 0.0;
    double upper_rad = 0.0;
};

// ArmControl 构造参数和对应的 URDF 关节信息，下标从 0 开始，按底座到末端排列。
template <int JointCount>
struct KinematicsParams {
    // 仅供运动学计算。刚体惯性和关节附加惯量在导入时填零。
    arm_ctrl::ArmParamsFor<JointCount> params;
    std::array<JointInfo, JointCount> joints;
};

namespace detail {

// 解析得到的单个转动关节。固定关节的变换已合并到相邻的位姿参数中。
struct JointGeometry {
    JointInfo info;
    arm_ctrl::PoseSpec zero_pose;        // 关节角为零时，子连杆相对上游运动连杆或建模底座的位姿。
    arm_ctrl::ur5e_params::Vec3 axis;    // 子连杆坐标系中的单位转轴。
    double effort_nm;                   // URDF 给出的力矩上限，单位为牛·米。缺省时填零。
};

// 与模板关节数无关的解析结果，用于核对 URDF 中的轴数后再生成定长参数。
struct ChainGeometry {
    // 首个转动关节的父连杆相对用户指定底座的位姿。
    arm_ctrl::PoseSpec base_pose = arm_ctrl::ur5e_params::identity_pose;
    // 指定末端相对最后一个转动关节的子连杆的位姿。
    arm_ctrl::PoseSpec tool_pose = arm_ctrl::ur5e_params::identity_pose;
    // 只收录独立转动关节，顺序与关节角向量一致。
    std::vector<JointGeometry> joints;
};

// 从 file 读取 URDF 并提取 base_link 到 tip_link 的关节链。两个连杆名均取自 URDF。
// 返回合并固定变换后的底座、转动关节及末端几何。
ChainGeometry readChain(const std::filesystem::path& file, std::string_view base_link,
                        std::string_view tip_link);

}

// 从 file 导入 base_link 到 tip_link 的运动学模型，JointCount 是链上的独立转动关节数。
// 返回用于构造 RobotModelFor 的定长参数，以及按关节角顺序排列的名称和原始位置上下限。
// 末端位姿以 base_link 为参考。惯性留为零，仅支持运动学用途。
template <int JointCount>
KinematicsParams<JointCount> loadUrdfKinematics(const std::filesystem::path& file,
                                               std::string_view base_link,
                                               std::string_view tip_link) {
    const auto chain = detail::readChain(file, base_link, tip_link);
    if (chain.joints.size() != static_cast<std::size_t>(JointCount)) {
        throw std::runtime_error("URDF chain " + std::string(base_link) + " -> " +
                                 std::string(tip_link) + " has " +
                                 std::to_string(chain.joints.size()) + " rotational joints, expected " +
                                 std::to_string(JointCount));
    }

    KinematicsParams<JointCount> result;
    result.params.base_pose_in_world = chain.base_pose;
    result.params.tool_pose_in_flange = chain.tool_pose;
    result.params.joint_armature_kg_m2 = 0.0;
    for (int i = 0; i < JointCount; ++i) {
        const auto& joint = chain.joints[i];
        const auto& info = joint.info;
        result.joints[i] = info;
        // 默认姿态优先取零角；零角在区间外时取最近的合法角度。
        result.params.home_rad[i] = std::clamp(0.0, info.lower_rad, info.upper_rad);
        // ArmControl 要求有限的对称限位。双侧区间取以零为中心的最大内接范围。
        // 单侧区间以外侧幅值满足模型构造要求，精确限位由 joints 保留。
        const double inner_bound = std::min(-info.lower_rad, info.upper_rad);
        const double symmetric_bound = std::min(
            inner_bound > 0.0 ? inner_bound : std::max(-info.lower_rad, info.upper_rad),
            std::numeric_limits<double>::max());
        // 名称由 joints 持有，避免库参数中的裸指针引用已释放的解析数据。
        result.params.joints[i] = {
            nullptr, joint.zero_pose, joint.axis,
            {0.0, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, arm_ctrl::ur5e_params::identity_quat},
            symmetric_bound, joint.effort_nm
        };
    }
    return result;
}

}
