// 将 URDF 的一条串联关节链转换为 ArmControl 运动学与动力学参数，独立于仿真环境。
// 导入结果以指定的底座连杆为参考，长度用米，质量用千克，角度用弧度，姿态四元数按 WXYZ 排列。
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

// 保留 URDF 的关节名和原始位置上下限，供调用方按实际非对称范围检查角度。
struct JointInfo {
    std::string name;         // URDF 中声明的关节名称。
    double lower_rad = 0.0;   // 位置下限 [rad]；连续转动关节（continuous）为负无穷。
    double upper_rad = 0.0;   // 位置上限 [rad]；连续转动关节（continuous）为正无穷。
};

// ArmControl 构造参数和对应的 URDF 关节信息，下标从 0 开始，按底座到末端排列。
template <int JointCount>
struct KinematicsParams {
    arm_ctrl::ArmParamsFor<JointCount> params;     // 含运动学与连杆刚体惯性参数（若 URDF 缺少 <inertial> 则对应连杆惯量置零）；关节附加惯量默认填零。
    std::array<JointInfo, JointCount> joints;      // 各轴对应的关节名称与真实非对称限位（按底座到末端排序）。
};

namespace detail {

// 解析得到的单个转动关节几何、惯性与限制参数。上游与下游固定关节的变换及刚体惯量均已合并。
struct JointGeometry {
    JointInfo info;                       // 关节名与位置上下限 [rad]。
    arm_ctrl::PoseSpec zero_pose;         // 关节角为零时，子连杆相对上游运动连杆（或底座）的静止位姿。
    arm_ctrl::ur5e_params::Vec3 axis;     // 子连杆局部坐标系中的单位转轴矢量。
    arm_ctrl::LinkInertiaSpec inertia;    // 合并下游全部固定子连杆后的子连杆刚体惯性（在子连杆坐标系中表达）。
    double effort_nm;                     // URDF 给出的力矩上限 [N·m]，缺省时填 0。
};

// 与模板关节数无关的解析结果，用于核对 URDF 中的实际轴数后再生成定长参数。
struct ChainGeometry {
    // 首个转动关节的父连杆相对用户指定底座的位姿（合并了底座至首轴之间的全部固定关节）。
    arm_ctrl::PoseSpec base_pose = arm_ctrl::ur5e_params::identity_pose;
    // 指定末端相对最后一个转动关节子连杆的位姿（合并了末轴至末端之间的全部固定关节）。
    arm_ctrl::PoseSpec tool_pose = arm_ctrl::ur5e_params::identity_pose;
    // 只收录独立转动关节，顺序从底座到末端，与关节角向量一致。
    std::vector<JointGeometry> joints;
};

// 功能：从 URDF 文件读取并提取 base_link 到 tip_link 的串联关节链（含几何与刚体惯性）。
// 输入：
//   file      - URDF 文件路径；
//   base_link - 基准连杆名（需存在于 URDF 中且为 tip_link 的祖先）；
//   tip_link  - 末端连杆名（需存在于 URDF 中）。
// 输出：合并全部固定关节变换及固定子树惯性后的底座位姿、转动关节列表及末端位姿；解析或校验失败时抛出异常。
ChainGeometry readChain(const std::filesystem::path& file, std::string_view base_link,
                        std::string_view tip_link);

}  // namespace detail

// 功能：从 URDF 文件导入 base_link 到 tip_link 的运动学与刚体惯性模型，生成可用于构造 RobotModelFor 的定长参数。
// 输入：
//   file      - URDF 文件路径；
//   base_link - 参考底座连杆名；
//   tip_link  - 末端工具连杆名；
//   模板参数 JointCount - 期望链上的独立转动关节数。
// 输出：包含 ArmParamsFor<JointCount> 与各轴真实非对称限位信息（joints）的 KinematicsParams；
//       若连杆未声明 <inertial> 则对应刚体惯性置零，附加转子惯量 joint_armature_kg_m2 置零；
//       轴数不匹配或解析/惯性张量校验失败时抛出 std::runtime_error。
template <int JointCount>
KinematicsParams<JointCount> loadUrdfKinematics(const std::filesystem::path& file,
                                                std::string_view base_link,
                                                std::string_view tip_link) {
    // 1. 解析并校验链上转动关节数量。
    const auto chain = detail::readChain(file, base_link, tip_link);
    if (chain.joints.size() != static_cast<std::size_t>(JointCount)) {
        throw std::runtime_error("URDF chain " + std::string(base_link) + " -> " +
                                 std::string(tip_link) + " has " +
                                 std::to_string(chain.joints.size()) + " rotational joints, expected " +
                                 std::to_string(JointCount));
    }

    // 2. 填充定长 ArmParamsFor 参数（含合并后的连杆惯性）与原始关节限位记录。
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
        // ArmControl 要求有限的对称限位。双侧区间取以零为中心的最大内接范围；
        // 单侧区间以外侧幅值满足模型构造要求，精确非对称限位由 joints 保留。
        const double inner_bound = std::min(-info.lower_rad, info.upper_rad);
        const double symmetric_bound = std::min(
            inner_bound > 0.0 ? inner_bound : std::max(-info.lower_rad, info.upper_rad),
            std::numeric_limits<double>::max());
        // 名称由 result.joints 持有，避免 ArmParams 中的裸指针引用已释放的解析数据。
        result.params.joints[i] = {
            nullptr, joint.zero_pose, joint.axis,
            joint.inertia,
            symmetric_bound, joint.effort_nm
        };
    }
    return result;
}

}  // namespace arm_urdf
