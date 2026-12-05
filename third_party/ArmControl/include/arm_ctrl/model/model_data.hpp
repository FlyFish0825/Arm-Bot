#pragma once

// ============================================================================
// 机器人模型数据：URDF 导入结果或生成头文件与 core 算法之间的纯数据边界。
//
// 本文件属于 core 组件，不依赖 TinyXML2、不读文件，core-only 工程可以直接
// 包含它，并用其中的 params 构造 RobotModelFor<N>。
// ============================================================================

#include "arm_ctrl/model/robot_params.hpp"

#include <array>
#include <string>

namespace arm_ctrl {

// 单条串联臂的完整模型数据。
// 生命周期：由导入函数或生成头文件提供；params 可直接传给 RobotModelFor<N>。
// 命名约定：params.joints[i].name 保持 nullptr，名称统一放在 joint_names[i]，
//           避免结构体拷贝后裸指针悬空；模型计算本身不使用名称。
template <int JointCount>
struct RobotModelData {
    static_assert(JointCount > 0, "JointCount must be positive");

    ArmParamsFor<JointCount> params{};                  // 可直接用于构造 RobotModelFor<JointCount>。
    std::array<std::string, JointCount> joint_names{};  // J1..JN 关节名称，仅用于标记和诊断。
    std::array<double, JointCount> lower_rad{};         // 各轴真实位置下限 [rad]；continuous 为 -inf。
    std::array<double, JointCount> upper_rad{};         // 各轴真实位置上限 [rad]；continuous 为 +inf。
    std::array<double, JointCount> effort_nm{};         // 各轴力矩上限 [N·m]；0 表示 URDF 未提供。
    std::array<double, JointCount> velocity_rad_s{};    // 各轴速度上限 [rad/s]；0 表示 URDF 未提供。
};

}  // namespace arm_ctrl
