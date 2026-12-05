// 多自由度串联机械臂测试夹具头文件：用于按任意关节数 JointCount 构造合成测试模型与运动学约束。
#pragma once

#include "arm_ctrl/model/robot_model.hpp"

namespace arm_ctrl::test {

// 功能：按指定关节数 JointCount 生成一组几何与惯性参数完备的非退化合成串联机械臂参数。
// 输入：模板参数 JointCount - 目标关节自由度数（如 7 或 8）。
// 输出：填充完整的 ArmParamsFor<JointCount>（含交替 Z/Y/X 转轴、对称限位 ±2.7 rad 与非零工具偏置）。
template <int JointCount>
ArmParamsFor<JointCount> serialChain() {
    ArmParamsFor<JointCount> params;
    // 依次交替选用 Z、Y、X 轴作为相邻关节转轴，避免相邻平行轴造成全臂秩亏。
    constexpr std::array<ur5e_params::Vec3, 3> axes{{
        {0.0, 0.0, 1.0}, {0.0, 1.0, 0.0}, {1.0, 0.0, 0.0}
    }};
    for (int i = 0; i < JointCount; ++i) {
        params.joints[i] = {nullptr, {{0.08, (i % 2 == 0) ? 0.03 : -0.02, 0.04}, ur5e_params::identity_quat},
                            axes[i % axes.size()],
                            {0.5, {0.02, 0.01, 0.02}, {0.002, 0.003, 0.004}, ur5e_params::identity_quat},
                            2.7, 40.0};
        params.home_rad[i] = 0.07 * (i % 3 - 1);  // 生成非零但居中的起始姿态 [rad]。
    }
    params.tool_pose_in_flange = {{0.08, 0.02, 0.03}, ur5e_params::identity_quat};
    return params;
}

// 功能：根据给定机械臂模型的角度限位生成统一的速度/加速度/jerk 测试约束结构体。
// 输入：model - 已构造的 RobotModelFor<JointCount> 实例。
// 输出：填充完整的 JointLimitsFor<JointCount>（速度 1 rad/s，加速度 3 rad/s²，jerk 10 rad/s³）。
template <int JointCount>
JointLimitsFor<JointCount> limitsFor(const RobotModelFor<JointCount>& model) {
    JointLimitsFor<JointCount> limits;
    limits.position_min = -model.angleLimits();
    limits.position_max = model.angleLimits();
    limits.max_velocity.setConstant(1.0);
    limits.max_acceleration.setConstant(3.0);
    limits.max_jerk.setConstant(10.0);
    return limits;
}

}  // namespace arm_ctrl::test
