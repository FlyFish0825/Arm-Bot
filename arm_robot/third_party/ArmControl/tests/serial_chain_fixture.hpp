#pragma once

#include "arm_ctrl/robot_model.hpp"

namespace arm_ctrl::test {

template <int JointCount>
ArmParamsFor<JointCount> serialChain() {
    ArmParamsFor<JointCount> params;
    constexpr std::array<ur5e_params::Vec3, 3> axes{{
        {0.0, 0.0, 1.0}, {0.0, 1.0, 0.0}, {1.0, 0.0, 0.0}
    }};
    for (int i = 0; i < JointCount; ++i) {
        params.joints[i] = {nullptr, {{0.08, (i % 2 == 0) ? 0.03 : -0.02, 0.04}, ur5e_params::identity_quat},
                            axes[i % axes.size()],
                            {0.5, {0.02, 0.01, 0.02}, {0.002, 0.003, 0.004}, ur5e_params::identity_quat},
                            2.7, 40.0};
        params.home_rad[i] = 0.07 * (i % 3 - 1);
    }
    params.tool_pose_in_flange = {{0.08, 0.02, 0.03}, ur5e_params::identity_quat};
    return params;
}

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
