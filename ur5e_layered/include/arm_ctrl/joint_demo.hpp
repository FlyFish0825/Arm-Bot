#pragma once

#include "arm_ctrl/ctrl_types.hpp"

#include <cmath>

namespace arm_ctrl {

template <int JointCount>
struct JointReferenceFor {
    JointVecFor<JointCount> q;   // [rad]
    JointVecFor<JointCount> dq;  // [rad/s]
};

using JointReference = JointReferenceFor<kArmDof>;

// J2 正弦参考，其余关节保持 home。
template <int JointCount>
JointReferenceFor<JointCount> demoReference(const JointVecFor<JointCount>& home, double time_s) {
    static_assert(JointCount >= 2, "The J2 demonstration needs at least two joints");
    constexpr double amplitude_rad = 0.35;
    constexpr double angular_rate_rad_s = 10.0;
    JointReferenceFor<JointCount> ref{home, JointVecFor<JointCount>::Zero()};
    ref.q[1] += amplitude_rad * std::sin(angular_rate_rad_s * time_s);
    ref.dq[1] = amplitude_rad * angular_rate_rad_s * std::cos(angular_rate_rad_s * time_s);
    return ref;
}

// 演示用关节 PD 加重力补偿，单位 N·m。指令限幅由调用方处理。
template <int JointCount>
JointVecFor<JointCount> demoTorque(const JointReferenceFor<JointCount>& ref,
                                  const ArmStateFor<JointCount>& state,
                                  const JointVecFor<JointCount>& gravity_nm) {
    constexpr double kp = 2000.0;
    constexpr double kd = 500.0;
    return gravity_nm + kp * (ref.q - state.q) + kd * (ref.dq - state.dq);
}

// 保留六轴接口，允许现有调用方传入可转换的 Eigen 表达式。
JointReference demoReference(const JointVec& home, double time_s);
JointVec demoTorque(const JointReference& ref, const ArmState& state, const JointVec& gravity_nm);

}  // namespace arm_ctrl
