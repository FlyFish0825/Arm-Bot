// 演示辅助模块：生成单臂 J2 正弦测试轨迹及简单的关节 PD + 重力补偿控制律。
// 注意：仅用于原型演示或连通性自检；实际控制器应自行接入真实限幅与保护逻辑。
#pragma once

#include "arm_ctrl/ctrl_types.hpp"

#include <cmath>

namespace arm_ctrl {

// 演示用关节参考状态（位置与期望前馈速度）。
template <int JointCount>
struct JointReferenceFor {
    JointVecFor<JointCount> q;   // 参考关节角 [rad]。
    JointVecFor<JointCount> dq;  // 参考关节角速度 [rad/s]。
};

// 默认六轴演示参考状态类型别名。
using JointReference = JointReferenceFor<kArmDof>;

// 功能：生成 J2 正弦往复参考轨迹，其余关节保持在 home 零位不变。
// 输入：
//   home   - 各轴基准关节角 [rad]（要求 JointCount >= 2）；
//   time_s - 当前演示时间 [s]。
// 输出：time_s 时刻对应的 JointReferenceFor（含 J2 正弦位置与解析求导后的前馈速度）。
template <int JointCount>
JointReferenceFor<JointCount> demoReference(const JointVecFor<JointCount>& home, double time_s) {
    static_assert(JointCount >= 2, "The J2 demonstration needs at least two joints");
    constexpr double amplitude_rad = 0.35;        // J2 摆动幅值 [rad]。
    constexpr double angular_rate_rad_s = 10.0;   // 正弦角频率 [rad/s]。
    JointReferenceFor<JointCount> ref{home, JointVecFor<JointCount>::Zero()};
    ref.q[1] += amplitude_rad * std::sin(angular_rate_rad_s * time_s);
    ref.dq[1] = amplitude_rad * angular_rate_rad_s * std::cos(angular_rate_rad_s * time_s);
    return ref;
}

// 功能：根据参考状态、实测状态与重力项计算关节 PD + 重力补偿控制力矩（不执行指令限幅）。
// 输入：
//   ref        - 参考关节位置与速度；
//   state      - 实测关节位置与速度；
//   gravity_nm - 当前构型下的重力补偿力矩 [N·m]。
// 输出：JointCount 维关节指令力矩向量 [N·m]（指令限幅需由调用方在外部处理）。
template <int JointCount>
JointVecFor<JointCount> demoTorque(const JointReferenceFor<JointCount>& ref,
                                  const ArmStateFor<JointCount>& state,
                                  const JointVecFor<JointCount>& gravity_nm) {
    constexpr double kp = 2000.0;  // 演示用高刚度比例增益 [N·m/rad]。
    constexpr double kd = 500.0;   // 演示用速度阻尼增益 [N·m·s/rad]。
    return gravity_nm + kp * (ref.q - state.q) + kd * (ref.dq - state.dq);
}

// 功能：保留六轴非模板重载接口，方便现有调用方直接传入可隐式转换的 Eigen 表达式。
// 输入/输出语义分别与同名模板函数 demoReference<6> / demoTorque<6> 一致。
JointReference demoReference(const JointVec& home, double time_s);
JointVec demoTorque(const JointReference& ref, const ArmState& state, const JointVec& gravity_nm);

}  // namespace arm_ctrl
