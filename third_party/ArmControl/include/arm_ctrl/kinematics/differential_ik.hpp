// 差分逆运动学（Differential IK）公共接口：
// 由参考关节角、期望世界系末端旋量和可选目标位姿，计算本拍应执行的关节速度。
// 本文件只做速度级一步求解：不积分关节角、不检查关节限位、不持有控制状态；
// 参考状态推进、位置/速度限幅与自碰撞等安全约束由调用方（如 MultiArmVelocityQP）负责。
// 坐标系与单位：位姿和旋量均为世界系；平移 [m]、姿态 [rad]、线速度 [m/s]、角速度 [rad/s]、
// 关节速度 [rad/s]。
#ifndef ARM_CTRL_DIFFERENTIAL_IK_HPP
#define ARM_CTRL_DIFFERENTIAL_IK_HPP

#include "arm_ctrl/kinematics/inverse_kinematics.hpp"
#include "arm_ctrl/model/robot_model.hpp"

#include <cmath>

namespace arm_ctrl {

// 差分 IK 求解状态枚举。
enum class DifferentialIKStatus {
    Solved,           // 求解成功，dq_out 有效。
    InvalidInput,     // 输入或参数含非有限值/越界，输出已清零。
    NumericalFailure  // 阻尼最小二乘分解失败或结果非有限，输出已清零。
};

// 差分 IK 参数结构体。
struct DifferentialIKParams {
    double lambda = 0.02;     // DLS 阻尼 λ，无量纲，须 > 0；越大越稳、跟踪越软。
    double rot_weight = 0.3;  // 角速度行相对线速度行的权重 [m/rad]，须 > 0。
    double pose_gain = 30.0;  // 目标位姿误差反馈增益 [1/s]，须 >= 0；0 表示只用速度前馈。
};

namespace detail {

// 功能：差分 IK 的统一实现，供两个公共重载复用。
// 输入：
//   model               - 机械臂运动学模型；
//   q_ref               - 参考关节角 [rad]，不是实测角；
//   desired_twist_world - 期望世界系工具旋量 [m/s; rad/s]，作为速度前馈；
//   target_pose_world   - 可选目标世界系工具位姿；nullptr 表示不加入位姿误差反馈；
//   params              - 差分 IK 参数（阻尼、旋转权重、误差反馈增益）；
// 输出：
//   dq_out              - 关节速度 [rad/s]；入口清零，失败保持零，成功写解；
//   pose_error_out      - 可选输出的未加权六维位姿误差 [m; rad]；入口清零，失败保持零；
// 返回值：
//   DifferentialIKStatus::Solved 表示 dq_out 有效；InvalidInput/NumericalFailure 均保持零速度。
// 失败行为：
//   输入非有限或参数越界返回 InvalidInput；DLS 分解失败或解非有限返回 NumericalFailure。
template <int JointCount>
DifferentialIKStatus differentialIKImpl(
    const RobotModelFor<JointCount>& model,
    const JointVecFor<JointCount>& q_ref,
    const TwistVec& desired_twist_world,
    const Pose* target_pose_world,
    JointVecFor<JointCount>& dq_out,
    const DifferentialIKParams& params,
    TwistVec* pose_error_out) {
    // 1. 先复制输入：允许调用方把 dq_out 与 q_ref 别名，清输出不会破坏计算输入。
    const JointVecFor<JointCount> q = q_ref;
    const TwistVec desired_twist = desired_twist_world;
    Pose target_pose = Pose::Identity();
    const bool has_target = target_pose_world != nullptr;
    if (has_target) {
        target_pose = *target_pose_world;
    }

    // 2. 入口清零输出：失败时保持零速度，避免调用方忽略状态后继续沿上一拍速度运动。
    dq_out.setZero();
    if (pose_error_out != nullptr) {
        pose_error_out->setZero();
    }

    // 3. 输入与参数合法性检查；任何非有限值或越界参数都直接拒绝。
    if (!q.allFinite() || !desired_twist.allFinite() ||
        (has_target && !target_pose.matrix().allFinite()) ||
        !std::isfinite(params.lambda) || params.lambda <= 0.0 ||
        !std::isfinite(params.rot_weight) || params.rot_weight <= 0.0 ||
        !std::isfinite(params.pose_gain) || params.pose_gain < 0.0) {
        return DifferentialIKStatus::InvalidInput;
    }

    // 4. 在参考关节角处计算正运动学与工具雅可比。
    const auto kin = model.kinematics(q);
    auto J = model.toolJacobian(kin);

    // 5. 速度前馈 + 可选位姿误差反馈。误差反馈只改变本拍速度，不积分参考状态。
    TwistVec velocity = desired_twist;
    TwistVec error = TwistVec::Zero();
    if (has_target) {
        error = poseError(target_pose, kin.T_world_tool);
        if (params.pose_gain > 0.0) {
            velocity += params.pose_gain * error;
        }
    }

    // 6. 角速度行与角速度分量乘同一权重，使平移/转动在最小二乘代价中量纲一致。
    J.template bottomRows<3>() *= params.rot_weight;
    velocity.tail<3>() *= params.rot_weight;

    // 7. 复用固定阻尼 DLS：dq = Jᵀ(JJᵀ + λ²I)⁻¹V，使用定长 LDLT，无堆分配。
    IKParamsFor<JointCount> ik_params{};
    ik_params.fixed_lambda = params.lambda;
    JointVecFor<JointCount> dq = JointVecFor<JointCount>::Zero();
    if (!solveIncrement(J, velocity, IKMode::FixedDLS, ik_params, dq) || !dq.allFinite()) {
        return DifferentialIKStatus::NumericalFailure;
    }

    dq_out = dq;
    if (pose_error_out != nullptr) {
        *pose_error_out = error;
    }
    return DifferentialIKStatus::Solved;
}

}  // namespace detail

// 功能：差分 IK（仅速度前馈）；由参考关节角与期望世界系末端旋量计算关节速度。
// 输入：
//   model               - 机械臂运动学模型；
//   q_ref               - 参考关节角 [rad]，不是实测角；
//   desired_twist_world - 期望世界系工具旋量 [m/s; rad/s]；
//   params              - 差分 IK 参数；
// 输出：
//   dq_out              - 关节速度 [rad/s]；入口清零，失败保持零，成功写解；
//   pose_error_out      - 可选输出的未加权六维位姿误差 [m; rad]；本重载无目标位姿，恒为零；
// 返回值：
//   DifferentialIKStatus 状态码；失败时 dq_out 为零。
template <int JointCount>
DifferentialIKStatus differentialIK(
    const RobotModelFor<JointCount>& model,
    const JointVecFor<JointCount>& q_ref,
    const TwistVec& desired_twist_world,
    JointVecFor<JointCount>& dq_out,
    const DifferentialIKParams& params = {},
    TwistVec* pose_error_out = nullptr) {
    return detail::differentialIKImpl(model, q_ref, desired_twist_world, nullptr, dq_out,
                                      params, pose_error_out);
}

// 功能：差分 IK（速度前馈 + 目标位姿误差反馈）。
// 输入：
//   model               - 机械臂运动学模型；
//   q_ref               - 参考关节角 [rad]，不是实测角；
//   desired_twist_world - 期望世界系工具旋量 [m/s; rad/s]；
//   target_pose_world   - 目标世界系工具位姿；误差项为 pose_gain 乘以位姿误差；
//   params              - 差分 IK 参数；
// 输出：
//   dq_out              - 关节速度 [rad/s]；入口清零，失败保持零，成功写解；
//   pose_error_out      - 可选输出的未加权六维位姿误差 [m; rad]；
// 返回值：
//   DifferentialIKStatus 状态码；不检查关节限位，越界由调用方的 QP 或限幅处理。
template <int JointCount>
DifferentialIKStatus differentialIK(
    const RobotModelFor<JointCount>& model,
    const JointVecFor<JointCount>& q_ref,
    const TwistVec& desired_twist_world,
    const Pose& target_pose_world,
    JointVecFor<JointCount>& dq_out,
    const DifferentialIKParams& params = {},
    TwistVec* pose_error_out = nullptr) {
    return detail::differentialIKImpl(model, q_ref, desired_twist_world, &target_pose_world,
                                      dq_out, params, pose_error_out);
}

}  // namespace arm_ctrl

#endif  // ARM_CTRL_DIFFERENTIAL_IK_HPP
