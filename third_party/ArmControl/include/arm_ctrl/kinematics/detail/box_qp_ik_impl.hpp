// 盒约束 QP 逆运动学模板实现：参数校验、工作区初始化与「高斯-牛顿 + 盒约束 QP」外层迭代循环。
#ifndef ARM_CTRL_DETAIL_BOX_QP_IK_IMPL_HPP
#define ARM_CTRL_DETAIL_BOX_QP_IK_IMPL_HPP

#ifndef ARM_CTRL_BOX_QP_IK_HPP
#include "arm_ctrl/kinematics/box_qp_ik.hpp"
#endif

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace arm_ctrl {

// 功能：参数合法性校验，详见 BoxQPIKFor::validate 声明。
template <int JointCount>
void BoxQPIKFor<JointCount>::validate(const BoxQPIKParamsFor<JointCount>& params) {
    if (params.max_iter < 1 || !std::isfinite(params.pos_tol) || params.pos_tol <= 0.0 ||
        !std::isfinite(params.rot_tol) || params.rot_tol <= 0.0 ||
        !std::isfinite(params.rot_weight) || params.rot_weight < 0.0 ||
        !std::isfinite(params.damping) || params.damping <= 0.0 ||
        !std::isfinite(params.step_gain) || params.step_gain <= 0.0 ||
        !std::isfinite(params.max_joint_step) || params.max_joint_step <= 0.0 ||
        !std::isfinite(params.max_step_norm) || params.max_step_norm <= 0.0 ||
        !std::isfinite(params.time_budget_us) || params.time_budget_us < 0.0) {
        throw std::invalid_argument("Invalid box QP IK parameters");
    }
}

// 功能：构造并初始化 DAQP 工作区，详见 BoxQPIKFor 构造声明。
template <int JointCount>
BoxQPIKFor<JointCount>::BoxQPIKFor(const BoxQPIKParamsFor<JointCount>& params) : params_(params) {
    validate(params_);
    // QP-IK 只使用变量上下界，故一般约束行数为 0；边界初值取 0，由 solve() 每步刷新。
    workspace_.initialize({JointCount, 0, H_.data(), f_.data(), a_placeholder_.data(),
                           lower_.data(), upper_.data(), sense_.data()});
}

// 功能：在线替换参数，详见 BoxQPIKFor::setParams 声明。
template <int JointCount>
void BoxQPIKFor<JointCount>::setParams(const BoxQPIKParamsFor<JointCount>& params) {
    validate(params);
    params_ = params;
}

// 功能：单初值盒约束 QP 逆解，详见 BoxQPIKFor::solve 声明。
template <int JointCount>
BoxQPIKStatus BoxQPIKFor<JointCount>::solve(const RobotModelFor<JointCount>& model, const Pose& target_world,
                                            const Vector& q_init, Vector& q_result) {
    // 1. 合法性与时间预算预检；求解在局部副本上进行，避免超时回滚破坏调用方初值。
    if (!q_init.allFinite() || !target_world.matrix().allFinite()) {
        return BoxQPIKStatus::NumericalFailure;
    }
    const auto deadline = detail::ikDeadline(params_.time_budget_us);
    Vector q = q_init;  // 局部迭代工作副本 [rad]。
    const Vector& limits = model.angleLimits();
    // 盒约束以「当前点位于限位内」为前提：初值超限时信赖域内没有可行增量，直接判不可行。
    if (!((q.array().abs() <= limits.array()).all())) {
        return BoxQPIKStatus::QpInfeasible;
    }

    // 2. 信赖域半径：同时满足单关节步长上限与整步欧氏范数上限（按关节数折算为各轴等效盒约束）。
    const double trust = std::min(params_.max_joint_step,
                                  params_.max_step_norm / std::sqrt(static_cast<double>(JointCount)));
    constexpr double bound_tolerance = 1e-6;  // 增量边界后验校验容差 [rad]。

    auto kin = model.kinematics(q);
    TwistVec error = detail::poseError(target_world, kin.T_world_tool);
    for (int iter = 0; iter < params_.max_iter; ++iter) {
        // 3. 收敛判据：位置与姿态误差分别与各自容差比较，与 DLS 求解器保持一致。
        if (error.head<3>().squaredNorm() < params_.pos_tol * params_.pos_tol &&
            error.tail<3>().squaredNorm() < params_.rot_tol * params_.rot_tol) {
            q_result = q;
            return BoxQPIKStatus::Converged;
        }
        if (detail::ikDeadlineReached(deadline)) {
            q_result = q_init;
            return BoxQPIKStatus::TimeBudgetExceeded;
        }

        // 4. 组装加权雅可比与加权误差：旋转行与旋转误差同乘 rot_weight，使平移与旋转量纲一致。
        auto J = model.toolJacobian(kin);
        J.template bottomRows<3>() *= params_.rot_weight;
        const TwistVec weighted_error = detail::weightedError(error, params_.rot_weight);

        // 5. QP 目标：二次项 JᵀWJ + damping·I 保证严格正定，一次项 −step_gain·JᵀW·e 提供下降方向。
        H_.noalias() = J.transpose() * J;
        H_.diagonal().array() += params_.damping;
        f_.noalias() = -params_.step_gain * (J.transpose() * weighted_error);
        if (!H_.allFinite() || !f_.allFinite()) {
            return BoxQPIKStatus::NumericalFailure;
        }

        // 6. 盒约束：关节限位剩余行程与信赖域取交集；当前点在限位内时上下界必包含 0。
        for (int i = 0; i < JointCount; ++i) {
            lower_[i] = std::max(-limits[i] - q[i], -trust);
            upper_[i] = std::min(limits[i] - q[i], trust);
        }

        // 7. 求解 QP 并做独立后验校验：解必须有限且落在本步盒约束内。
        Vector delta = Vector::Zero();  // 本步关节增量 [rad]。
        int solver_code = 0;            // DAQP 原始退出码（诊断用）。
        const auto status = workspace_.solve(delta.data(), solver_code);
        if (status != detail::IkQpSolveStatus::Optimal) {
            return status == detail::IkQpSolveStatus::Infeasible ? BoxQPIKStatus::QpInfeasible
                                                                 : BoxQPIKStatus::QpFailure;
        }
        if (!delta.allFinite()) {
            return BoxQPIKStatus::QpFailure;
        }
        for (int i = 0; i < JointCount; ++i) {
            if (delta[i] < lower_[i] - bound_tolerance || delta[i] > upper_[i] + bound_tolerance) {
                return BoxQPIKStatus::QpFailure;
            }
        }

        // 8. 接受整步增量并刷新运动学与误差；先把增量夹回本步盒内，消除求解器容差带来的越界漂移，
        //    使「解恒在限位内」严格成立，无需像 DLS 求解器那样事后投影。
        for (int i = 0; i < JointCount; ++i) {
            q[i] += std::clamp(delta[i], lower_[i], upper_[i]);
        }
        kin = model.kinematics(q);
        error = detail::poseError(target_world, kin.T_world_tool);
    }

    q_result = q;
    const bool converged = error.head<3>().squaredNorm() < params_.pos_tol * params_.pos_tol &&
                           error.tail<3>().squaredNorm() < params_.rot_tol * params_.rot_tol;
    return converged ? BoxQPIKStatus::Converged : BoxQPIKStatus::MaxIterations;
}

}  // namespace arm_ctrl

#endif  // ARM_CTRL_DETAIL_BOX_QP_IK_IMPL_HPP
