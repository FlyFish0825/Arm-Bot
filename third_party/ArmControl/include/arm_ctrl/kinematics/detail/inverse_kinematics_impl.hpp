// 逆运动学模板实现细节：包含单步 DLS 增量求解、时间预算工具、核心迭代循环及单/多初值封装。
#ifndef ARM_CTRL_DETAIL_INVERSE_KINEMATICS_IMPL_HPP
#define ARM_CTRL_DETAIL_INVERSE_KINEMATICS_IMPL_HPP

#ifndef ARM_CTRL_INVERSE_KINEMATICS_HPP
#include "arm_ctrl/kinematics/inverse_kinematics.hpp"
#endif

#include <Eigen/Cholesky>
#include <Eigen/SVD>
#include <chrono>
#include <cmath>
#include <limits>

namespace arm_ctrl::detail {

// 功能：计算当前工具位姿相对目标工具位姿的六维误差旋量（前 3 维位置误差 [m]，后 3 维轴角旋转误差 [rad]）。
// 输入：target - 目标位姿；current - 当前位姿。
// 输出：世界系下的六维位姿误差向量。
TwistVec poseError(const Pose& target, const Pose& current);

// 功能：对六维误差旋量的旋转部分乘以 rotation_weight，使平移与旋转在最小二乘代价中量纲一致。
// 输入：error - 原始六维误差；rotation_weight - 旋转权重 [m/rad]。
// 输出：加权后的六维误差向量。
TwistVec weightedError(TwistVec error, double rotation_weight);

// 功能：判断六维位姿误差是否同时满足位置和姿态收敛容差。
// 输入：error - 当前六维位姿误差；params - IK 参数配置。
// 输出：同时小于 pos_tol 与 rot_tol 时返回 true，否则返回 false。
template <int JointCount>
bool withinTolerance(const TwistVec& error, const IKParamsFor<JointCount>& params) {
    return error.head<3>().squaredNorm() < params.pos_tol * params.pos_tol &&
           error.tail<3>().squaredNorm() < params.rot_tol * params.rot_tol;
}

// 功能：根据当前奇异值计算平滑递减的阻尼因子 λ（奇异值越接近零阻尼越大，超过阈值归零）。
// 输入：sigma - 奇异值；params - 含 sigma_threshold 与 lambda_max 的 IK 参数。
// 输出：非负阻尼系数 λ。
template <int JointCount>
double damping(double sigma, const IKParamsFor<JointCount>& params) {
    if (sigma >= params.sigma_threshold) {
        return 0.0;
    }
    const double ratio = sigma / params.sigma_threshold;
    return params.lambda_max * (1.0 - ratio * ratio);
}

// 功能：按指定 DLS 模式求解线性化逆运动学增量 Δq（无动态堆分配）。
// 输入：
//   J      - 已对旋转行加权的工具雅可比矩阵（6 x JointCount）；
//   error  - 已对旋转分量加权的任务空间误差或期望旋量（6 维）；
//   mode   - 阻尼策略（FixedDLS / AdaptiveDLS / SelectiveDLS）；
//   params - IK 参数配置。
// 输出：
//   delta  - 求解得到的关节增量（或关节速度）向量；
//   返回值 - 求解成功且结果全部有限返回 true，分解失败或出现非有限值返回 false。
template <int JointCount>
bool solveIncrement(const ToolJacobianFor<JointCount>& J, const TwistVec& error, IKMode mode,
                    const IKParamsFor<JointCount>& params, JointVecFor<JointCount>& delta) {
    if (mode == IKMode::FixedDLS) {
        // Δq = Jᵀ (J Jᵀ + λ²I)⁻¹ e。任务空间始终为六维，固定大小矩阵无堆分配。
        using TaskMatrix = Eigen::Matrix<double, kCartesianDof, kCartesianDof>;
        const TaskMatrix A = J * J.transpose() +
                             params.fixed_lambda * params.fixed_lambda * TaskMatrix::Identity();
        const Eigen::LDLT<TaskMatrix> ldlt(A);
        if (ldlt.info() != Eigen::Success) {
            return false;
        }
        delta = J.transpose() * ldlt.solve(error);
        return delta.allFinite();
    }

    // 自适应/选择性 DLS 需要对加权雅可比做完整 SVD，按奇异值计算阻尼增益。
    const Eigen::JacobiSVD<ToolJacobianFor<JointCount>> svd(J, Eigen::ComputeFullU | Eigen::ComputeFullV);
    if (svd.info() != Eigen::Success) {
        return false;
    }
    const auto& sigma = svd.singularValues();
    const double uniform_lambda = damping(sigma.minCoeff(), params);
    constexpr int kSingularValues = kCartesianDof < JointCount ? kCartesianDof : JointCount;
    Eigen::Matrix<double, kSingularValues, 1> gain;  // 各奇异值对应的伪逆阻尼增益 s / (s^2 + λ^2)。
    for (Eigen::Index i = 0; i < sigma.size(); ++i) {
        const double s = sigma[i];
        const double lambda = mode == IKMode::AdaptiveDLS ? uniform_lambda : damping(s, params);
        gain[i] = s / (s * s + lambda * lambda);
    }
    delta = svd.matrixV().template leftCols<kSingularValues>() * gain.asDiagonal() *
            svd.matrixU().template leftCols<kSingularValues>().transpose() * error;
    return delta.allFinite();
}

// IK 超时控制使用的单调时钟类型别名。
using IKClock = std::chrono::steady_clock;

// 功能：根据时间预算 [us] 计算绝对超时截止时间点。
// 输入：budget_us - 时间预算 [us]；<= 0 表示无时间限制。
// 输出：截止时间点（无限制或溢出现实范围时返回 time_point::max()）。
inline IKClock::time_point ikDeadline(double budget_us) {
    const auto no_deadline = IKClock::time_point::max();
    if (!(budget_us > 0.0)) {
        return no_deadline;
    }
    const auto start = IKClock::now();
    const auto budget = std::chrono::duration<double, std::micro>(budget_us);
    if (budget >= no_deadline - start) {
        return no_deadline;
    }
    return start + std::chrono::duration_cast<IKClock::duration>(budget);
}

// 功能：检查当前时刻是否已达到或超过设定的 IK 截止时间点。
// 输入：deadline - 由 ikDeadline 生成的截止时间点。
// 输出：启用了预算且已超时返回 true，否则返回 false。
inline bool ikDeadlineReached(IKClock::time_point deadline) {
    return deadline != IKClock::time_point::max() && IKClock::now() >= deadline;
}

// 功能：核心单初值 IK 迭代求解器（供单初值与多初值接口复用），支持全程限位投影与截止时间检查。
// 输入：
//   model        - 机械臂运动学模型；
//   target_world - 目标世界系工具位姿 [m]；
//   mode         - DLS 模式；
//   params       - IK 参数；
//   deadline     - 本次调用共享的超时截止时间点。
// 输出：
//   q_result     - 入口为初始迭代值，出口为收敛解或最后有效迭代值 [rad]；
//   返回值       - IKStatus（Converged / MaxIterations / LineSearchFailed / NumericalFailure / TimeBudgetExceeded）。
template <int JointCount>
IKStatus solveIK(const RobotModelFor<JointCount>& model, const Pose& target_world,
                 JointVecFor<JointCount>& q_result, IKMode mode,
                 const IKParamsFor<JointCount>& params, IKClock::time_point deadline) {
    // 1. 合法性与时间预算预检；若开启 enforce_limits，先将初值夹持到限位区间内。
    if (!q_result.allFinite() || !target_world.matrix().allFinite()) {
        return IKStatus::NumericalFailure;
    }
    if (ikDeadlineReached(deadline)) {
        return IKStatus::TimeBudgetExceeded;
    }
    const auto& limits = model.angleLimits();
    if (params.enforce_limits) {
        q_result = q_result.cwiseMax(-limits).cwiseMin(limits);
    }

    auto kin = model.kinematics(q_result);
    TwistVec error = detail::poseError(target_world, kin.T_world_tool);

    // 2. 主迭代循环：在最大迭代次数内逐步减小加权位姿误差平方范数。
    for (int iter = 0; iter < params.max_iter && !detail::withinTolerance(error, params); ++iter) {
        if (ikDeadlineReached(deadline)) {
            return IKStatus::TimeBudgetExceeded;
        }
        auto J = model.toolJacobian(kin);
        J.template bottomRows<3>() *= params.rot_weight;
        const TwistVec weighted_error = detail::weightedError(error, params.rot_weight);
        const double cost = weighted_error.squaredNorm();  // 当前代价值，线搜索需严格小于此值。

        JointVecFor<JointCount> delta;
        if (!detail::solveIncrement(J, weighted_error, mode, params, delta)) {
            return IKStatus::NumericalFailure;
        }
        // 按无穷范数限制单步最大关节位移，保证线性化近似有效。
        const double step = delta.cwiseAbs().maxCoeff();
        if (step > params.max_step) {
            delta *= params.max_step / step;
        }
        if (params.enforce_limits) {
            // 投影梯度：关节贴限位时去掉继续向外推的分量，保持可行下降方向。
            for (int i = 0; i < JointCount; ++i) {
                if ((q_result[i] >= limits[i] - 1e-9 && delta[i] > 0.0) ||
                    (q_result[i] <= -limits[i] + 1e-9 && delta[i] < 0.0)) {
                    delta[i] = 0.0;
                }
            }
            if (delta.cwiseAbs().maxCoeff() == 0.0) {
                return IKStatus::LineSearchFailed;  // 可行方向已耗尽（卡在限位上）。
            }
        }

        // 3. 回溯线搜索：步长按 0.5 衰减，找到使加权误差下降且满足限位的可接受试探步。
        bool accepted = false;
        double alpha = 1.0;
        for (int j = 0; j < params.max_backtrack; ++j) {
            if (ikDeadlineReached(deadline)) {
                return IKStatus::TimeBudgetExceeded;
            }
            JointVecFor<JointCount> trial = q_result + alpha * delta;
            if (params.enforce_limits) {
                trial = trial.cwiseMax(-limits).cwiseMin(limits);
            }
            const auto trial_kin = model.kinematics(trial);
            const TwistVec trial_error = detail::poseError(target_world, trial_kin.T_world_tool);
            if (detail::weightedError(trial_error, params.rot_weight).squaredNorm() < cost) {
                q_result = trial;
                kin = trial_kin;
                error = trial_error;
                accepted = true;
                break;
            }
            alpha *= 0.5;
        }
        if (!accepted) {
            return IKStatus::LineSearchFailed;
        }
    }

    return detail::withinTolerance(error, params) ? IKStatus::Converged : IKStatus::MaxIterations;
}

}  // namespace arm_ctrl::detail

namespace arm_ctrl {

// 功能：单初值 IK 公共接口实现（内部先在局部副本上求解，避免输入输出别名被超时破坏）。
// 输入/输出参数说明见 inverse_kinematics.hpp 声明。
template <int JointCount>
IKStatus inverseKinematics(const RobotModelFor<JointCount>& model, const Pose& target_world,
                           const typename RobotModelFor<JointCount>::Vector& q_init,
                           typename RobotModelFor<JointCount>::Vector& q_result,
                           IKMode mode, const IKParamsFor<JointCount>& params) {
    const auto deadline = detail::ikDeadline(params.time_budget_us);
    auto result = q_init;  // 局部工作副本，防止 q_init 与 q_result 别名时中途覆盖原值。
    const auto status = detail::solveIK(model, target_world, result, mode, params, deadline);
    if (status == IKStatus::TimeBudgetExceeded || detail::ikDeadlineReached(deadline)) {
        q_result = q_init;
        return IKStatus::TimeBudgetExceeded;
    }
    q_result = result;
    return status;
}

// 功能：多初值 IK 公共接口实现（暖启动 -> 恢复迭代 -> 随机种子池，全部尝试共享同一时间预算）。
// 输入/输出参数说明见 inverse_kinematics.hpp 声明。
template <int JointCount>
IKStatus inverseKinematicsMultiStart(const RobotModelFor<JointCount>& model, const Pose& target_world,
                                     const typename RobotModelFor<JointCount>::Vector& q_warm,
                                     const typename RobotModelFor<JointCount>::Vector& q_current,
                                     typename RobotModelFor<JointCount>::Vector& q_result,
                                     std::mt19937& rng, IKMode mode, const IKParamsFor<JointCount>& params) {
    using Vector = JointVecFor<JointCount>;
    const auto deadline = detail::ikDeadline(params.time_budget_us);
    const Vector& limits = model.angleLimits();

    // 内部候选尝试闭包：运行 solveIK，并在收敛时额外校验对称限位，防止无投影模式下越界。
    const auto solveCandidate = [&](const Vector& seed, Vector& result, const IKParamsFor<JointCount>& settings) {
        result = seed;
        const IKStatus status = detail::solveIK(model, target_world, result, mode, settings, deadline);
        if (status == IKStatus::Converged && !(result.array().abs() <= limits.array()).all()) {
            return IKStatus::JointLimitViolation;
        }
        return status;
    };

    Vector result;  // 局部最优/最新解缓存。
    // 统一收口闭包：若超时则把 q_result 还原为 q_warm，否则输出 result。
    const auto finish = [&](IKStatus status) {
        if (status == IKStatus::TimeBudgetExceeded || detail::ikDeadlineReached(deadline)) {
            q_result = q_warm;
            return IKStatus::TimeBudgetExceeded;
        }
        q_result = result;
        return status;
    };

    // 1. 优先尝试暖启动，若仅因达到 max_iter 未收敛则追加 warm_recover_iter 继续恢复。
    IKStatus status = solveCandidate(q_warm, result, params);
    if (status == IKStatus::MaxIterations) {
        auto recover = params;
        recover.max_iter = params.warm_recover_iter;
        status = solveCandidate(result, result, recover);
    }
    if (status == IKStatus::Converged || status == IKStatus::TimeBudgetExceeded) {
        return finish(status);
    }

    // 2. 暖启动未成功（未收敛或超限位）时，在限位内均匀采样 random_seeds 个初值，选与 q_current 加权最近的可行解。
    std::uniform_real_distribution<double> unit(-1.0, 1.0);
    double best_dist = std::numeric_limits<double>::infinity();
    for (int k = 0; k < params.random_seeds; ++k) {
        if (detail::ikDeadlineReached(deadline)) {
            return finish(IKStatus::TimeBudgetExceeded);
        }
        Vector seed;
        for (int i = 0; i < JointCount; ++i) {
            seed[i] = unit(rng) * limits[i];
        }
        Vector candidate;
        const auto candidate_status = solveCandidate(seed, candidate, params);
        if (candidate_status == IKStatus::TimeBudgetExceeded) {
            return finish(candidate_status);
        }
        if (candidate_status == IKStatus::Converged) {
            const double dist = (candidate - q_current).cwiseProduct(params.select_weight).squaredNorm();
            if (dist < best_dist) {
                best_dist = dist;
                result = candidate;
            }
        }
    }
    return finish(std::isfinite(best_dist) ? IKStatus::Converged : status);
}

}  // namespace arm_ctrl

#endif  // ARM_CTRL_DETAIL_INVERSE_KINEMATICS_IMPL_HPP
