#ifndef ARM_CTRL_DETAIL_INVERSE_KINEMATICS_IMPL_HPP
#define ARM_CTRL_DETAIL_INVERSE_KINEMATICS_IMPL_HPP

#ifndef ARM_CTRL_INVERSE_KINEMATICS_HPP
#include "arm_ctrl/inverse_kinematics.hpp"
#endif

#include <Eigen/Cholesky>
#include <Eigen/SVD>
#include <cmath>
#include <limits>

namespace arm_ctrl::detail {

TwistVec poseError(const Pose& target, const Pose& current);
TwistVec weightedError(TwistVec error, double rotation_weight);

template <int JointCount>
bool withinTolerance(const TwistVec& error, const IKParamsFor<JointCount>& params) {
    return error.head<3>().squaredNorm() < params.pos_tol * params.pos_tol &&
           error.tail<3>().squaredNorm() < params.rot_tol * params.rot_tol;
}

template <int JointCount>
double damping(double sigma, const IKParamsFor<JointCount>& params) {
    if (sigma >= params.sigma_threshold) {
        return 0.0;
    }
    const double ratio = sigma / params.sigma_threshold;
    return params.lambda_max * (1.0 - ratio * ratio);
}

template <int JointCount>
bool solveIncrement(const ToolJacobianFor<JointCount>& J, const TwistVec& error, IKMode mode,
                    const IKParamsFor<JointCount>& params, JointVecFor<JointCount>& delta) {
    if (mode == IKMode::FixedDLS) {
        // Δq = Jᵀ (J Jᵀ + λ²I)⁻¹ e。任务空间始终为六维。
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

    const Eigen::JacobiSVD<ToolJacobianFor<JointCount>> svd(J, Eigen::ComputeFullU | Eigen::ComputeFullV);
    if (svd.info() != Eigen::Success) {
        return false;
    }
    const auto& sigma = svd.singularValues();
    const double uniform_lambda = damping(sigma.minCoeff(), params);
    constexpr int kSingularValues = kCartesianDof < JointCount ? kCartesianDof : JointCount;
    Eigen::Matrix<double, kSingularValues, 1> gain;
    for (Eigen::Index i = 0; i < sigma.size(); ++i) {
        const double s = sigma[i];
        const double lambda = mode == IKMode::AdaptiveDLS ? uniform_lambda : damping(s, params);
        gain[i] = s / (s * s + lambda * lambda);
    }
    delta = svd.matrixV().template leftCols<kSingularValues>() * gain.asDiagonal() *
            svd.matrixU().template leftCols<kSingularValues>().transpose() * error;
    return delta.allFinite();
}

}  // namespace arm_ctrl::detail

namespace arm_ctrl {

template <int JointCount>
IKStatus inverseKinematics(const RobotModelFor<JointCount>& model, const Pose& target_world,
                           const typename RobotModelFor<JointCount>::Vector& q_init,
                           typename RobotModelFor<JointCount>::Vector& q_result,
                           IKMode mode, const IKParamsFor<JointCount>& params) {
    q_result = q_init;
    if (!q_result.allFinite() || !target_world.matrix().allFinite()) {
        return IKStatus::NumericalFailure;
    }

    auto kin = model.kinematics(q_result);
    TwistVec error = detail::poseError(target_world, kin.T_world_tool);
    for (int iter = 0; iter < params.max_iter && !detail::withinTolerance(error, params); ++iter) {
        auto J = model.toolJacobian(kin);
        J.template bottomRows<3>() *= params.rot_weight;
        const TwistVec weighted_error = detail::weightedError(error, params.rot_weight);
        const double cost = weighted_error.squaredNorm();

        JointVecFor<JointCount> delta;
        if (!detail::solveIncrement(J, weighted_error, mode, params, delta)) {
            return IKStatus::NumericalFailure;
        }
        const double step = delta.cwiseAbs().maxCoeff();
        if (step > params.max_step) {
            delta *= params.max_step / step;
        }

        bool accepted = false;
        double alpha = 1.0;
        for (int j = 0; j < params.max_backtrack; ++j) {
            const JointVecFor<JointCount> trial = q_result + alpha * delta;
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

template <int JointCount>
IKStatus inverseKinematicsMultiStart(const RobotModelFor<JointCount>& model, const Pose& target_world,
                                     const typename RobotModelFor<JointCount>::Vector& q_warm,
                                     const typename RobotModelFor<JointCount>::Vector& q_current,
                                     typename RobotModelFor<JointCount>::Vector& q_result,
                                     std::mt19937& rng, IKMode mode, const IKParamsFor<JointCount>& params) {
    using Vector = JointVecFor<JointCount>;
    const Vector& limits = model.angleLimits();
    const auto solveCandidate = [&](const Vector& seed, Vector& result, const IKParamsFor<JointCount>& settings) {
        const IKStatus status = inverseKinematics(model, target_world, seed, result, mode, settings);
        if (status == IKStatus::Converged && !(result.array().abs() <= limits.array()).all()) {
            return IKStatus::JointLimitViolation;
        }
        return status;
    };

    const Vector current = q_current;
    IKStatus status = solveCandidate(q_warm, q_result, params);
    if (status == IKStatus::MaxIterations) {
        auto recover = params;
        recover.max_iter = params.warm_recover_iter;
        status = solveCandidate(q_result, q_result, recover);
    }
    if (status == IKStatus::Converged) {
        return status;
    }

    std::uniform_real_distribution<double> unit(-1.0, 1.0);
    double best_dist = std::numeric_limits<double>::infinity();
    for (int k = 0; k < params.random_seeds; ++k) {
        Vector seed;
        for (int i = 0; i < JointCount; ++i) {
            seed[i] = unit(rng) * limits[i];
        }
        Vector candidate;
        if (solveCandidate(seed, candidate, params) == IKStatus::Converged) {
            const double dist = (candidate - current).cwiseProduct(params.select_weight).squaredNorm();
            if (dist < best_dist) {
                best_dist = dist;
                q_result = candidate;
            }
        }
    }
    return std::isfinite(best_dist) ? IKStatus::Converged : status;
}

}  // namespace arm_ctrl

#endif  // ARM_CTRL_DETAIL_INVERSE_KINEMATICS_IMPL_HPP
