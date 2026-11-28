#ifndef ARM_CTRL_DETAIL_SAFETY_VELOCITY_QP_IMPL_HPP
#define ARM_CTRL_DETAIL_SAFETY_VELOCITY_QP_IMPL_HPP

#ifndef ARM_CTRL_SAFETY_VELOCITY_QP_HPP
#include "arm_ctrl/safety_velocity_qp.hpp"
#endif

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace arm_ctrl::detail {

template <typename Layout, int MaxContacts>
VelocityQPForLayout<Layout, MaxContacts>::VelocityQPForLayout(double dt_s, const Limits& limits)
    : dt_(dt_s), limits_(limits) {
    if (!std::isfinite(dt_) || dt_ <= 0.0) {
        throw std::invalid_argument("Invalid QP period");
    }
    const auto valid = [](const auto& arm) {
        return arm.position_min.allFinite() && arm.position_max.allFinite() &&
               arm.max_velocity.allFinite() &&
               (arm.position_min.array() < arm.position_max.array()).all() &&
               (arm.max_velocity.array() > 0.0).all();
    };
    const bool valid_limits = std::apply([&](const auto&... arm) { return (valid(arm) && ...); }, limits_);
    if (!valid_limits) {
        throw std::invalid_argument("Invalid QP joint limits");
    }

    lower_.fill(-DaqpWorkspace::infinity());
    upper_.fill(DaqpWorkspace::infinity());
    A_.setZero();
    if constexpr (MaxContacts > 0) {
        // 空闲槽为无穷边界。先按全部软约束分配工作区。
        A_.col(0).setOnes();
        std::fill(sense_.begin() + kVariables, sense_.end(), DaqpWorkspace::softMask());
    }
    workspace_.initialize({kVariables, MaxContacts, H_.data(), f_.data(), A_.data(),
                           lower_.data(), upper_.data(), sense_.data()});
}

template <typename Layout, int MaxContacts>
template <std::size_t Arm>
bool VelocityQPForLayout<Layout, MaxContacts>::prepareArm(const Input& input, Result& result) {
    constexpr double regularization = 1e-4;
    constexpr int joints = jointCount<Arm>();
    constexpr int offset = jointOffset<Arm>();
    const auto& task = std::get<Arm>(input.arms);
    const auto& limits = std::get<Arm>(limits_);
    if (!task.q.allFinite() || !task.J.allFinite() || !task.desired_twist.allFinite() ||
        (task.locked && !task.known_dq.allFinite())) {
        return false;
    }

    // 填入当前臂的 JᵀJ + εI 和 -Jᵀ·twist。
    auto H_arm = H_.template block<joints, joints>(offset, offset);
    H_arm.noalias() = task.J.transpose() * task.J;
    H_arm.diagonal().array() += regularization;
    f_.template segment<joints>(offset).noalias() = -task.J.transpose() * task.desired_twist;
    for (int j = 0; j < joints; ++j) {
        const double lo = std::max(-limits.max_velocity[j], (limits.position_min[j] - task.q[j]) / dt_);
        const double hi = std::min(limits.max_velocity[j], (limits.position_max[j] - task.q[j]) / dt_);
        if (lo > hi || (task.locked && (task.known_dq[j] < lo || task.known_dq[j] > hi))) {
            result.status = VelocityQPStatus::Infeasible;
            return false;
        }
        lower_[offset + j] = task.locked ? task.known_dq[j] : lo;
        upper_[offset + j] = task.locked ? task.known_dq[j] : hi;
    }
    return true;
}

template <typename Layout, int MaxContacts>
auto VelocityQPForLayout<Layout, MaxContacts>::solve(const Input& input) -> Result {
    constexpr double tolerance = 2e-6;
    Result result;
    if (input.contact_count > input.contacts.size() ||
        !prepareArms(input, result, std::make_index_sequence<Layout::kArms>{}) ||
        !H_.allFinite() || !f_.allFinite()) {
        return result;
    }

    double constant_soft_violation = 0.0;
    if constexpr (MaxContacts > 0) {
        const double infinity = DaqpWorkspace::infinity();
        const int soft_mask = DaqpWorkspace::softMask();
        for (int i = 0; i < MaxContacts; ++i) {
            const int index = kVariables + i;
            sense_[index] = 0;
            lower_[index] = -infinity;
            A_.row(i).setZero();
            A_(i, 0) = 1.0;
            if (static_cast<std::size_t>(i) >= input.contact_count) {
                continue;
            }
            const auto& contact = input.contacts[i];
            if (!contact.row.allFinite() || !std::isfinite(contact.lower_bound) ||
                std::abs(contact.lower_bound) >= infinity) {
                return result;
            }
            if (contact.row.isZero(0.0)) {
                if (!contact.soft && contact.lower_bound > 0.0) {
                    result.status = VelocityQPStatus::Infeasible;
                    return result;
                }
                if (contact.soft) {
                    constant_soft_violation = std::max(constant_soft_violation, contact.lower_bound);
                }
                continue;
            }
            A_.row(i) = contact.row.transpose();
            lower_[index] = contact.lower_bound;
            sense_[index] = contact.soft ? soft_mask : 0;
        }
    }

    JointVecFor<kVariables> candidate = JointVecFor<kVariables>::Zero();
    result.status = workspace_.solve(candidate.data(), result.solver_code);
    if (result.status != VelocityQPStatus::Solved) {
        return result;
    }

    result.status = VelocityQPStatus::SolverFailure;
    if (!candidate.allFinite()) {
        return result;
    }
    for (int i = 0; i < kVariables; ++i) {
        if (candidate[i] < lower_[i] - tolerance || candidate[i] > upper_[i] + tolerance) {
            return result;
        }
    }
    result.max_soft_violation = constant_soft_violation;
    for (std::size_t i = 0; i < input.contact_count; ++i) {
        const auto& c = input.contacts[i];
        const double residual = c.lower_bound - c.row.dot(candidate);
        if (!c.soft && residual > tolerance) {
            return result;
        }
        if (c.soft) {
            result.max_soft_violation = std::max(result.max_soft_violation, residual);
        }
    }
    result.dq = candidate;
    result.status = result.max_soft_violation > tolerance ?
        VelocityQPStatus::SoftConstraintViolated : VelocityQPStatus::Solved;
    return result;
}

}  // namespace arm_ctrl::detail

#endif  // ARM_CTRL_DETAIL_SAFETY_VELOCITY_QP_IMPL_HPP
