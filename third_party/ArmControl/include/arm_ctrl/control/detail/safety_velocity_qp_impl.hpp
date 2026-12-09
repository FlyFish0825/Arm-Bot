// 多臂安全速度 QP 模板实现：完成边界校验、块矩阵组装、空闲约束槽复位及求解结果后验核对。
#ifndef ARM_CTRL_DETAIL_SAFETY_VELOCITY_QP_IMPL_HPP
#define ARM_CTRL_DETAIL_SAFETY_VELOCITY_QP_IMPL_HPP

#ifndef ARM_CTRL_SAFETY_VELOCITY_QP_HPP
#include "arm_ctrl/control/safety_velocity_qp.hpp"
#endif

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace arm_ctrl::detail {

// 功能：校验控制周期与各臂限位，按全软约束容量初始化 DAQP 工作区缓冲区。
// 输入/输出参数语义见 safety_velocity_qp.hpp 声明。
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

    // 默认将全部边界设为 [-inf, +inf]，确保尚未使用的附加约束槽不会报错。
    lower_.fill(-DaqpWorkspace::infinity());
    upper_.fill(DaqpWorkspace::infinity());
    A_.setZero();
    if constexpr (MaxContacts > 0) {
        // 空闲槽位使用首列非零（满足 DAQP 满秩/非零行要求）但无穷边界的软约束占位，以便预分配全部松弛变量工作区。
        A_.col(0).setOnes();
        std::fill(sense_.begin() + kVariables, sense_.end(), DaqpWorkspace::softMask());
    }
    workspace_.initialize({kVariables, MaxContacts, H_.data(), f_.data(), A_.data(),
                           lower_.data(), upper_.data(), sense_.data()});
}

// 功能：为第 Arm 条臂生成二次目标分块（J^T J + εI, -J^T * twist）及结合位置限位的速度安全上下界。
// 输入：input - 本拍任务输入；result - 不可行时记录 Infeasible 状态。
// 输出：合法且可行返回 true，否则返回 false。
template <typename Layout, int MaxContacts>
template <std::size_t Arm>
bool VelocityQPForLayout<Layout, MaxContacts>::prepareArm(const Input& input, Result& result, bool braking) {
    constexpr double regularization = 1e-4;  // 阻尼正则项 ε，防止奇异构型下 Hessian 奇异。
    constexpr int joints = jointCount<Arm>();
    constexpr int offset = jointOffset<Arm>();
    const auto& task = std::get<Arm>(input.arms);
    const auto& limits = std::get<Arm>(limits_);
    if (!task.q.allFinite() || (braking && !task.motion_bounds) ||
        (!braking && (!task.J.allFinite() || !task.desired_twist.allFinite())) ||
        (task.locked && !task.known_dq.allFinite())) {
        return false;
    }

    // 1. 填入当前臂对应的 Hessian 对角块 JᵀJ + εI 与一次梯度项 -Jᵀ·twist。
    auto H_arm = H_.template block<joints, joints>(offset, offset);
    if (braking) {
        H_arm.setIdentity();
        f_.template segment<joints>(offset).setZero();
    } else {
        H_arm.noalias() = task.J.transpose() * task.J;
        H_arm.diagonal().array() += regularization;
        f_.template segment<joints>(offset).noalias() = -task.J.transpose() * task.desired_twist;
    }

    // 2. 将关节位置上下限 [q_min, q_max] 折算为单步速度边界，与 max_velocity 取交集。
    for (int j = 0; j < joints; ++j) {
        double lo = std::max(-limits.max_velocity[j], (limits.position_min[j] - task.q[j]) / dt_);
        double hi = std::min(limits.max_velocity[j], (limits.position_max[j] - task.q[j]) / dt_);
        if (task.motion_bounds) {
            const auto& b = *task.motion_bounds;
            if (!tightenMotionBounds(task.q[j], limits.position_min[j], limits.position_max[j],
                    limits.max_acceleration[j], b.previous_dq[j], b.margin[j], b.brake_fraction, dt_, lo, hi)) {
                return false;
            }
            if (braking) {
                const double prev = b.previous_dq[j];
                const double change = limits.max_acceleration[j] * b.brake_fraction * dt_;
                lo = std::max({lo, prev - change, std::min(0.0, prev)});
                hi = std::min({hi, prev + change, std::max(0.0, prev)});
            }
        }
        if (lo > hi || (task.locked && (task.known_dq[j] < lo || task.known_dq[j] > hi))) {
            result.status = VelocityQPStatus::Infeasible;
            return false;
        }
        // 锁定臂通过令上下界同时等于 known_dq，保持其在接触/碰撞耦合约束中的真实贡献但不优化。
        lower_[offset + j] = task.locked ? task.known_dq[j] : lo;
        upper_[offset + j] = task.locked ? task.known_dq[j] : hi;
    }
    return true;
}

// 功能：组装全部机械臂任务、接触/避障不等式约束，调用 DAQP 求解并对解进行独立容差核对。
// 输入/输出参数说明见 safety_velocity_qp.hpp 声明。
template <typename Layout, int MaxContacts>
auto VelocityQPForLayout<Layout, MaxContacts>::solveImpl(const Input& input, bool braking) -> Result {
    constexpr double tolerance = 2e-6;  // 解向量硬/软约束后验校验容差。
    Result result;
    // 1. 校验附加约束数量并准备各臂目标矩阵与变量边界。
    if (input.contact_count > input.contacts.size() ||
        !prepareArms(input, result, braking, std::make_index_sequence<Layout::kArms>{}) ||
        !H_.allFinite() || !f_.allFinite()) {
        return result;
    }

    // 2. 填充一般线性不等式约束 row · dq >= lower_bound，空闲或零行槽位做专门处理。
    double constant_soft_violation = 0.0;  // 仅含常数的全零行软约束违背下界。
    if constexpr (MaxContacts > 0) {
        const double infinity = DaqpWorkspace::infinity();
        const int soft_mask = DaqpWorkspace::softMask();
        for (int i = 0; i < MaxContacts; ++i) {
            const int index = kVariables + i;
            sense_[index] = 0;
            lower_[index] = -infinity;
            A_.row(i).setZero();
            A_(i, 0) = 1.0;  // 占位非零元配合 lower=-inf 使用，避免 DAQP 处理零行出错。
            if (static_cast<std::size_t>(i) >= input.contact_count) {
                continue;
            }
            const auto& contact = input.contacts[i];
            if (!contact.row.allFinite() || !std::isfinite(contact.lower_bound) ||
                std::abs(contact.lower_bound) >= infinity) {
                return result;
            }
            // 特殊情况：若约束行全零（0 · dq >= lower_bound），直接判定硬可行性或累加软约束残差。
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

    // 3. 执行 DAQP 求解，把底层状态映射为本模块的 VelocityQPStatus；未求得最优解则直接透传失败状态。
    JointVecFor<kVariables> candidate = JointVecFor<kVariables>::Zero();
    const auto solver_status = workspace_.solve(candidate.data(), result.solver_code);
    if (solver_status != DaqpSolveStatus::Optimal) {
        result.status = solver_status == DaqpSolveStatus::Infeasible ? VelocityQPStatus::Infeasible
                                                                     : VelocityQPStatus::SolverFailure;
        return result;
    }

    // 4. 独立后验校验：检查有限性、变量上下界及硬/软线性不等式违背量。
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
