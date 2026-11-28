#pragma once

#include "arm_ctrl/ctrl_types.hpp"

#include <memory>

namespace arm_ctrl {

template <int JointCount>
struct JointMotionStateFor {
    JointVecFor<JointCount> q = JointVecFor<JointCount>::Zero();    // [rad]
    JointVecFor<JointCount> dq = JointVecFor<JointCount>::Zero();   // [rad/s]
    JointVecFor<JointCount> ddq = JointVecFor<JointCount>::Zero();  // [rad/s²]
};

using JointMotionState = JointMotionStateFor<kArmDof>;

enum class PositionStepStatus { Working, Finished, NotReady, PositionLimit, SolverFailure };

namespace detail {

class PositionBackend {
public:
    PositionBackend(double dt_s, Eigen::Ref<const Eigen::VectorXd> q_min,
                    Eigen::Ref<const Eigen::VectorXd> q_max, Eigen::Ref<const Eigen::VectorXd> max_velocity,
                    Eigen::Ref<const Eigen::VectorXd> max_acceleration, Eigen::Ref<const Eigen::VectorXd> max_jerk);
    ~PositionBackend();

    bool reset(Eigen::Ref<const Eigen::VectorXd> q, Eigen::Ref<const Eigen::VectorXd> dq,
               Eigen::Ref<const Eigen::VectorXd> ddq);
    bool setTarget(Eigen::Ref<const Eigen::VectorXd> q_target);
    PositionStepStatus update(Eigen::Ref<Eigen::VectorXd> q, Eigen::Ref<Eigen::VectorXd> dq,
                              Eigen::Ref<Eigen::VectorXd> ddq);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace detail

template <int JointCount>
class PositionControllerFor {
    static_assert(JointCount > 0, "JointCount must be positive");

public:
    using State = JointMotionStateFor<JointCount>;
    using Limits = JointLimitsFor<JointCount>;

    PositionControllerFor(double dt_s, const Limits& limits)
        : backend_(dt_s, limits.position_min, limits.position_max, limits.max_velocity,
                   limits.max_acceleration, limits.max_jerk) {}

    // 从实测或估计的 q/dq/ddq 重建插补初态。
    bool reset(const State& current) { return backend_.reset(current.q, current.dq, current.ddq); }

    // 目标速度和加速度为零。
    bool setTarget(const JointVecFor<JointCount>& q_target) { return backend_.setTarget(q_target); }

    // 成功时填入下一拍关节位置、速度、加速度。
    PositionStepStatus update(State& output) { return backend_.update(output.q, output.dq, output.ddq); }

private:
    detail::PositionBackend backend_;
};

using PositionController = PositionControllerFor<kArmDof>;

}  // namespace arm_ctrl
