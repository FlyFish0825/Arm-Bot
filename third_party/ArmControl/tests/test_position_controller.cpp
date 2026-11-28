#include "arm_ctrl/position_controller.hpp"
#include "test_support.hpp"

#include <cmath>

using namespace arm_ctrl;

int main() {
    constexpr double dt = 0.002;
    JointLimits limits;
    limits.position_min.setConstant(-2.0);
    limits.position_max.setConstant(2.0);
    limits.max_velocity.setConstant(1.0);
    limits.max_acceleration.setConstant(2.0);
    limits.max_jerk.setConstant(10.0);
    PositionController controller(dt, limits);
    [[maybe_unused]] const NoEigenMalloc guard;

    JointMotionState state;
    require(controller.update(state) == PositionStepStatus::NotReady, "uninitialized interpolation ran");
    require(controller.reset(state), "Ruckig reset failed");
    require(!controller.setTarget(JointVec::Constant(2.1)), "accepted a target outside position bounds");

    JointVec target;
    target << 0.7, -0.35, 0.1, 0.0, 0.25, -0.18;
    require(controller.setTarget(target), "Ruckig target registration failed");
    int updates = 0;
    PositionStepStatus status = PositionStepStatus::Working;
    for (; updates < 2000 && status == PositionStepStatus::Working; ++updates) {
        const JointMotionState last = state;
        status = controller.update(state);
        require(status == PositionStepStatus::Working || status == PositionStepStatus::Finished,
                "Ruckig failed during a valid move");
        require(state.q.allFinite() && state.dq.allFinite() && state.ddq.allFinite(), "non-finite motion");
        require((state.dq.cwiseAbs().array() <= limits.max_velocity.array() + 1e-9).all(),
                "velocity limit exceeded");
        require((state.ddq.cwiseAbs().array() <= limits.max_acceleration.array() + 1e-9).all(),
                "acceleration limit exceeded");
        const JointVec jerk = (state.ddq - last.ddq) / dt;
        require((jerk.cwiseAbs().array() <= limits.max_jerk.array() + 1e-7).all(),
                "jerk limit exceeded");
    }
    require(status == PositionStepStatus::Finished && updates > 1 && updates < 2000, "move did not finish");
    require(state.q.isApprox(target, 1e-9) && state.dq.isZero(1e-9) && state.ddq.isZero(1e-9),
            "finished trajectory did not stop at the target");

    // 当前正朝限位移动，有限减速度下不可避免越界。目标本身处于限位内。
    JointMotionState near_limit;
    near_limit.q[0] = 1.99;
    near_limit.dq[0] = 0.6;
    require(controller.reset(near_limit), "near-limit state rejected before checking the path");
    require(controller.setTarget(JointVec::Zero()), "fallback target invalid");
    const auto previous = state;
    require(controller.update(state) == PositionStepStatus::PositionLimit, "overshooting trajectory accepted");
    require(state.q.isApprox(previous.q) && state.dq.isApprox(previous.dq),
            "failed interpolation wrote a new reference");
    std::cout << "Ruckig point-to-point reached target in " << updates << " ticks\n";
}
