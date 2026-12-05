// PositionController（Ruckig 插补器）单元测试：校验未初始化保护、限幅运动、平稳到达及超程拦截。
#include "arm_ctrl/control/position_controller.hpp"
#include "test_support.hpp"

#include <cmath>

using namespace arm_ctrl;

// 功能：运行点对点轨迹插补及临近限位过冲拒绝测试。
// 输入：无。
// 输出：全部断言通过返回 0，失败则终止。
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

    // 1. 校验未调用 reset 前拒绝运行，且拒绝越界目标。
    JointMotionState state;
    require(controller.update(state) == PositionStepStatus::NotReady, "uninitialized interpolation ran");
    require(controller.reset(state), "Ruckig reset failed");
    require(!controller.setTarget(JointVec::Constant(2.1)), "accepted a target outside position bounds");

    // 2. 校验完整点到点轨迹在每拍均满足速度/加速度/jerk 约束，并最终平稳停在目标点。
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

    // 3. 当前正朝限位移动，有限减速度下不可避免越界（尽管目标本身在限位内），须触发 PositionLimit 且不覆写参考。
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
    return 0;
}
