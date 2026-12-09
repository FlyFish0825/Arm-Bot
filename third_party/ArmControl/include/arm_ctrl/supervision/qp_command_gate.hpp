// 上层 QP 命令门控；每拍根据求解结果产生新的运动参考、经约束验证的制动参考或保护请求。
// 只调度求解结果，不直接控制执行器。调用方负责送达命令以及独立的驱动保护。
#pragma once
#include "arm_ctrl/control/safety_velocity_qp.hpp"
#include <optional>

namespace arm_ctrl {
// 对驱动层的明确动作；保护请求不携带任何可重发的运动命令。
enum class MotionAction {
    Track,         // 允许正常参考，提交对应虚拟状态。
    Brake,         // 只发送制动规划器本拍给出的关节参考，冻结正常积分。
    Protect        // 撤销普通运动授权，触发独立保护。
};

// 单拍决策；正常及制动命令的 q/dq 属于相同周期。
template<int N>
struct MotionDecisionFor {
    MotionAction action = MotionAction::Protect; // 默认拒绝运动。
    std::optional<ArmStateFor<N>> reference;      // q [rad]、dq [rad/s]；保护时为空。
};

// 每个独立驱动组持有一个门控器；停止或故障锁存，后续正常解不能自行恢复运动。
template<int N>
class QPCommandGateFor {
public:
    // 功能：决定本拍指令。q 为与约束同拍的起始关节参考 [rad]，dt 为周期 [s]；
    // soft_accepted 为上层对本次软约束违背的明确接受决定。brake() 以当前反馈、实际制动能力
    // 和全部碰撞/硬约束生成本拍制动解；只有 Solved 可用。输出为全新决策，不保存上一拍运动命令。
    template<class Brake>
    MotionDecisionFor<N> dispatch(const VelocityQPResultFor<N>& normal, const JointVecFor<N>& q, double dt,
                                  bool soft_accepted, Brake&& brake) {
        if (!q.allFinite() || !std::isfinite(dt) || dt <= 0 ||
            normal.status == VelocityQPStatus::SolverFailure || normal.status == VelocityQPStatus::InvalidInput)
            state_ = MotionAction::Protect;
        if (state_ == MotionAction::Protect) return {};
        if (state_ == MotionAction::Track && (normal.status == VelocityQPStatus::Solved ||
            (normal.status == VelocityQPStatus::SoftConstraintViolated && soft_accepted)))
            return command(q, normal.dq, dt, MotionAction::Track);

        return continueBraking(q, dt, brake);
    }
    // 功能：正常控制被冻结时独立推进受控停止；参数同 dispatch，brake 每次须用本拍约束重算。
    // 输出：本拍制动参考，或无运动参考的保护请求；保护锁存优先。
    template<class Brake>
    MotionDecisionFor<N> continueBraking(const JointVecFor<N>& q, double dt, Brake&& brake) {
        if (state_ == MotionAction::Protect || !q.allFinite() || !std::isfinite(dt) || dt <= 0) {
            state_ = MotionAction::Protect;
            return {};
        }
        state_ = MotionAction::Brake;
        const auto stopping = brake();
        if (stopping.status == VelocityQPStatus::Solved) return command(q, stopping.dq, dt, MotionAction::Brake);
        state_ = MotionAction::Protect;
        return {};
    }
    // 功能：在外部确认停止/故障已解除、且已从实测值重建参考后显式重新使能。
    // 输入：cleared_and_reseeded 为上层确认，measured_dq [rad/s] 为新鲜测速，tolerance 为静止门限。
    // 输出：条件不满足时返回 false 并保持锁存。
    bool rearm(bool cleared_and_reseeded, const JointVecFor<N>& measured_dq, double tolerance) {
        if (!cleared_and_reseeded || !std::isfinite(tolerance) || tolerance < 0 ||
            !measured_dq.allFinite() || measured_dq.cwiseAbs().maxCoeff() > tolerance) return false;
        state_ = MotionAction::Track;
        return true;
    }
    // 功能：无输入，读取是否允许正常虚拟积分；Brake 和 Protect 都要求暂停。
    bool allowIntegration() const { return state_ == MotionAction::Track; }
private:
    // 功能：从同拍的起点 q、候选速度和 dt 生成一致的 q/dq；数值异常时锁存保护。
    MotionDecisionFor<N> command(const JointVecFor<N>& q, const JointVecFor<N>& dq, double dt, MotionAction action) {
        ArmStateFor<N> next;
        next.q = q + dt * dq;
        next.dq = dq;
        if (!next.q.allFinite() || !dq.allFinite()) {
            state_ = MotionAction::Protect;
            return {};
        }
        return {action, next};
    }
    MotionAction state_ = MotionAction::Track; // 当前授权状态；制动及保护须显式重新使能。
};
}  // namespace arm_ctrl
