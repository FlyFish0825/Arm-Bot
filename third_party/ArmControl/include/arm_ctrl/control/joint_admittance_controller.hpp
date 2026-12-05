// 关节空间导纳：外力矩 [N·m] 经对角虚拟动力学积分为关节参考 [rad, rad/s]。
// 不依赖模型、IK 或求解器，所有状态在所属控制线程内独占。
#pragma once
#include "arm_ctrl/control/admittance_gains.hpp"
#include <algorithm>
#include <stdexcept>

namespace arm_ctrl {
// N 轴虚拟关节惯量、阻尼、刚度；可按轴在线更新。
template<int N>
struct JointAdmittanceGainsFor {
    JointVecFor<N> M = JointVecFor<N>::Ones(); // 虚拟惯量 [kg·m²]，正值。
    JointVecFor<N> D = JointVecFor<N>::Zero(); // 虚拟黏性阻尼 [N·m·s/rad]，非负。
    JointVecFor<N> K = JointVecFor<N>::Zero(); // 相对复位平衡点的刚度 [N·m/rad]，非负。
};

// 单臂 N 轴关节导纳；状态可按值复制以供上层先试算后提交。
template<int N>
class JointAdmittanceControllerFor {
public:
    // 功能：设置固定周期 [s]、增益和位置/速度硬界；非法时抛出 invalid_argument，成功后需 reset。
    JointAdmittanceControllerFor(double dt, const JointAdmittanceGainsFor<N>& gains, const JointLimitsFor<N>& limits)
        : dt_(dt), limits_(limits) {
        if (!limits.position_min.allFinite() || !limits.position_max.allFinite() || !limits.max_velocity.allFinite() ||
            (limits.position_min.array() >= limits.position_max.array()).any() || (limits.max_velocity.array() <= 0).any() ||
            !setGains(gains)) throw std::invalid_argument("Invalid joint admittance configuration");
    }
    // 功能：在线替换增益；输入为各关节 M/D/K。成功返回 true，非法时保留生效参数和状态。
    bool setGains(const JointAdmittanceGainsFor<N>& gains) {
        if (!validAdmittanceGains(gains.M, gains.D, gains.K, dt_)) return false;
        gains_ = gains;
        return true;
    }
    // 功能：用当前关节 q、dq 建立平衡位置和积分初速度。越界或非有限返回 false 并保留原状态。
    bool reset(const ArmStateFor<N>& current) {
        if (!current.q.allFinite() || !current.dq.allFinite() ||
            (current.q.array() < limits_.position_min.array()).any() || (current.q.array() > limits_.position_max.array()).any() ||
            (current.dq.cwiseAbs().array() > limits_.max_velocity.array()).any()) return false;
        equilibrium_ = current.q;
        state_ = current;
        ready_ = true;
        return true;
    }
    // 功能：从外力矩 tau [N·m] 推进一拍；暂停时保持位置并清除内部速度。
    // 输出：out 为本拍目标及实际平均速度；未复位、输入或计算异常时返回 false，整拍无写入。
    bool update(const JointVecFor<N>& tau, ArmStateFor<N>& out, bool paused = false) {
        if (!ready_ || !tau.allFinite()) return false;
        ArmStateFor<N> next = state_;
        next.dq.setZero();
        if (!paused) {
            next.dq = state_.dq + dt_ * (tau - gains_.D.cwiseProduct(state_.dq) -
                      gains_.K.cwiseProduct(state_.q - equilibrium_)).cwiseQuotient(gains_.M);
            if (!next.dq.allFinite()) return false;
            next.dq = next.dq.cwiseMax(-limits_.max_velocity).cwiseMin(limits_.max_velocity);
            next.q += dt_ * next.dq;
            if (!next.q.allFinite()) return false;
        }
        ArmStateFor<N> published = next;
        for (int j = 0; j < N; ++j) {
            const double q = std::clamp(next.q[j], limits_.position_min[j], limits_.position_max[j]);
            if (q != next.q[j]) published.dq[j] = (q - state_.q[j]) / dt_;
            published.q[j] = next.q[j] = q;
            if ((q == limits_.position_max[j] && next.dq[j] > 0) ||
                (q == limits_.position_min[j] && next.dq[j] < 0)) next.dq[j] = 0;
        }
        if (!published.dq.allFinite()) return false;
        state_ = next;
        out = published;
        return true;
    }
private:
    double dt_;                         // 固定周期 [s]，正值。
    JointLimitsFor<N> limits_;           // 关节位置和速度硬界 [rad, rad/s]。
    JointAdmittanceGainsFor<N> gains_;   // 当前生效增益，按关节顺序排列。
    JointVecFor<N> equilibrium_ = JointVecFor<N>::Zero(); // 复位平衡位置 [rad]。
    ArmStateFor<N> state_;              // 当前参考位置及下一拍积分初速度。
    bool ready_ = false;                // 成功复位后才允许积分。
};
}  // namespace arm_ctrl
