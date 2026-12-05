// 上层控制模式交接；五种控制模式由应用适配到同一关节力矩端口 [N·m]。
// 混合起点取驱动实际接收的上一拍命令，过渡中暂停新控制器的虚拟积分。
#pragma once
#include "arm_ctrl/ctrl_types.hpp"
#include <algorithm>
#include <cmath>

namespace arm_ctrl {
// 功能：将关节参考映射到统一的关节力矩交接端口，供位置、导纳及关节阻抗适配器使用。
// 输入：reference/measured 的 q、dq 为 [rad,rad/s]，kp、kd 为非负关节增益，ff 为前馈 [N·m]。
// 输出：成功写入各关节总力矩 tau [N·m]，输入或合成结果非法时返回 false，保持输出。
template<int N>
bool jointServoTorque(const ArmStateFor<N>& reference, const ArmStateFor<N>& measured,
                      const JointVecFor<N>& kp, const JointVecFor<N>& kd,
                      const JointVecFor<N>& ff, JointVecFor<N>& tau) {
    if (!kp.allFinite() || !kd.allFinite() || (kp.array() < 0).any() || (kd.array() < 0).any()) return false;
    const JointVecFor<N> candidate = kp.cwiseProduct(reference.q - measured.q) +
                                    kd.cwiseProduct(reference.dq - measured.dq) + ff;
    if (!candidate.allFinite()) return false;
    tau = candidate;
    return true;
}

// 应用适配器的控制模式标识，输入输出始终以同一关节正方向表达。
enum class ComplianceMode {
    Position,             // 位置伺服，经上层适配产生关节力矩。
    JointAdmittance,      // 关节导纳，生成关节参考后经伺服输出。
    CartesianAdmittance,  // 笛卡尔导纳，使用已接受的可行关节参考。
    JointImpedance,       // 关节空间阻抗。
    CartesianImpedance    // 工具空间阻抗。
};

// 上层力矩交接状态机；调用方拥有各模式适配器和驱动接口，单线程使用。
template<int N>
class ModeTransitionFor {
public:
    // 功能：设置当前已生效模式；无驱动写入，初态无需过渡。
    explicit ModeTransitionFor(ComplianceMode initial) : target_(initial) {}

    // 功能：开始或重定向一次交接。measured 为同步实测 q/dq，last_sent 为驱动接受的总力矩 [N·m]，
    // seconds 为正过渡时长 [s]；seed(mode,measured) 从实测值重建目标控制器参考，成功返回 true。
    // 输出：失败时保留本状态机；seed 应采用试算后提交，不能在失败时部分更新其控制器。
    template<class Seed>
    bool begin(ComplianceMode mode, const ArmStateFor<N>& measured, const JointVecFor<N>& last_sent,
               double seconds, Seed&& seed) {
        if (!measured.q.allFinite() || !measured.dq.allFinite() || !last_sent.allFinite() ||
            !std::isfinite(seconds) || seconds <= 0 || !seed(mode, measured)) return false;
        target_ = mode;
        start_nm_ = last_sent;
        duration_ = seconds;
        elapsed_ = 0;
        blending_ = true;
        return true;
    }

    // 功能：生成一拍总力矩。dt 为周期 [s]；evaluate(mode,allow_integration,tau) 根据当前反馈计算
    // 新模式候选总力矩，过渡期间 allow_integration=false。输出 out 仅在成功时写入。
    // 对下游可能拒绝的命令，上层应对本对象和控制器副本试算，驱动接受后再一起提交。
    template<class Evaluate>
    bool step(double dt, Evaluate&& evaluate, JointVecFor<N>& out) {
        if (!std::isfinite(dt) || dt <= 0) return false;
        JointVecFor<N> torque;
        if (!evaluate(target_, !blending_, torque) || !torque.allFinite()) return false;
        if (blending_) {
            const double t = elapsed_ / duration_;      // 已完成的时长比例 [0,1]。
            const double w = t * t * (3.0 - 2.0 * t); // 两端一阶导为零的平滑权重。
            torque = (1.0 - w) * start_nm_ + w * torque;
            if (!torque.allFinite()) return false;
            if (elapsed_ >= duration_) blending_ = false;
            else elapsed_ = std::min(duration_, elapsed_ + dt);
        }
        out = torque;
        return true;
    }
    // 功能：查询目标参考是否仍须暂停积分；无输入，返回当前交接状态。
    bool blending() const { return blending_; }
private:
    ComplianceMode target_;    // 当前或正在进入的模式。
    JointVecFor<N> start_nm_ = JointVecFor<N>::Zero(); // 开始交接时实际发送的各轴总力矩 [N·m]。
    double duration_ = 0;      // 本次交接时长 [s]。
    double elapsed_ = 0;       // 本次已提交的交接时间 [s]。
    bool blending_ = false;    // true 表示目前处于模式交接。
};
}  // namespace arm_ctrl
