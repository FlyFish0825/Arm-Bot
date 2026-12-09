// 通用定长参数渐变；各分量单位由参数组定义，变化率以对应单位每秒表示。
// 目标与生效值分离，所有候选值经调用方的纯校验函数检查后提交。
#pragma once
#include "arm_ctrl/ctrl_types.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace arm_ctrl {
// N 个参数同步沿直线变化；Validator 按值存储，不应分配内存或抛异常。每个控制线程独占实例。
template<int N, class Validator>
class ParameterRampFor {
public:
    // 功能：指定初值、各分量最大变化率（正数）和整组参数校验器；非法初值或速率抛出 invalid_argument。
    ParameterRampFor(const JointVecFor<N>& initial, const JointVecFor<N>& rate, Validator validate)
        : applied_(initial), requested_(initial), rate_(rate), validate_(validate) {
        if (!initial.allFinite() || !validate_(initial) || !rate.allFinite() || (rate.array() <= 0).any())
            throw std::invalid_argument("Invalid parameter ramp");
    }
    // 功能：接收在线目标；合法时更新 requested，失败时保留上个目标及生效值。
    bool request(const JointVecFor<N>& target) {
        if (!target.allFinite() || !validate_(target)) return false;
        requested_ = target;
        return true;
    }
    // 功能：按正周期 dt [s] 推进一步；共同步长遵守每个分量限速。中间配置非法时返回 false，生效值不变。
    bool step(double dt) {
        if (!std::isfinite(dt) || dt <= 0) return false;
        const JointVecFor<N> delta = requested_ - applied_;
        if (!delta.allFinite()) return false;
        double fraction = 1.0; // 本拍可完成的整段比例 [0,1]。
        for (int j = 0; j < N; ++j) {
            if (delta[j] != 0) fraction = std::min(fraction, (rate_[j] * dt) / std::abs(delta[j]));
        }
        JointVecFor<N> candidate = requested_;
        if (fraction < 1.0) candidate = applied_ + fraction * delta;
        if (!candidate.allFinite() || !validate_(candidate)) return false;
        applied_ = candidate;
        return true;
    }
    // 功能：返回本拍已验证的生效值；无输入，生命周期同实例。
    const JointVecFor<N>& applied() const { return applied_; }
    // 功能：返回最近一次被接受的目标值；无输入，生命周期同实例。
    const JointVecFor<N>& requested() const { return requested_; }
private:
    JointVecFor<N> applied_;    // 当前生效参数，单位由上层定义。
    JointVecFor<N> requested_;  // 等待渐变到达的目标，同 applied 的分量单位。
    JointVecFor<N> rate_;       // 各分量最大变化率 [对应单位/s]。
    Validator validate_;       // 调用方提供的配置校验器，逐拍使用。
};
}  // namespace arm_ctrl
