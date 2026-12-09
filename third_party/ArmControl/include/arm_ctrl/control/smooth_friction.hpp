// 平滑库仑与黏性摩擦补偿；输入关节速度 [rad/s]，输出各轴前馈力矩 [N·m]。
// 与阻抗摩擦回调签名兼容，可独立使用；参数在配置阶段校验，逐拍计算使用定长向量。
#pragma once

#include "arm_ctrl/ctrl_types.hpp"
#include <cmath>
#include <stdexcept>

namespace arm_ctrl {

// 逐轴摩擦参数的只读快照；由调用方持有，上下文的生命周期须覆盖所有回调。
template <int N>
class SmoothFrictionFor {
public:
    // 功能：校验并保存参数。fc 为库仑幅值 [N·m]，fv 为黏性系数 [N·m·s/rad]，均非负；
    // width 为各关节过零平滑宽度 [rad/s]，须为正；fraction 为补偿比例 [0,1]。
    // 输出：可直接作为回调上下文的对象；非法参数抛出 std::invalid_argument。
    SmoothFrictionFor(const JointVecFor<N>& fc, const JointVecFor<N>& fv,
                      const JointVecFor<N>& width, double fraction)
        : fc_(fc), fv_(fv), width_(width), fraction_(fraction) {
        if (!fc.allFinite() || !fv.allFinite() || !width.allFinite() || !std::isfinite(fraction) ||
            (fc.array() < 0).any() || (fv.array() < 0).any() || (width.array() <= 0).any() ||
            fraction < 0 || fraction > 1) {
            throw std::invalid_argument("Invalid smooth friction parameters");
        }
    }

    // 功能：计算同运动方向的补偿。dq 为调用方选用的关节速度 [rad/s]，
    // user 指向本类型的有效对象；为空时补偿为零。各轴结果写入 tau [N·m]。
    static void evaluate(const JointVecFor<N>& dq, void* user, JointVecFor<N>& tau) {
        const auto* p = static_cast<const SmoothFrictionFor*>(user);
        if (!p || p->fraction_ == 0.0) {
            tau.setZero();
            return;
        }
        for (int j = 0; j < N; ++j) {
            tau[j] = p->fraction_ * (p->fc_[j] * std::tanh(dq[j] / p->width_[j]) + p->fv_[j] * dq[j]);
        }
    }

private:
    JointVecFor<N> fc_;     // 各关节库仑摩擦幅值 [N·m]，非负。
    JointVecFor<N> fv_;     // 各关节黏性摩擦系数 [N·m·s/rad]，非负。
    JointVecFor<N> width_;  // 各关节平滑宽度 [rad/s]，正值。
    double fraction_;       // 前馈补偿比例，无量纲，范围 [0,1]。
};

}  // namespace arm_ctrl
