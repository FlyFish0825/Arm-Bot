// 关节力矩变化率限制器公共接口：
// 对最终下发的关节力矩做逐轴变化率限制 τ_k = τ_{k−1} + clip(τ_target − τ_{k−1}, ±rate·dt)，
// 用于抑制摩擦补偿换向、模式切换或参数调整引起的力矩阶跃。
// 设计约束：只做限变化率，不做幅值限幅（幅值限幅由阻抗控制器等上游模块负责）；
//           周期由调用方传入 update()；运行期零堆分配；一个实例只由一条控制线程使用。
// 单位：力矩 [N·m]，变化率 [N·m/s]。
#pragma once

#include "arm_ctrl/ctrl_types.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace arm_ctrl {

// 力矩变化率限制参数。
template <int JointCount>
struct TorqueRateLimitParamsFor {
    // 各轴最大力矩变化率 [N·m/s]；须 >= 0，0 表示该轴不限制。
    JointVecFor<JointCount> max_rate = JointVecFor<JointCount>::Zero();
};

// 关节力矩变化率限制器（按轴数模板化）。
template <int JointCount>
class TorqueRateLimiterFor {
    static_assert(JointCount > 0, "JointCount must be positive");

public:
    using Vector = JointVecFor<JointCount>;  // 关节力矩向量类型。

    // 功能：构造并校验参数。
    // 输入：params - 各轴最大力矩变化率。
    // 输出：未就绪的限制器（首拍 update 或 reset 后就绪）；参数非法时抛出 std::invalid_argument。
    explicit TorqueRateLimiterFor(const TorqueRateLimitParamsFor<JointCount>& params)
        : params_(params) {
        validate(params_);
    }

    // 功能：在线替换参数（校验规则同构造）。
    // 输入：params - 新参数。
    // 输出：无；非法时抛出 std::invalid_argument（原参数不变）。
    void setParams(const TorqueRateLimitParamsFor<JointCount>& params) {
        validate(params);
        params_ = params;
    }

    // 功能：把限制起点对齐到指定力矩（初始化、切模式或故障恢复时使用，跳过限变化率）。
    // 输入：tau - 当前实际下发的关节力矩 [N·m]。
    // 输出：输入有限返回 true 并置为就绪；含非有限值返回 false（状态不变）。
    bool reset(const Vector& tau) {
        if (!tau.allFinite()) {
            return false;
        }
        last_ = tau;
        ready_ = true;
        return true;
    }

    // 功能：推进一个控制周期，输出限变化率后的力矩。
    // 输入：
    //   tau_target - 本拍目标关节力矩 [N·m]；
    //   dt_s       - 本拍周期 [s]（须有限且 > 0）。
    // 输出：
    //   tau_out - 限变化率后的力矩 [N·m]；失败时保持原值。
    //   返回值  - 成功返回 true；目标含非有限值或周期非法返回 false（内部状态保持上一拍）。
    //             未就绪时首拍直接把目标作为输出并置为就绪。
    bool update(const Vector& tau_target, double dt_s, Vector& tau_out) {
        if (!tau_target.allFinite() || !std::isfinite(dt_s) || dt_s <= 0.0) {
            return false;
        }
        if (!ready_) {
            last_ = tau_target;
            ready_ = true;
            tau_out = tau_target;
            return true;
        }
        // 逐轴限变化率：rate 为 0 的轴不做限制，直接跟随目标。
        for (int i = 0; i < JointCount; ++i) {
            const double step = params_.max_rate[i] * dt_s;
            const double delta = tau_target[i] - last_[i];
            last_[i] += (step > 0.0) ? std::clamp(delta, -step, step) : delta;
        }
        tau_out = last_;
        return true;
    }

    // 功能：查询是否已就绪（reset 成功或已成功 update 过）。
    bool ready() const { return ready_; }

    // 功能：返回上一拍实际输出的力矩（只读）[N·m]。
    const Vector& last() const { return last_; }

    // 功能：返回当前参数（只读）。
    const TorqueRateLimitParamsFor<JointCount>& params() const { return params_; }

private:
    // 功能：参数合法性校验，非法时抛出 std::invalid_argument。
    // 输入：params - 待校验参数。
    // 输出：无。
    static void validate(const TorqueRateLimitParamsFor<JointCount>& params) {
        if (!params.max_rate.allFinite() || (params.max_rate.array() < 0.0).any()) {
            throw std::invalid_argument("Invalid torque rate limits");
        }
    }

    TorqueRateLimitParamsFor<JointCount> params_;  // 当前生效参数。
    Vector last_ = Vector::Zero();                 // 上一拍实际输出的力矩 [N·m]。
    bool ready_ = false;                           // 是否已就绪。
};

// 默认六轴力矩变化率限制器类型别名。
using TorqueRateLimiter = TorqueRateLimiterFor<kArmDof>;

}  // namespace arm_ctrl
