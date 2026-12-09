// 控制参数在线斜坡公共接口：
// 用 requested/applied 双值把"上层请求的参数"与"控制器当前实际使用的参数"分开，
// 每个控制周期按最大变化率推进 applied，避免刚度/阻尼/目标力等参数突变给系统注入冲击。
// 设计约束：无内部定时器，周期由调用方传入 update()；运行期零堆分配；一个实例只由一条控制线程使用。
// 单位：参数单位由调用方决定（刚度 [N/m]、阻尼 [N·s/m] 等），变化率单位为"参数单位/秒"。
#pragma once

#include "arm_ctrl/ctrl_types.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace arm_ctrl {

// 标量参数斜坡配置。
struct ParameterRampParams {
    double initial = 0.0;     // 初始 applied 值（构造时同时作为 requested）。
    bool use_bounds = false;  // 是否对请求值做 [min_value, max_value] 范围限制。
    double min_value = 0.0;   // 允许下限（仅 use_bounds 为 true 时生效）。
    double max_value = 0.0;   // 允许上限（仅 use_bounds 为 true 时生效）。
    double max_rate = 1.0;    // 最大变化率 [单位/s]；须 > 0。
};

// 标量参数斜坡：requested 立即生效，applied 按 max_rate 逐拍逼近。
class ParameterRamp {
public:
    // 功能：构造并校验参数，把 applied 与 requested 同时初始化为 params.initial。
    // 输入：params - 初始值、范围限制与最大变化率。
    // 输出：可用的斜坡对象；参数非法时抛出 std::invalid_argument。
    explicit ParameterRamp(const ParameterRampParams& params) : params_(params) {
        validate(params_);
        applied_ = clampToBounds(params_.initial);
        requested_ = applied_;
    }

    // 功能：登记上层请求的新参数值（不改变 applied）。
    // 输入：value - 请求值；含非有限值时拒绝。
    // 输出：登记成功返回 true；非有限值返回 false（requested 与 applied 均不变）。
    //       启用范围限制时请求值被夹持到 [min_value, max_value]。
    bool setRequested(double value) {
        if (!std::isfinite(value)) {
            return false;
        }
        requested_ = clampToBounds(value);
        return true;
    }

    // 功能：推进一个控制周期，按最大变化率把 applied 向 requested 靠拢。
    // 输入：dt_s - 本拍周期 [s]；非有限或 <= 0 时不推进。
    // 输出：推进后的 applied 值（返回当前实际使用值）。
    double update(double dt_s) {
        if (std::isfinite(dt_s) && dt_s > 0.0) {
            const double step = params_.max_rate * dt_s;
            const double delta = requested_ - applied_;
            applied_ += std::clamp(delta, -step, step);
        }
        return applied_;
    }

    // 功能：把 applied 与 requested 同时对齐到指定值（切模式、故障恢复时使用，跳过斜坡）。
    // 输入：value - 目标值；含非有限值时拒绝。
    // 输出：成功返回 true；非有限值返回 false（状态不变）。
    bool snap(double value) {
        if (!std::isfinite(value)) {
            return false;
        }
        applied_ = clampToBounds(value);
        requested_ = applied_;
        return true;
    }

    // 功能：返回上层最近一次登记的请求值。
    double requested() const { return requested_; }

    // 功能：返回控制器当前实际使用的参数值。
    double applied() const { return applied_; }

    // 功能：判断 applied 是否已到达 requested（差值不超过 tolerance）。
    // 输入：tolerance - 判定容差（参数单位）；默认 1e-12。
    // 输出：已到达返回 true。
    bool atTarget(double tolerance = 1e-12) const {
        return std::abs(requested_ - applied_) <= tolerance;
    }

    // 功能：返回当前配置（只读）。
    const ParameterRampParams& params() const { return params_; }

private:
    // 功能：配置合法性校验，非法时抛出 std::invalid_argument。
    // 输入：params - 待校验配置。
    // 输出：无。
    static void validate(const ParameterRampParams& params) {
        if (!std::isfinite(params.initial) || !std::isfinite(params.max_rate) ||
            params.max_rate <= 0.0) {
            throw std::invalid_argument("Invalid parameter ramp initial value or rate");
        }
        if (params.use_bounds &&
            (!std::isfinite(params.min_value) || !std::isfinite(params.max_value) ||
             params.min_value >= params.max_value)) {
            throw std::invalid_argument("Invalid parameter ramp bounds");
        }
    }

    // 功能：按配置把数值夹持到允许范围（未启用范围限制时原样返回）。
    // 输入：value - 待夹持数值。
    // 输出：夹持后的数值。
    double clampToBounds(double value) const {
        if (!params_.use_bounds) {
            return value;
        }
        return std::clamp(value, params_.min_value, params_.max_value);
    }

    ParameterRampParams params_;  // 当前生效配置。
    double requested_ = 0.0;      // 上层请求值。
    double applied_ = 0.0;        // 控制器实际使用值。
};

// 向量参数斜坡配置（按维度 Dim 实例化，各分量独立限变化率）。
template <int Dim>
struct ParameterRampParamsFor {
    Eigen::Matrix<double, Dim, 1> initial =         // 初始 applied 值。
        Eigen::Matrix<double, Dim, 1>::Zero();
    bool use_bounds = false;                        // 是否对请求值做逐分量范围限制。
    Eigen::Matrix<double, Dim, 1> min_value =       // 各分量允许下限。
        Eigen::Matrix<double, Dim, 1>::Zero();
    Eigen::Matrix<double, Dim, 1> max_value =       // 各分量允许上限。
        Eigen::Matrix<double, Dim, 1>::Zero();
    Eigen::Matrix<double, Dim, 1> max_rate =        // 各分量最大变化率 [单位/s]；须全部 > 0。
        Eigen::Matrix<double, Dim, 1>::Ones();
};

// 向量参数斜坡：语义与 ParameterRamp 相同，逐分量独立夹持与限变化率。
template <int Dim>
class ParameterRampFor {
    static_assert(Dim > 0, "Dim must be positive");

public:
    using Vector = Eigen::Matrix<double, Dim, 1>;  // 被斜坡化的参数向量类型。

    // 功能：构造并校验参数，把 applied 与 requested 同时初始化为 params.initial。
    // 输入：params - 初始值、范围限制与各分量最大变化率。
    // 输出：可用的斜坡对象；参数非法时抛出 std::invalid_argument。
    explicit ParameterRampFor(const ParameterRampParamsFor<Dim>& params) : params_(params) {
        validate(params_);
        applied_ = clampToBounds(params_.initial);
        requested_ = applied_;
    }

    // 功能：登记上层请求的新参数向量（不改变 applied）。
    // 输入：value - 请求值；含非有限值时拒绝。
    // 输出：登记成功返回 true；非有限值返回 false（requested 与 applied 均不变）。
    bool setRequested(const Vector& value) {
        if (!value.allFinite()) {
            return false;
        }
        requested_ = clampToBounds(value);
        return true;
    }

    // 功能：推进一个控制周期，按各分量最大变化率把 applied 向 requested 靠拢。
    // 输入：dt_s - 本拍周期 [s]；非有限或 <= 0 时不推进。
    // 输出：推进后的 applied 向量（只读引用）。
    const Vector& update(double dt_s) {
        if (std::isfinite(dt_s) && dt_s > 0.0) {
            const Vector step = params_.max_rate * dt_s;
            const Vector delta = requested_ - applied_;
            for (int i = 0; i < Dim; ++i) {
                applied_[i] += std::clamp(delta[i], -step[i], step[i]);
            }
        }
        return applied_;
    }

    // 功能：把 applied 与 requested 同时对齐到指定向量（跳过斜坡）。
    // 输入：value - 目标值；含非有限值时拒绝。
    // 输出：成功返回 true；非有限值返回 false（状态不变）。
    bool snap(const Vector& value) {
        if (!value.allFinite()) {
            return false;
        }
        applied_ = clampToBounds(value);
        requested_ = applied_;
        return true;
    }

    // 功能：返回上层最近一次登记的请求向量（只读）。
    const Vector& requested() const { return requested_; }

    // 功能：返回控制器当前实际使用的参数向量（只读）。
    const Vector& applied() const { return applied_; }

    // 功能：判断各分量是否都已到达请求值（差值不超过 tolerance）。
    // 输入：tolerance - 判定容差（参数单位）；默认 1e-12。
    // 输出：全部到达返回 true。
    bool atTarget(double tolerance = 1e-12) const {
        return (requested_ - applied_).cwiseAbs().maxCoeff() <= tolerance;
    }

    // 功能：返回当前配置（只读）。
    const ParameterRampParamsFor<Dim>& params() const { return params_; }

private:
    // 功能：配置合法性校验，非法时抛出 std::invalid_argument。
    // 输入：params - 待校验配置。
    // 输出：无。
    static void validate(const ParameterRampParamsFor<Dim>& params) {
        if (!params.initial.allFinite() || !params.max_rate.allFinite() ||
            (params.max_rate.array() <= 0.0).any()) {
            throw std::invalid_argument("Invalid parameter ramp initial value or rate");
        }
        if (params.use_bounds &&
            (!params.min_value.allFinite() || !params.max_value.allFinite() ||
             (params.min_value.array() >= params.max_value.array()).any())) {
            throw std::invalid_argument("Invalid parameter ramp bounds");
        }
    }

    // 功能：按配置把向量逐分量夹持到允许范围（未启用范围限制时原样返回）。
    // 输入：value - 待夹持向量。
    // 输出：夹持后的向量。
    Vector clampToBounds(const Vector& value) const {
        if (!params_.use_bounds) {
            return value;
        }
        return value.cwiseMax(params_.min_value).cwiseMin(params_.max_value);
    }

    ParameterRampParamsFor<Dim> params_;  // 当前生效配置。
    Vector requested_ = Vector::Zero();   // 上层请求值。
    Vector applied_ = Vector::Zero();     // 控制器实际使用值。
};

// 笛卡尔六维参数（如各方向刚度/阻尼）的斜坡类型别名。
using ParameterRampVec6 = ParameterRampFor<kCartesianDof>;

}  // namespace arm_ctrl
