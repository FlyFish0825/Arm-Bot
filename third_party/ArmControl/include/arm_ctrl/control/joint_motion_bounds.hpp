// 关节空间逐轴加速度与制动速度边界；输入位置 [rad]、速度 [rad/s] 和周期 [s]。
// 定长逐轴计算，供速度 QP 合并到原生变量边界。
#pragma once

#include "arm_ctrl/ctrl_types.hpp"
#include <algorithm>
#include <cmath>

namespace arm_ctrl {

// 每臂单拍运动约束；仅在启用时提供，q 和 previous_dq 须对应同一参考轨迹。
template <int N>
struct JointMotionBoundsFor {
    JointVecFor<N> previous_dq = JointVecFor<N>::Zero(); // 上一拍已接受速度 [rad/s]；静止起步为零。
    JointVecFor<N> margin = JointVecFor<N>::Zero();      // 双侧位置余量 [rad]，各轴非负，默认零。
    double brake_fraction = 1.0;                         // 可用制动加速度占最大加速度的比例 (0,1]。
};

namespace detail {

// 功能：计算朝限位运动的速度上限，预留本拍行程及随后的连续制动距离。
// 输入：d 为剩余行程 [rad]，a 为制动加速度 [rad/s²]，dt 为周期 [s]，后两者须为正。
// 输出：满足 v·dt + v²/(2a) ≤ d 的最大非负速度 [rad/s]；越过边界时只允许向内运动。
inline double brakingSpeed(double d, double a, double dt) {
    if (d <= 0.0) return 0.0;
    const double free_speed = std::sqrt(d) * std::sqrt(a) * std::sqrt(2.0);
    const double step = a * dt;
    // 正根的有理化形式，避免接近边界时两个相近数相减。
    return free_speed * (free_speed / (std::hypot(step, free_speed) + step));
}

// 功能：把关节加速度和预留制动距离与已有速度界取交集，供有/无 QP 的调用路径复用。
// 输入：q 为关节参考位置 [rad]，min_q/max_q 为位置界 [rad]，a 为最大加速度 [rad/s²]，
// previous 为已接受速度 [rad/s]，margin 为内缩距离 [rad]，fraction 为制动比例，dt 为正周期 [s]。
// 输出：lo/hi 写回速度界 [rad/s]；非法参数返回 false，lo>hi 表示物理约束冲突。
inline bool tightenMotionBounds(double q, double min_q, double max_q, double a, double previous,
                                double margin, double fraction, double dt, double& lo, double& hi) {
    const double brake = a * fraction;
    if (!std::isfinite(a) || !std::isfinite(brake) || brake <= 0.0 || a <= 0.0 ||
        fraction > 1.0 || !std::isfinite(previous) || !std::isfinite(margin) ||
        margin < 0.0 || margin > 0.5 * (max_q - min_q)) return false;
    const double negative = q - (min_q + margin);
    const double positive = (max_q - margin) - q;
    const double lower_speed = brakingSpeed(negative, brake, dt);
    const double upper_speed = brakingSpeed(positive, brake, dt);
    if (!std::isfinite(lower_speed) || !std::isfinite(upper_speed)) return false;
    lo = std::max({lo, previous - a * dt, -lower_speed, -negative / dt});
    hi = std::min({hi, previous + a * dt, upper_speed, positive / dt});
    return true;
}

}  // namespace detail

}  // namespace arm_ctrl
