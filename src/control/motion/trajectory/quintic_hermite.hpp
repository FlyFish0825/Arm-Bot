// 五次 Hermite 关节轨迹插值（纯数学，C++17，无第三方依赖、无动态内存）。
// 用途：给定相邻两个轨迹点的 q/dq/ddq 与段时长，预计算五次多项式系数；
//       实时阶段只做多项式求值，得到任意采样时刻的位置、速度与加速度。
// 约束：只按约定曲线插值，不重新规划、不做 jerk 限制、不检查运动限幅。
// 单位：位置 [rad]、速度 [rad/s]、加速度 [rad/s²]、时间 [ns]。
#pragma once

#include "control/common/joint_reference.hpp"
#include "control/motion/trajectory/trajectory_types.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace arm_control {

// 单个轨迹段的预计算系数：段起止时间 + N 个关节各 6 个五次多项式系数。
// 系数布局：coefficients[joint * 6 + order]。
template <std::size_t N>
struct QuinticSegment {
    uint64_t start_ns = 0;                 // 段起点（轨迹相对时间）[ns]。
    uint64_t end_ns = 0;                   // 段终点（轨迹相对时间）[ns]。
    std::array<double, 6 * N> coefficients{};  // 各关节多项式系数 c0~c5。
};

// 功能：由相邻轨迹点预计算一段五次多项式系数。
// 输入：p0 - 段起点（时间/q/dq/ddq）；p1 - 段终点。
// 输出：segment - 段起止时间与系数；段时长非法或结果非有限时返回 false。
// 说明：q(s) = c0 + c1·s + c2·s² + c3·s³ + c4·s⁴ + c5·s⁵，s = (t−t0)/T；
//       起点与终点的位置、速度、加速度严格匹配。
template <std::size_t N>
bool computeQuinticSegment(const JointTrajectoryPoint<N>& p0,
                           const JointTrajectoryPoint<N>& p1,
                           QuinticSegment<N>& segment) {
    if (p1.time_from_start_ns <= p0.time_from_start_ns) {
        return false;
    }
    const double duration_s =
        static_cast<double>(p1.time_from_start_ns - p0.time_from_start_ns) * 1.0e-9;
    if (!std::isfinite(duration_s) || duration_s <= 0.0) {
        return false;
    }
    segment.start_ns = p0.time_from_start_ns;
    segment.end_ns = p1.time_from_start_ns;
    const double t = duration_s;
    const double t2 = t * t;
    for (std::size_t j = 0; j < N; ++j) {
        const double q0 = p0.position[j];
        const double v0 = p0.velocity[j];
        const double a0 = p0.acceleration[j];
        const double q1 = p1.position[j];
        const double v1 = p1.velocity[j];
        const double a1 = p1.acceleration[j];

        // 前三个系数由起点边界条件直接给出。
        const double c0 = q0;
        const double c1 = v0 * t;
        const double c2 = 0.5 * a0 * t2;

        // 用终点边界条件解剩余三个系数。
        const double a = q1 - (c0 + c1 + c2);
        const double b = v1 * t - (c1 + 2.0 * c2);
        const double c = a1 * t2 - 2.0 * c2;
        const double e1 = 5.0 * a - b;
        const double e2 = 20.0 * a - c;
        const double c3 = 0.5 * (8.0 * e1 - e2);
        const double c4 = e1 - 2.0 * c3;
        const double c5 = a - c3 - c4;

        if (!std::isfinite(c0) || !std::isfinite(c1) || !std::isfinite(c2) ||
            !std::isfinite(c3) || !std::isfinite(c4) || !std::isfinite(c5)) {
            return false;
        }
        segment.coefficients[j * 6 + 0] = c0;
        segment.coefficients[j * 6 + 1] = c1;
        segment.coefficients[j * 6 + 2] = c2;
        segment.coefficients[j * 6 + 3] = c3;
        segment.coefficients[j * 6 + 4] = c4;
        segment.coefficients[j * 6 + 5] = c5;
    }
    return true;
}

// 功能：在指定轨迹相对时刻求值一段五次多项式。
// 输入：segment - 预计算段；sample_ns - 轨迹相对时间 [ns]（自动夹到本段范围）。
// 输出：reference - 各关节位置/速度/加速度。
// 说明：实时阶段只做 Horner 求值，不分配内存、无分支分配。
template <std::size_t N>
void evaluateQuinticSegment(const QuinticSegment<N>& segment, uint64_t sample_ns,
                            JointReference<N>& reference) {
    uint64_t clamped_ns = sample_ns;
    if (clamped_ns < segment.start_ns) {
        clamped_ns = segment.start_ns;
    }
    if (clamped_ns > segment.end_ns) {
        clamped_ns = segment.end_ns;
    }
    const double t = static_cast<double>(clamped_ns - segment.start_ns) * 1.0e-9;
    const double duration_s =
        static_cast<double>(segment.end_ns - segment.start_ns) * 1.0e-9;
    if (!(duration_s > 0.0)) {
        reference = JointReference<N>();
        return;
    }
    const double s = t / duration_s;
    const double t2 = duration_s * duration_s;
    for (std::size_t j = 0; j < N; ++j) {
        const double* c = &segment.coefficients[j * 6];
        // Horner 求值：q(s) 与对时间的一、二阶导数。
        reference.position[j] =
            ((((c[5] * s + c[4]) * s + c[3]) * s + c[2]) * s + c[1]) * s + c[0];
        reference.velocity[j] =
            ((((5.0 * c[5] * s + 4.0 * c[4]) * s + 3.0 * c[3]) * s + 2.0 * c[2]) * s +
             c[1]) /
            duration_s;
        reference.acceleration[j] =
            (((20.0 * c[5] * s + 12.0 * c[4]) * s + 6.0 * c[3]) * s + 2.0 * c[2]) / t2;
    }
}

}  // namespace arm_control
