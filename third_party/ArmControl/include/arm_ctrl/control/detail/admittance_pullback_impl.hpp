// 导纳模块内部的可行状态回拉；以积分前的位姿误差修正本拍步进速度。
// 平移、转动向量均在世界系表达，所有计算使用定长局部量。
#pragma once

#include "arm_ctrl/control/admittance_pullback.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace arm_ctrl::detail {

// 功能：在多个等价的旋转向量中取距参考向量最近者，使回拉跨越 π 时漂移坐标连续。
// 输入：rotation 为修正后的漂移旋转；previous 为原漂移向量 [rad]。
// 输出：同一世界系下、与 rotation 等价的转动向量 [rad]。
inline Eigen::Vector3d nearRotationVector(const Eigen::Matrix3d& rotation, const Eigen::Vector3d& previous) {
    const Eigen::AngleAxisd aa(rotation);
    Eigen::Vector3d axis = aa.axis();
    const double previous_norm = previous.stableNorm();
    if (aa.angle() == 0.0 && previous_norm > 0.0) axis = previous / previous_norm;
    constexpr double turn = 6.2831853071795864769;  // 一圈 [rad]。
    const double winding = std::round((previous.dot(axis) - aa.angle()) / turn);
    return axis * (aa.angle() + turn * winding);
}

// 功能：把校正叠加到自由速度；校正受限时剔除使误差继续增大的积分分量。
// 输入：correction 为本拍坐标校正量 [m 或 rad]，dt 为周期 [s]，limit 为总速度上限，
// saturated 表示本拍回拉受速率限制。rate 为虚拟动力学速度，按需原地投影。
// 输出：返回含校正的本拍步进速度，单位与 rate 相同；调用方统一检查有限性。
inline Eigen::Vector3d correctedRate(const Eigen::Vector3d& correction, double dt, double limit,
                                     bool saturated, Eigen::Ref<Eigen::Vector3d> rate) {
    const double distance = correction.stableNorm();
    if (distance == 0.0) return rate;
    const Eigen::Vector3d direction = correction / distance;
    const double along = rate.dot(direction);
    if (saturated && along < 0.0) rate -= along * direction;
    Eigen::Vector3d combined = rate + correction / dt;
    const double norm = combined.stableNorm();
    if (!std::isfinite(norm)) return Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
    if (norm > limit) combined = (combined / norm) * limit;
    return combined;
}

// 功能：根据同一时刻的可行参考与虚拟目标计算受限回拉；只修改调用方本拍的候选量。
// 输入：feedback 为回拉配置及可行位姿；base 为平衡位姿；x、rotation 为积分前漂移及其旋转；
// dt 为周期 [s]，linear_limit/rot_limit 为总速度上限 [m/s, rad/s]。
// 输出：rate 写回投影后的内部坐标速度，step_rate 写回积分用速度；false 表示整拍应回滚。
inline bool pullbackStep(const AdmittancePullback& feedback, const Pose& base, const Vec6& x,
                         const Eigen::Matrix3d& rotation, double dt, double linear_limit,
                         double rot_limit, TwistVec& rate, TwistVec& step_rate) {
    if (!feedback.feasible_pose.matrix().allFinite() || !std::isfinite(feedback.gain) ||
        !std::isfinite(feedback.max_linear) || !std::isfinite(feedback.max_angular) ||
        feedback.gain < 0.0 || feedback.max_linear < 0.0 || feedback.max_angular < 0.0) return false;
    const double fraction = std::min(1.0, feedback.gain * dt);  // 单拍消除误差的比例，最大为一。
    if (fraction == 0.0) return true;
    if (feedback.max_linear > 0.0) {
        const Eigen::Vector3d lag = feedback.feasible_pose.translation() - (base.translation() + x.head<3>());
        const double distance = lag.stableNorm();
        if (!std::isfinite(distance)) return false;
        if (distance > 0.0) {
            const double step = std::min(distance * fraction, feedback.max_linear * dt);
            step_rate.head<3>() = correctedRate((lag / distance) * step, dt, linear_limit,
                                                 step < distance * fraction, rate.head<3>());
        }
    }
    if (feedback.max_angular > 0.0) {
        if (!feedback.feasible_pose.linear().isUnitary(1e-9) ||
            feedback.feasible_pose.linear().determinant() <= 0.0) return false;
        const Eigen::Matrix3d current = rotation * base.linear();
        const Eigen::AngleAxisd lag(feedback.feasible_pose.linear() * current.transpose());
        const double step = std::min(lag.angle() * fraction, feedback.max_angular * dt);
        if (step > 0.0) {
            // 在 SO(3) 上沿最短弧校正，再转回连续的漂移坐标用于弹簧与下一次积分。
            const Eigen::Matrix3d corrected = Eigen::AngleAxisd(step, lag.axis()) * rotation;
            const Eigen::Vector3d delta = nearRotationVector(corrected, x.tail<3>()) - x.tail<3>();
            step_rate.tail<3>() = correctedRate(delta, dt, rot_limit,
                                                step < lag.angle() * fraction, rate.tail<3>());
        }
    }
    return rate.allFinite() && step_rate.allFinite();
}

}  // namespace arm_ctrl::detail
