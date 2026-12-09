// 笛卡尔空间直线轨迹后端实现（基于 Ruckig 单自由度时间缩放）：
// 负责参数校验、路径参数（直线平移 + 姿态转动向量）维护、目标重规划与单步位姿/旋量输出。
#include "arm_ctrl/control/cartesian_trajectory.hpp"

#include <ruckig/ruckig.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace arm_ctrl::detail {
namespace {

// 平移路径长度视为零的阈值 [m]。
constexpr double kLengthEpsilon = 1e-12;
// 转动路径角度视为零的阈值 [rad]。
constexpr double kAngleEpsilon = 1e-12;

// 功能：旋转矩阵 -> 转动向量（轴角，世界系）；转角趋零时返回零向量。
// 输入：R - 相对旋转矩阵。
// 输出：对应的转动向量 [rad]。
Eigen::Vector3d rotationVector(const Eigen::Matrix3d& R) {
    const Eigen::AngleAxisd aa(R);
    const double angle = aa.angle();
    if (angle < 1e-12) {
        return Eigen::Vector3d::Zero();
    }
    return angle * aa.axis();
}

// 功能：转动向量（轴角，世界系）-> 旋转矩阵；模长精确为零时返回单位阵。
// 输入：r - 转动向量 [rad]。
// 输出：对应的旋转矩阵。
Eigen::Matrix3d rotationMatrix(const Eigen::Vector3d& r) {
    const double angle = r.stableNorm();
    if (angle == 0.0) {
        return Eigen::Matrix3d::Identity();
    }
    return Eigen::AngleAxisd(angle, r / angle).toRotationMatrix();
}

// 功能：把平移/转动两组上限折算到归一化路径参数 s ∈ [0,1] 上，返回两者中较严格的限值。
// 输入：
//   length_trans - 平移路径长度 [m]；
//   limit_trans  - 平移上限（速度/加速度/jerk，单位随调用方）；
//   angle_rot    - 转动路径角度 [rad]；
//   limit_rot    - 转动上限（单位随调用方）。
// 输出：归一化路径参数的限值；长度与角度都为零时返回 +inf（调用方按 trivial 处理）。
double normalizedLimit(double length_trans, double limit_trans, double angle_rot, double limit_rot) {
    double result = std::numeric_limits<double>::infinity();
    if (length_trans > kLengthEpsilon) {
        result = std::min(result, limit_trans / length_trans);
    }
    if (angle_rot > kAngleEpsilon) {
        result = std::min(result, limit_rot / angle_rot);
    }
    return result;
}

}  // namespace

// CartesianTrajectoryBackend 私有实现结构体：持有 Ruckig 单自由度实例、路径参数与当前位姿缓存。
struct CartesianTrajectoryBackend::Impl {
    ruckig::Ruckig<1> otg;                    // 单自由度在线时间缩放器（路径参数 s）。
    ruckig::InputParameter<1> input;          // 时间缩放输入（当前/目标状态与归一化限值）。
    ruckig::OutputParameter<1> output;        // 时间缩放输出（下一拍 s、ṡ、s̈）。
    double dt_s;                              // 控制周期 [s]。
    CartesianLimits limits;                   // 平移/转动运动约束。
    Eigen::Vector3d start_translation = Eigen::Vector3d::Zero();  // 路径起点平移 [m]。
    Eigen::Vector3d path_translation = Eigen::Vector3d::Zero();   // 路径平移向量 d = p1 − p0 [m]。
    Eigen::Matrix3d start_rotation = Eigen::Matrix3d::Identity();  // 路径起点姿态。
    Eigen::Vector3d path_rotation = Eigen::Vector3d::Zero();     // 路径转动向量 r = 轴 × 角度 [rad]。
    double length_trans = 0.0;                // 平移路径长度 [m]。
    double angle_rot = 0.0;                   // 转动路径角度 [rad]。
    Eigen::Vector3d current_translation = Eigen::Vector3d::Zero();  // 最近一拍位姿平移 [m]。
    Eigen::Matrix3d current_rotation = Eigen::Matrix3d::Identity(); // 最近一拍位姿姿态。
    TwistVec current_twist = TwistVec::Zero();  // 最近一拍世界系旋量 [m/s]/[rad/s]。
    bool ready = false;                       // 是否已成功 reset。
    bool trivial = true;                      // 起点与终点重合：无需时间缩放，直接完成。

    // 功能：校验周期与运动约束并初始化时间缩放器。
    // 输入：dt - 控制周期 [s]；lim - 平移/转动速度、加速度、jerk 上限。
    // 输出：构造完成的实现；参数非法时抛出 std::invalid_argument。
    Impl(double dt, const CartesianLimits& lim) : otg(dt), dt_s(dt), limits(lim) {
        if (!std::isfinite(dt) || dt <= 0.0 || !std::isfinite(lim.max_velocity_trans) ||
            lim.max_velocity_trans <= 0.0 || !std::isfinite(lim.max_acceleration_trans) ||
            lim.max_acceleration_trans <= 0.0 || !std::isfinite(lim.max_jerk_trans) ||
            lim.max_jerk_trans <= 0.0 || !std::isfinite(lim.max_velocity_rot) ||
            lim.max_velocity_rot <= 0.0 || !std::isfinite(lim.max_acceleration_rot) ||
            lim.max_acceleration_rot <= 0.0 || !std::isfinite(lim.max_jerk_rot) ||
            lim.max_jerk_rot <= 0.0) {
            throw std::invalid_argument("Invalid Cartesian trajectory period or limits");
        }
    }
};

// 功能：构造函数实现（创建 Impl 并初始化 Ruckig 单自由度实例）。
CartesianTrajectoryBackend::CartesianTrajectoryBackend(double dt_s, const CartesianLimits& limits)
    : impl_(std::make_unique<Impl>(dt_s, limits)) {}

CartesianTrajectoryBackend::~CartesianTrajectoryBackend() = default;

// 功能：以当前工具位姿建立轨迹起点并置就绪，详见头文件声明。
bool CartesianTrajectoryBackend::reset(const Pose& current) {
    auto& w = *impl_;
    if (!current.matrix().allFinite()) {
        return false;
    }
    w.start_translation = current.translation();
    w.start_rotation = current.linear();
    w.path_translation.setZero();
    w.path_rotation.setZero();
    w.length_trans = 0.0;
    w.angle_rot = 0.0;
    w.current_translation = w.start_translation;
    w.current_rotation = w.start_rotation;
    w.current_twist.setZero();
    w.trivial = true;
    w.ready = true;
    return true;
}

// 功能：以当前位姿为新起点登记终点并重新规划时间缩放，详见头文件声明。
bool CartesianTrajectoryBackend::setTarget(const Pose& target) {
    auto& w = *impl_;
    if (!w.ready || !target.matrix().allFinite()) {
        return false;
    }

    // 1. 以当前位姿为新起点计算路径参数：平移向量与姿态转动向量。
    const Eigen::Vector3d start_translation = w.current_translation;
    const Eigen::Matrix3d start_rotation = w.current_rotation;
    const Eigen::Vector3d path_translation = target.translation() - start_translation;
    const Eigen::Vector3d path_rotation =
        rotationVector(target.rotation() * start_rotation.transpose());
    const double length_trans = path_translation.stableNorm();
    const double angle_rot = path_rotation.stableNorm();
    const bool trivial = length_trans <= kLengthEpsilon && angle_rot <= kAngleEpsilon;

    // 2. 起点与终点重合时不规划时间缩放，直接标记为 trivial。
    if (trivial) {
        w.start_translation = start_translation;
        w.start_rotation = start_rotation;
        w.path_translation.setZero();
        w.path_rotation.setZero();
        w.length_trans = 0.0;
        w.angle_rot = 0.0;
        w.trivial = true;
        return true;
    }

    // 3. 把平移/转动两组约束折算到归一化路径参数 s 上，取较严格的一组。
    const double s_velocity = normalizedLimit(length_trans, w.limits.max_velocity_trans, angle_rot,
                                              w.limits.max_velocity_rot);
    const double s_acceleration = normalizedLimit(length_trans, w.limits.max_acceleration_trans,
                                                  angle_rot, w.limits.max_acceleration_rot);
    const double s_jerk = normalizedLimit(length_trans, w.limits.max_jerk_trans, angle_rot,
                                          w.limits.max_jerk_rot);
    if (!std::isfinite(s_velocity) || !std::isfinite(s_acceleration) || !std::isfinite(s_jerk) ||
        s_velocity <= 0.0 || s_acceleration <= 0.0 || s_jerk <= 0.0) {
        return false;  // 路径长度与角度都不可用：保持原轨迹不变
    }

    // 4. 在候选输入上校验时间缩放可行性，通过后才提交路径与输入（失败时保持原轨迹）。
    ruckig::InputParameter<1> candidate = w.input;
    candidate.max_velocity[0] = s_velocity;
    candidate.max_acceleration[0] = s_acceleration;
    candidate.max_jerk[0] = s_jerk;
    candidate.current_position[0] = 0.0;
    candidate.current_acceleration[0] = 0.0;
    candidate.target_position[0] = 1.0;
    candidate.target_velocity[0] = 0.0;
    candidate.target_acceleration[0] = 0.0;
    // 换目标时保持当前速度大小（沿新路径方向），并夹到新的归一化速度上限内。
    double speed = 0.0;
    if (length_trans > kLengthEpsilon) {
        speed = w.current_twist.head<3>().stableNorm() / length_trans;
    } else if (angle_rot > kAngleEpsilon) {
        speed = w.current_twist.tail<3>().stableNorm() / angle_rot;
    }
    candidate.current_velocity[0] = std::min(speed, s_velocity);
    if (!w.otg.validate_input(candidate, true, true)) {
        return false;
    }

    w.start_translation = start_translation;
    w.start_rotation = start_rotation;
    w.path_translation = path_translation;
    w.path_rotation = path_rotation;
    w.length_trans = length_trans;
    w.angle_rot = angle_rot;
    w.trivial = false;
    w.input = candidate;
    w.otg.reset();  // 强制下一拍按新路径重新规划
    return true;
}

// 功能：执行一拍时间缩放并输出位姿与旋量，详见头文件声明。
CartesianStepStatus CartesianTrajectoryBackend::update(Pose& pose_out, TwistVec& twist_out) {
    auto& w = *impl_;
    if (!w.ready) {
        return CartesianStepStatus::NotReady;
    }

    // 1. 起点与终点重合：直接输出当前位姿与零旋量。
    if (w.trivial) {
        Pose next;
        next.linear() = w.start_rotation;
        next.translation() = w.start_translation;
        w.current_translation = w.start_translation;
        w.current_rotation = w.start_rotation;
        w.current_twist.setZero();
        pose_out = next;
        twist_out.setZero();
        return CartesianStepStatus::Finished;
    }

    // 2. 推进一拍归一化路径参数；求解失败时复位时间缩放器并报告失败。
    const auto result = w.otg.update(w.input, w.output);
    if (result != ruckig::Working && result != ruckig::Finished) {
        w.otg.reset();
        return CartesianStepStatus::SolverFailure;
    }
    const double s = w.output.new_position[0];      // 归一化路径进度 [0, 1]。
    const double s_dot = w.output.new_velocity[0];  // 归一化路径速度 [1/s]。

    // 3. 路径参数化：平移直线插值、姿态绕世界系转动向量旋转；旋量为路径导数乘以 ṡ。
    Pose next;
    next.translation() = w.start_translation + w.path_translation * s;
    next.linear() = rotationMatrix(w.path_rotation * s) * w.start_rotation;
    TwistVec twist;
    twist.head<3>() = w.path_translation * s_dot;
    twist.tail<3>() = w.path_rotation * s_dot;
    if (!next.matrix().allFinite() || !twist.allFinite()) {
        w.otg.reset();
        return CartesianStepStatus::SolverFailure;
    }

    // 4. 写回当前状态并推进时间缩放器内部状态至下一拍。
    w.output.pass_to_input(w.input);
    w.current_translation = next.translation();
    w.current_rotation = next.linear();
    w.current_twist = twist;
    pose_out = next;
    twist_out = twist;
    return result == ruckig::Finished ? CartesianStepStatus::Finished : CartesianStepStatus::Working;
}

// 功能：返回当前轨迹的平移路径长度 [m]。
double CartesianTrajectoryBackend::translationLength() const { return impl_->length_trans; }

// 功能：返回当前轨迹的转动路径角度 [rad]。
double CartesianTrajectoryBackend::rotationAngle() const { return impl_->angle_rot; }

}  // namespace arm_ctrl::detail
