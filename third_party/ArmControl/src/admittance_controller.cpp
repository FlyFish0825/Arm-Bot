// 6 维各向异性导纳控制器实现：
// 半隐式欧拉积分 + 逐轴速度限幅 + 漂移限幅（牵引绳）+ 冻结/恢复；全程定长 Eigen 运算，零堆分配。
#include "arm_ctrl/control/admittance_controller.hpp"
#include "arm_ctrl/control/admittance_gains.hpp"
#include "arm_ctrl/control/detail/admittance_pullback_impl.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace arm_ctrl {
namespace {

// 功能：把转动向量（轴角，世界系）转换为旋转矩阵；模长精确为零时返回单位阵（无小角度死区）。
// 输入：r - 转动向量 [rad]。
// 输出：对应的旋转矩阵。
Eigen::Matrix3d expRot(const Eigen::Vector3d& r) {
    const double angle = r.stableNorm();  // 抗平方和溢出；微小非零转角保持有效。
    if (angle == 0.0) {
        return Eigen::Matrix3d::Identity();
    }
    return Eigen::AngleAxisd(angle, r / angle).toRotationMatrix();
}

// 功能：把平移或转动向量限制在球内，并移除边界处向外的积分速度。
// 输入：radius 为半径 [m 或 rad]，零表示关闭；offset、rate 是同一世界系的漂移及其变化率。
// 输出：原地更新漂移和下一拍初速度；返回 1 表示本拍裁剪了漂移，0 表示未裁剪，
//       -1 表示模长超出可表示范围（调用方应整拍拒绝）。
int applyLeash(double radius, Eigen::Ref<Eigen::Vector3d> offset,
               Eigen::Ref<Eigen::Vector3d> rate) {
    if (radius == 0.0) return 0;
    const double norm = offset.stableNorm();  // 抗平方和溢出的模长。
    if (!std::isfinite(norm)) return -1;
    if (norm < radius) return 0;
    const Eigen::Vector3d normal = offset / norm;  // 球面外法向，无量纲。
    if (norm > radius) offset = radius * normal;
    const double outward = normal.dot(rate);
    if (outward > 0.0) rate -= outward * normal;
    return norm > radius ? 1 : 0;
}

// 功能：由本拍相对旋转求世界系角速度向量（ω = θ·n / dt）。
// 直接使用 Eigen 的旋转矩阵->轴角转换（内部经四元数与 atan2），零角与接近 π 均稳定；
// 与"旋量等于实际位姿变化除以周期"的约定一致，无额外死区。
// 输入：dR - 本拍相对旋转（R新·R旧ᵀ）；dt - 周期 [s]。
// 输出：世界系角速度 [rad/s]。
Eigen::Vector3d rotationVelocity(const Eigen::Matrix3d& dR, double dt) {
    const Eigen::AngleAxisd step(dR);
    return step.axis() * (step.angle() / dt);
}

}  // namespace

// 功能：校验导纳参数并抛异常，规则见头文件。
void AdmittanceController::validate(const AdmittanceParams& params) {
    if (!validAdmittanceGains(params.M, params.D, params.K, params.dt_s)) {
        throw std::invalid_argument("Invalid admittance gains (M/D/K)");
    }
    if (!std::isfinite(params.dt_s) || params.dt_s <= 0.0 ||
        !std::isfinite(params.max_vel_trans) || params.max_vel_trans <= 0.0 ||
        !std::isfinite(params.max_vel_rot) || params.max_vel_rot <= 0.0 ||
        !std::isfinite(params.leash_trans) || params.leash_trans < 0.0 ||
        !std::isfinite(params.leash_rot) || params.leash_rot < 0.0) {
        throw std::invalid_argument("Invalid admittance period or limits");
    }
}

AdmittanceController::AdmittanceController(const AdmittanceParams& params) : params_(params) {
    validate(params_);
}

// 功能：以当前位姿重置基准与内部状态，详见头文件。
bool AdmittanceController::reset(const Pose& current_tool_pose_in_world) {
    if (!current_tool_pose_in_world.matrix().allFinite()) {
        return false;
    }
    base_ = current_tool_pose_in_world;
    drift_rotation_.setIdentity();
    x_.setZero();
    v_.setZero();
    output_twist_.setZero();
    ready_ = true;
    frozen_ = false;
    return true;
}

// 功能：在线替换增益与限幅参数（状态保留），详见头文件。
void AdmittanceController::setGains(const AdmittanceParams& params) {
    validate(params);
    params_ = params;
}

// 功能：冻结导纳：停止积分并清速度，输出在 update 中保持冻结时目标。
void AdmittanceController::freeze() {
    frozen_ = true;
    v_.setZero();
    output_twist_.setZero();
}

// 功能：解除冻结：保留漂移，速度从零开始重新积分。
void AdmittanceController::resume() {
    frozen_ = false;
    v_.setZero();
    output_twist_.setZero();
}

// 功能：组合目标工具位姿：平移 = 基准 + 漂移平移；姿态 = exp(转动漂移) × 基准姿态。
void AdmittanceController::composeTarget(Pose& out) const {
    out.linear() = drift_rotation_ * base_.linear();
    out.translation() = base_.translation() + x_.head<3>();
}

// 功能：单拍推进（半隐式欧拉 + 速度/漂移限幅），详见头文件。
AdmittanceStatus AdmittanceController::update(const WrenchVec& wrench_world,
                                              Pose& target_tool_pose_out, TwistVec& twist_out) {
    return advance(wrench_world, nullptr, target_tool_pose_out, twist_out);
}

// 功能：带可行状态反馈推进一拍；输入时序、输出及失败行为见公开接口。
AdmittanceStatus AdmittanceController::updateWithFeedback(const WrenchVec& wrench_world,
        const AdmittancePullback& feedback, Pose& target_tool_pose_out, TwistVec& twist_out) {
    return advance(wrench_world, &feedback, target_tool_pose_out, twist_out);
}

// 功能：在局部候选上积分、投影和限幅；输入为世界系广义力及可选反馈，成功后提交位姿与旋量。
AdmittanceStatus AdmittanceController::advance(const WrenchVec& wrench_world, const AdmittancePullback* feedback,
                                               Pose& target_tool_pose_out, TwistVec& twist_out) {
    if (!ready_) {
        return AdmittanceStatus::NotReady;
    }
    if (!wrench_world.allFinite()) {
        return AdmittanceStatus::InvalidInput;  // 状态保持不变
    }
    if (frozen_) {
        composeTarget(target_tool_pose_out);
        twist_out.setZero();
        return AdmittanceStatus::Frozen;
    }

    // 候选状态先在定长局部变量中推进；任何一步出现非有限值都整拍拒绝，
    // 不写成员也不写调用方输出，保证下一拍从上一拍的有效状态继续。
    // 1) 半隐式欧拉：v_next = v + (F - D·v - K·x)·M⁻¹·dt
    TwistVec v_next = v_;
    if (feedback && feedback->suspend_dynamics) {
        v_next.setZero();
    } else {
        v_next += (wrench_world - params_.D.cwiseProduct(v_next) - params_.K.cwiseProduct(x_))
                      .cwiseQuotient(params_.M) * params_.dt_s;
    }
    if (!v_next.allFinite()) {
        return AdmittanceStatus::InvalidInput;  // 积分溢出：状态与输出保持上一拍
    }

    // 2) 逐轴速度限幅（平移与转动各自按模长等比缩放）；模长采用抗平方和溢出的算法，
    //    若仍超出可表示范围则整拍拒绝（避免 inf 参与缩放把速度错误地变成零）。
    const double trans_speed = v_next.head<3>().stableNorm();
    const double rot_speed = v_next.tail<3>().stableNorm();
    if (!std::isfinite(trans_speed) || !std::isfinite(rot_speed)) {
        return AdmittanceStatus::InvalidInput;
    }
    if (trans_speed > params_.max_vel_trans) {
        v_next.head<3>() /= trans_speed;  // 先归一化，避免 cap/norm 先下溢为零。
        v_next.head<3>() *= params_.max_vel_trans;
    }
    if (rot_speed > params_.max_vel_rot) {
        v_next.tail<3>() /= rot_speed;
        v_next.tail<3>() *= params_.max_vel_rot;
    }

    // 3) 位置积分并施加漂移限幅（牵引绳）；输出旋量如实反映本拍位姿变化。
    TwistVec twist_next = v_next;  // 积分步进速度；可选回拉只在本拍叠加，不积成下一拍的动量。
    if (feedback && !detail::pullbackStep(*feedback, base_, x_, drift_rotation_, params_.dt_s,
            params_.max_vel_trans, params_.max_vel_rot, v_next, twist_next)) {
        return AdmittanceStatus::InvalidInput;
    }
    Vec6 x_next = x_;
    x_next += twist_next * params_.dt_s;
    if (!x_next.allFinite()) {
        return AdmittanceStatus::InvalidInput;  // 位移积分溢出：整拍回滚
    }
    const Eigen::Vector3d previous_translation = x_.head<3>();  // 上一拍世界系平移漂移 [m]。
    const int trans_clip = applyLeash(params_.leash_trans, x_next.head<3>(), v_next.head<3>());
    const int rot_clip = applyLeash(params_.leash_rot, x_next.tail<3>(), v_next.tail<3>());
    if (trans_clip < 0 || rot_clip < 0) {
        return AdmittanceStatus::InvalidInput;  // 漂移模长不可表示：整拍回滚
    }
    const bool trans_clipped = trans_clip > 0;
    const bool rot_clipped = rot_clip > 0;
    if (trans_clipped) {
        twist_next.head<3>() = (x_next.head<3>() - previous_translation) / params_.dt_s;
    }
    // R新·R旧ᵀ 给出本拍绕世界系的实际旋转；右乘的基准姿态在相对旋转中抵消。
    const Eigen::Matrix3d next_rotation = expRot(x_next.tail<3>());
    twist_next.tail<3>() =
        rotationVelocity(next_rotation * drift_rotation_.transpose(), params_.dt_s);

    // 4) 最终位姿与旋量的有限性检查；全部通过后才提交候选状态与输出。
    Pose target_next;
    target_next.linear() = next_rotation * base_.linear();
    target_next.translation() = base_.translation() + x_next.head<3>();
    if (!target_next.matrix().allFinite() || !twist_next.allFinite()) {
        return AdmittanceStatus::InvalidInput;  // 状态与输出保持上一拍
    }

    v_ = v_next;
    x_ = x_next;
    drift_rotation_ = next_rotation;
    output_twist_ = twist_next;
    target_tool_pose_out = target_next;
    twist_out = twist_next;
    return (trans_clipped || rot_clipped) ? AdmittanceStatus::Leashed : AdmittanceStatus::Ok;
}

}  // namespace arm_ctrl
