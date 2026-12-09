// 6 维各向异性导纳控制器实现：
// 半隐式欧拉积分 + 逐轴速度限幅 + 漂移限幅（牵引绳）+ 冻结/恢复；全程定长 Eigen 运算，零堆分配。
#include "arm_ctrl/control/admittance_controller.hpp"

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
    if (!params.M.allFinite() || !params.D.allFinite() || !params.K.allFinite() ||
        (params.M.array() <= 0.0).any() || (params.D.array() < 0.0).any() ||
        (params.K.array() < 0.0).any()) {
        throw std::invalid_argument("Invalid admittance gains (M/D/K)");
    }
    if (!std::isfinite(params.dt_s) || params.dt_s <= 0.0 ||
        !std::isfinite(params.max_vel_trans) || params.max_vel_trans <= 0.0 ||
        !std::isfinite(params.max_vel_rot) || params.max_vel_rot <= 0.0 ||
        !std::isfinite(params.leash_trans) || params.leash_trans < 0.0 ||
        !std::isfinite(params.leash_rot) || params.leash_rot < 0.0 ||
        !std::isfinite(params.pullback_gain) || params.pullback_gain < 0.0 ||
        !std::isfinite(params.pullback_vel_trans) || params.pullback_vel_trans < 0.0 ||
        !std::isfinite(params.pullback_vel_rot) || params.pullback_vel_rot < 0.0 ||
        !std::isfinite(params.lag_freeze_trans) || params.lag_freeze_trans < 0.0 ||
        !std::isfinite(params.lag_freeze_rot) || params.lag_freeze_rot < 0.0 ||
        !std::isfinite(params.lag_freeze_time_s) || params.lag_freeze_time_s < 0.0) {
        throw std::invalid_argument("Invalid admittance period or limits");
    }
    // 单轴自由响应的离散稳定边界为 K·dt²/M + 2D·dt/M = 4，等号处也会持续交替振荡。
    const long double dt = params.dt_s;
    for (int axis = 0; axis < 6; ++axis) {
        if (dt * (params.K[axis] * dt + 2.0L * params.D[axis]) / params.M[axis] >= 4.0L) {
            throw std::invalid_argument("Admittance gains exceed the integration stability limit");
        }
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
    lag_exceed_time_ = 0.0;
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

// 功能：单拍推进的公共实现（半隐式欧拉 + 速度/漂移限幅 + 可选虚拟状态回拉），详见头文件。
AdmittanceStatus AdmittanceController::updateImpl(const WrenchVec& wrench_world,
                                                  const Pose* feasible,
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
    v_next += (wrench_world - params_.D.cwiseProduct(v_next) - params_.K.cwiseProduct(x_))
                  .cwiseQuotient(params_.M) *
              params_.dt_s;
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

    // 3) 位置积分。
    Vec6 x_next = x_;
    x_next += v_next * params_.dt_s;
    if (!x_next.allFinite()) {
        return AdmittanceStatus::InvalidInput;  // 位移积分溢出：整拍回滚
    }

    // 4) 虚拟状态回拉（可选）：对比候选目标与可实现参考位姿，滞后超限时把虚拟状态拉回并清除向外速度，
    //    避免安全约束/奇异位形下虚拟目标持续累积；滞后计时在提交阶段才写入成员。
    bool pullback_applied = false;
    bool lag_exceeded = false;
    if (feasible != nullptr && params_.pullback_gain > 0.0) {
        if (!feasible->matrix().allFinite()) {
            return AdmittanceStatus::InvalidInput;
        }
        // 滞后 e_lag = X_virtual − X_feasible：平移取位置差，转动取相对旋转的转动向量。
        const Eigen::Matrix3d candidate_rotation = expRot(x_next.tail<3>()) * base_.linear();
        const Eigen::Vector3d lag_translation =
            (base_.translation() + x_next.head<3>()) - feasible->translation();
        const Eigen::Vector3d lag_rotation =
            rotationVector(candidate_rotation * feasible->rotation().transpose());
        const double lag_trans_norm = lag_translation.stableNorm();
        const double lag_rot_norm = lag_rotation.stableNorm();
        lag_exceeded = (params_.lag_freeze_trans > 0.0 && lag_trans_norm > params_.lag_freeze_trans) ||
                       (params_.lag_freeze_rot > 0.0 && lag_rot_norm > params_.lag_freeze_rot);
        if (lag_exceeded) {
            // 回拉速度 = 增益 × 滞后，按回拉速度上限限幅；沿滞后反方向修正候选漂移。
            Eigen::Vector3d pull_translation = params_.pullback_gain * lag_translation;
            const double pull_trans_norm = pull_translation.stableNorm();
            if (pull_trans_norm > params_.pullback_vel_trans && pull_trans_norm > 0.0) {
                pull_translation *= params_.pullback_vel_trans / pull_trans_norm;
            }
            Eigen::Vector3d pull_rotation = params_.pullback_gain * lag_rotation;
            const double pull_rot_norm = pull_rotation.stableNorm();
            if (pull_rot_norm > params_.pullback_vel_rot && pull_rot_norm > 0.0) {
                pull_rotation *= params_.pullback_vel_rot / pull_rot_norm;
            }
            x_next.head<3>() -= pull_translation * params_.dt_s;
            x_next.tail<3>() -= pull_rotation * params_.dt_s;
            // 清除继续远离可实现参考的速度分量，保留切向滑动与回程分量。
            if (lag_trans_norm > 0.0) {
                const Eigen::Vector3d normal = lag_translation / lag_trans_norm;
                const double outward = v_next.head<3>().dot(normal);
                if (outward > 0.0) {
                    v_next.head<3>() -= outward * normal;
                }
            }
            if (lag_rot_norm > 0.0) {
                const Eigen::Vector3d normal = lag_rotation / lag_rot_norm;
                const double outward = v_next.tail<3>().dot(normal);
                if (outward > 0.0) {
                    v_next.tail<3>() -= outward * normal;
                }
            }
            pullback_applied = true;
            if (!x_next.allFinite() || !v_next.allFinite()) {
                return AdmittanceStatus::InvalidInput;
            }
        }
    }
    const double lag_exceed_next = lag_exceeded ? lag_exceed_time_ + params_.dt_s : 0.0;

    // 5) 施加漂移限幅（牵引绳）。
    const Eigen::Vector3d previous_translation = x_.head<3>();  // 上一拍世界系平移漂移 [m]。
    const int trans_clip = applyLeash(params_.leash_trans, x_next.head<3>(), v_next.head<3>());
    const int rot_clip = applyLeash(params_.leash_rot, x_next.tail<3>(), v_next.tail<3>());
    if (trans_clip < 0 || rot_clip < 0) {
        return AdmittanceStatus::InvalidInput;  // 漂移模长不可表示：整拍回滚
    }
    const bool trans_clipped = trans_clip > 0;
    const bool rot_clipped = rot_clip > 0;

    // 6) 输出旋量如实反映本拍位姿变化：平移取实际位移/周期；
    //    R新·R旧ᵀ 给出本拍绕世界系的实际旋转（右乘的基准姿态在相对旋转中抵消）。
    TwistVec twist_next;
    twist_next.head<3>() = (x_next.head<3>() - previous_translation) / params_.dt_s;
    const Eigen::Matrix3d next_rotation = expRot(x_next.tail<3>());
    twist_next.tail<3>() =
        rotationVelocity(next_rotation * drift_rotation_.transpose(), params_.dt_s);

    // 7) 最终位姿与旋量的有限性检查；全部通过后才提交候选状态与输出。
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
    lag_exceed_time_ = lag_exceed_next;
    target_tool_pose_out = target_next;
    twist_out = twist_next;

    // 8) 滞后持续超限达到阈值：冻结积分（输出本拍已修正的目标，旋量清零），由上层 resume() 恢复。
    if (lag_exceeded && params_.lag_freeze_time_s > 0.0 &&
        lag_exceed_time_ >= params_.lag_freeze_time_s) {
        frozen_ = true;
        v_.setZero();
        output_twist_.setZero();
        twist_out.setZero();
        return AdmittanceStatus::Frozen;
    }
    if (trans_clipped || rot_clipped) {
        return AdmittanceStatus::Leashed;
    }
    return pullback_applied ? AdmittanceStatus::Pullback : AdmittanceStatus::Ok;
}

// 功能：单拍推进（不启用回拉），详见头文件。
AdmittanceStatus AdmittanceController::update(const WrenchVec& wrench_world,
                                              Pose& target_tool_pose_out, TwistVec& twist_out) {
    return updateImpl(wrench_world, nullptr, target_tool_pose_out, twist_out);
}

// 功能：单拍推进并按可行参考位姿回拉虚拟状态，详见头文件。
AdmittanceStatus AdmittanceController::update(const WrenchVec& wrench_world, const Pose& feasible_pose,
                                              Pose& target_tool_pose_out, TwistVec& twist_out) {
    return updateImpl(wrench_world, &feasible_pose, target_tool_pose_out, twist_out);
}

}  // namespace arm_ctrl
