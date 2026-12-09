// 笛卡尔 6 维各向异性阻抗控制器：
// 由目标/当前工具位姿误差与速度误差按各方向独立的刚度/阻尼（对角 K/D）计算世界系广义力，
// 经工具雅可比转置映射为关节力矩，叠加重力补偿、可插拔摩擦前馈与可选零空间姿态力矩。
// 纯算法模块：不依赖模型后端，所需雅可比/重力项由调用方（如 RobotModelFor）提供。
// 坐标系与单位：世界系；力 [N]、力矩 [N·m]、刚度 [N/m]/[N·m/rad]、阻尼 [N·s/m]/[N·m·s/rad]。
// 热路径零堆分配（定长 Eigen 运算 + 函数指针调用）；无内部状态，update 为纯函数。
#pragma once

#include "arm_ctrl/ctrl_types.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace arm_ctrl {

// 默认摩擦模型的系数（各轴独立的库仑 + 粘滞）。
template <int JointCount>
struct FrictionParamsFor {
    JointVecFor<JointCount> coulomb_nm =                        // 各轴库仑摩擦幅值 [N·m]；须 >= 0。
        JointVecFor<JointCount>::Zero();
    JointVecFor<JointCount> viscous_nms_rad =                   // 各轴粘滞摩擦系数 [N·m·s/rad]；须 >= 0。
        JointVecFor<JointCount>::Zero();
};

// 摩擦前馈回调类型：输入当前关节角速度 dq 与用户上下文，输出"应叠加到关节力矩上"的摩擦补偿项
// （方向与运动方向一致，用于抵消关节摩擦；库仑/粘滞与 Stribeck 内置模型均遵循该约定）。
// 约定：回调在实时线程内逐拍调用，不得阻塞、不得分配堆内存。
template <int JointCount>
using FrictionModelFn = void (*)(const JointVecFor<JointCount>& dq, void* user,
                                 JointVecFor<JointCount>& tau_friction_out);

// 默认摩擦模型（库仑+粘滞）：tau_f = coulomb .* sign(dq) + viscous .* dq。
// 输入：dq - 当前关节角速度 [rad/s]；user - 指向 FrictionParamsFor<JointCount> 的上下文指针（须非空）。
// 输出：tau_friction_out - 摩擦补偿前馈力矩 [N·m]。
template <int JointCount>
void defaultFrictionModel(const JointVecFor<JointCount>& dq, void* user,
                          JointVecFor<JointCount>& tau_friction_out) {
    const auto& p = *static_cast<const FrictionParamsFor<JointCount>*>(user);
    for (int i = 0; i < JointCount; ++i) {
        const double sign = dq[i] > 0.0 ? 1.0 : (dq[i] < 0.0 ? -1.0 : 0.0);
        tau_friction_out[i] = p.coulomb_nm[i] * sign + p.viscous_nms_rad[i] * dq[i];
    }
}

// 斯特里贝克（Stribeck）摩擦模型参数（逐轴）：
//   f(v) = [Fc + (Fs − Fc)·exp(−(|v|/vs)^δ)]·sign(v) + b·v
// 曲线关于原点奇对称，呈"先陡降、过谷底、后线性上升"的钩状形态。
template <int JointCount>
struct StribeckParamsFor {
    JointVecFor<JointCount> coulomb_nm =                        // Fc 库仑分量 [N·m]；须 >= 0。
        JointVecFor<JointCount>::Zero();
    JointVecFor<JointCount> static_nm =                         // Fs 零速静摩擦分量 [N·m]；宜 >= Fc。
        JointVecFor<JointCount>::Zero();
    JointVecFor<JointCount> stribeck_vel_rad_s =                // vs Stribeck 特征速度 [rad/s]；须 > 0。
        JointVecFor<JointCount>::Constant(1.0);
    JointVecFor<JointCount> viscous_nms_rad =                   // b 粘滞摩擦系数 [N·m·s/rad]；须 >= 0。
        JointVecFor<JointCount>::Zero();
    double shape_delta = 2.0;                                   // δ 形状指数；工程常用 2（高斯型）或 1（指数型）。
};

// 内置 Stribeck 摩擦模型（与 defaultFrictionModel 相同符号约定：输出为补偿项，方向与运动一致）。
// 输入：dq - 关节角速度 [rad/s]；user - 指向 StribeckParamsFor<JointCount> 的上下文指针（须非空）。
// 输出：tau_friction_out - 摩擦补偿前馈力矩 [N·m]。
template <int JointCount>
void stribeckFrictionModel(const JointVecFor<JointCount>& dq, void* user,
                           JointVecFor<JointCount>& tau_friction_out) {
    const auto& p = *static_cast<const StribeckParamsFor<JointCount>*>(user);
    for (int i = 0; i < JointCount; ++i) {
        const double v = dq[i];
        const double sign = v > 0.0 ? 1.0 : (v < 0.0 ? -1.0 : 0.0);
        const double ratio = std::abs(v) / p.stribeck_vel_rad_s[i];
        const double magnitude =
            p.coulomb_nm[i] +
            (p.static_nm[i] - p.coulomb_nm[i]) * std::exp(-std::pow(ratio, p.shape_delta));
        tau_friction_out[i] = magnitude * sign + p.viscous_nms_rad[i] * v;
    }
}

// 平滑摩擦前馈模型参数（逐轴）：
//   f(v) = β·[Fc·tanh(v/w) + (compensate_viscous ? b·v : 0)]，再按轴限幅到 ±max_compensation_nm。
// 与 defaultFrictionModel 的 sign(v) 相比，tanh 在零速附近连续可导，避免速度过零时补偿力矩跳变引起的抖振；
// β < 1 时只补偿部分摩擦，剩余部分由阻抗反馈吸收，稳定性优先于完全补偿。
template <int JointCount>
struct SmoothFrictionParamsFor {
    JointVecFor<JointCount> coulomb_nm =                        // Fc 库仑分量 [N·m]；须 >= 0。
        JointVecFor<JointCount>::Zero();
    JointVecFor<JointCount> viscous_nms_rad =                   // b 粘滞摩擦系数 [N·m·s/rad]；须 >= 0。
        JointVecFor<JointCount>::Zero();
    double compensation = 0.7;                                  // β 补偿比例 (0, 1]；工程建议 0.3~0.7。
    double smooth_width_rad_s = 0.02;                           // 前馈（参考速度）平滑宽度 w [rad/s]；须 > 0。
    double observer_smooth_width_rad_s = 0.20;                  // 观测（实测速度）平滑宽度 [rad/s]；须 > 0。
    bool compensate_viscous = false;                            // 是否补偿粘滞项；默认关闭以免放大速度噪声。
    JointVecFor<JointCount> max_compensation_nm =               // 各轴补偿力矩上限 [N·m]；0 表示该轴不限幅。
        JointVecFor<JointCount>::Zero();
};

// 功能：按给定平滑宽度计算平滑摩擦补偿（smoothFrictionModel / smoothObserverFrictionModel 的公共实现）。
// 输入：dq - 关节角速度 [rad/s]；p - 平滑摩擦参数；width - 平滑宽度 [rad/s]（须 > 0）。
// 输出：tau_friction_out - 摩擦补偿前馈力矩 [N·m]（方向与运动方向一致）。
template <int JointCount>
void smoothFrictionWithWidth(const JointVecFor<JointCount>& dq, const SmoothFrictionParamsFor<JointCount>& p,
                             double width, JointVecFor<JointCount>& tau_friction_out) {
    for (int i = 0; i < JointCount; ++i) {
        const double v = dq[i];
        // tanh(v/w) 在 |v| >> w 时趋于 ±1，等价于库仑项；零速附近平滑过渡到 0。
        double compensation = p.coulomb_nm[i] * std::tanh(v / width);
        if (p.compensate_viscous) {
            compensation += p.viscous_nms_rad[i] * v;
        }
        compensation *= p.compensation;
        const double limit = p.max_compensation_nm[i];
        if (limit > 0.0) {
            if (compensation > limit) compensation = limit;
            if (compensation < -limit) compensation = -limit;
        }
        tau_friction_out[i] = compensation;
    }
}

// 内置平滑摩擦模型（前馈用）：取 smooth_width_rad_s 作为平滑宽度，适合配合参考速度做前馈补偿。
// 输入：dq - 关节角速度 [rad/s]；user - 指向 SmoothFrictionParamsFor<JointCount> 的上下文指针（须非空）。
// 输出：tau_friction_out - 摩擦补偿前馈力矩 [N·m]。
template <int JointCount>
void smoothFrictionModel(const JointVecFor<JointCount>& dq, void* user,
                         JointVecFor<JointCount>& tau_friction_out) {
    const auto& p = *static_cast<const SmoothFrictionParamsFor<JointCount>*>(user);
    smoothFrictionWithWidth<JointCount>(dq, p, p.smooth_width_rad_s, tau_friction_out);
}

// 内置平滑摩擦模型（观测用）：取 observer_smooth_width_rad_s 作为平滑宽度，
// 适合配合含编码器噪声的实测速度做观测补偿。
// 输入：dq - 关节角速度 [rad/s]；user - 指向 SmoothFrictionParamsFor<JointCount> 的上下文指针（须非空）。
// 输出：tau_friction_out - 摩擦补偿前馈力矩 [N·m]。
template <int JointCount>
void smoothObserverFrictionModel(const JointVecFor<JointCount>& dq, void* user,
                                 JointVecFor<JointCount>& tau_friction_out) {
    const auto& p = *static_cast<const SmoothFrictionParamsFor<JointCount>*>(user);
    smoothFrictionWithWidth<JointCount>(dq, p, p.observer_smooth_width_rad_s, tau_friction_out);
}

// 摩擦前馈所取用的关节速度来源。
enum class FrictionVelocitySource {
    Measured,   // 取输入中的实测关节角速度 dq（含噪声，宜配 smoothObserverFrictionModel）。
    Reference   // 取输入中的参考关节角速度 dq_reference（无噪声，宜配 smoothFrictionModel）。
};

// 阻抗控制器参数（K/D 为 6 维对角元：前 3 轴平移，后 3 轴转动，世界系表达）。
template <int JointCount>
struct ImpedanceParamsFor {
    Vec6 K = Vec6::Zero();                                  // 各方向刚度 [N/m]/[N·m/rad]；须 >= 0。
    Vec6 D = Vec6::Zero();                                  // 各方向阻尼 [N·s/m]/[N·m·s/rad]；须 >= 0。
    JointVecFor<JointCount> torque_limit =                     // 各轴力矩上限 [N·m]；0 表示该轴不限幅。
        JointVecFor<JointCount>::Zero();
    // 弹簧误差上限：位姿误差逐分量钳位后再乘刚度，防止被推远后刚度力无界增长；0 表示不钳位。
    double max_position_error = 0.1;                          // 平移误差上限（每轴）[m]；须 >= 0。
    double max_rotation_error = 0.5;                          // 转动误差上限（每分量）[rad]；须 >= 0。
    // 摩擦前馈模型：内置库仑+粘滞（defaultFrictionModel）、Stribeck（stribeckFrictionModel）、
    // 平滑模型（smoothFrictionModel / smoothObserverFrictionModel）可选，也可替换为自定义函数；
    // 置 nullptr 表示关闭。使用内置模型时，friction_user 应指向对应参数结构
    // （FrictionParamsFor / StribeckParamsFor / SmoothFrictionParamsFor）；
    // 回调与上下文都非空才启用补偿。调用方须保持上下文有效，改参应与控制线程同步。
    FrictionModelFn<JointCount> friction_model = &defaultFrictionModel<JointCount>;
    void* friction_user = nullptr;                            // 调用方拥有的上下文；空表示摩擦补偿为零。
    FrictionParamsFor<JointCount> friction_default_params;    // 可选系数存储，显式传其地址时原对象须保持有效。
    // 摩擦前馈取用的速度来源；仅决定把 dq 还是 dq_reference 传给摩擦回调，平滑宽度由所选模型决定。
    FrictionVelocitySource friction_velocity_source = FrictionVelocitySource::Measured;
    double posture_stiffness = 0.0;                            // 零空间姿态刚度 [N·m/rad]；0 表示关闭。
    JointVecFor<JointCount> posture_target =                   // 零空间姿态目标关节角 [rad]。
        JointVecFor<JointCount>::Zero();
    double dls_lambda = 0.02;                                  // 零空间投影的 DLS 阻尼系数；须 >= 0。
};

// 单拍 update 的返回状态。
enum class ImpedanceStatus {
    Ok,           // 计算成功，tau 有效。
    InvalidInput  // 输入或合成力矩含非有限值，整组关节力矩输出保持原值。
};

// 阻抗控制器单拍输入：参考/当前位姿与旋量、工具雅可比、关节状态与重力补偿力矩。
template <int JointCount>
struct ImpedanceInputFor {
    Pose target_pose;                                       // 目标工具位姿（世界系）[m]/[rad]。
    Pose current_pose;                                      // 当前工具位姿（世界系，FK 结果）[m]/[rad]。
    TwistVec target_twist = TwistVec::Zero();               // 目标工具旋量（世界系）[m/s]/[rad/s]。
    TwistVec current_twist = TwistVec::Zero();              // 当前工具旋量（世界系）[m/s]/[rad/s]。
    ToolJacobianFor<JointCount> J =                         // 当前构型工具雅可比（世界系，6 x N）。
        ToolJacobianFor<JointCount>::Zero();
    JointVecFor<JointCount> q =                             // 当前关节角 [rad]（零空间姿态项用）。
        JointVecFor<JointCount>::Zero();
    JointVecFor<JointCount> dq =                            // 当前关节角速度 [rad/s]（摩擦前馈用）。
        JointVecFor<JointCount>::Zero();
    JointVecFor<JointCount> dq_reference =                  // 参考关节角速度 [rad/s]（摩擦前馈取 Reference 时使用）。
        JointVecFor<JointCount>::Zero();
    JointVecFor<JointCount> gravity_nm =                    // 重力补偿力矩 [N·m]（由模型/标定给出）。
        JointVecFor<JointCount>::Zero();
};

// 6 维各向异性阻抗控制器（按轴数模板化）。参数经构造或 setParams 设置，update 无内部状态。
template <int JointCount>
class ImpedanceControllerFor {
    static_assert(JointCount > 0, "JointCount must be positive");

public:
    // 功能：构造并校验参数。
    // 输入：params - K/D、力矩限幅、摩擦模型、零空间姿态项与 DLS 阻尼。
    // 输出：可用的控制器；参数非法时抛出 std::invalid_argument。
    explicit ImpedanceControllerFor(const ImpedanceParamsFor<JointCount>& params)
        : params_(params) {
        validate(params_);
    }

    // 功能：在线替换参数（校验规则同构造）。
    // 输入：params - 新参数。
    // 输出：无；非法时抛出 std::invalid_argument（原参数不变）。
    void setParams(const ImpedanceParamsFor<JointCount>& params) {
        validate(params);
        params_ = params;
    }

    // 功能：单拍计算关节指令力矩：
    //   tau = Jᵀ·(K·clamp(e) + D·ė) + τ_gravity + τ_friction + N·(k_posture·(q_posture − q))，随后按轴上力矩限幅。
    //   其中 e = [目标位置 − 当前位置; 目标姿态 × 当前姿态ᵀ 的轴角]，按 max_position_error / max_rotation_error
    //   逐分量钳位（0 表示不钳位）；ė = 目标旋量 − 当前旋量；
    //   τ_friction 的输入速度由 friction_velocity_source 在 dq 与 dq_reference 之间选择；
    //   N = I − J⁺J（J⁺ 为 DLS 伪逆，仅 posture_stiffness > 0 时计算）。
    // 输入：in - 参考/当前位姿与旋量、雅可比、关节状态、重力项（均为世界系/关节空间，见类型注释）。
    // 输出：
    //   tau_out - 各轴指令力矩 [N·m]（仅 Ok 时写入；InvalidInput 时保持原值）。
    //   返回值  - ImpedanceStatus。
    ImpedanceStatus update(const ImpedanceInputFor<JointCount>& in,
                           JointVecFor<JointCount>& tau_out) const {
        // 1) 输入合法性检查（位姿矩阵、旋量、雅可比、关节状态与重力项）
        if (!in.target_pose.matrix().allFinite() || !in.current_pose.matrix().allFinite() ||
            !in.target_twist.allFinite() || !in.current_twist.allFinite() || !in.J.allFinite() ||
            !in.q.allFinite() || !in.dq.allFinite() || !in.dq_reference.allFinite() ||
            !in.gravity_nm.allFinite()) {
            return ImpedanceStatus::InvalidInput;
        }

        // 2) 位姿误差：位置差（世界系）+ 姿态轴角（目标 × 当前ᵀ）
        Vec6 error6;
        error6.head<3>() = in.target_pose.translation() - in.current_pose.translation();
        const Eigen::Matrix3d R_err =
            in.target_pose.rotation() * in.current_pose.rotation().transpose();
        error6.tail<3>() = logRot(R_err);
        // 2a) 弹簧误差钳位：逐分量限制到上限，抑制被推远/被卡住后刚度力无界增长（上限为 0 表示关闭）。
        if (params_.max_position_error > 0.0) {
            for (int i = 0; i < 3; ++i) {
                error6[i] = std::clamp(error6[i], -params_.max_position_error, params_.max_position_error);
            }
        }
        if (params_.max_rotation_error > 0.0) {
            for (int i = 3; i < 6; ++i) {
                error6[i] = std::clamp(error6[i], -params_.max_rotation_error, params_.max_rotation_error);
            }
        }

        // 3) 速度误差与广义力：F = K·e + D·ė
        const TwistVec twist_err = in.target_twist - in.current_twist;
        const WrenchVec wrench =
            params_.K.cwiseProduct(error6) + params_.D.cwiseProduct(twist_err);

        // 4) 关节力矩：Jᵀ·F + 重力补偿 + 摩擦前馈（模型可替换；速度来源由 friction_velocity_source 决定）
        JointVecFor<JointCount> tau = in.J.transpose() * wrench + in.gravity_nm;
        if (params_.friction_model != nullptr && params_.friction_user != nullptr) {
            const JointVecFor<JointCount>& friction_dq =
                params_.friction_velocity_source == FrictionVelocitySource::Reference
                    ? in.dq_reference
                    : in.dq;
            JointVecFor<JointCount> tau_friction;
            params_.friction_model(friction_dq, params_.friction_user, tau_friction);
            tau += tau_friction;
        }

        // 5) 可选零空间姿态项：tau += (I − J⁺J)·(k_q·(q_posture − q))，J⁺ 采用 DLS 形式
        if (params_.posture_stiffness > 0.0) {
            using Mat6 = Eigen::Matrix<double, 6, 6>;
            const double lambda2 = params_.dls_lambda * params_.dls_lambda;
            const Mat6 JJt = in.J * in.J.transpose() + lambda2 * Mat6::Identity();
            const Eigen::LDLT<Mat6> ldlt(JJt);
            const Eigen::Matrix<double, JointCount, 6> Jpinv =
                in.J.transpose() * ldlt.solve(Mat6::Identity());
            const JointMatrixFor<JointCount> projector =
                JointMatrixFor<JointCount>::Identity() - Jpinv * in.J;
            tau += projector * (params_.posture_stiffness * (params_.posture_target - in.q));
        }

        // 限幅前检查合成力矩，避免把无穷值裁成有效指令，或把 NaN 写入输出。
        if (!tau.allFinite()) {
            return ImpedanceStatus::InvalidInput;
        }

        // 6) 轴上限幅（0 表示该轴不限幅）
        for (int i = 0; i < JointCount; ++i) {
            const double limit = params_.torque_limit[i];
            if (limit > 0.0) {
                if (tau[i] > limit) tau[i] = limit;
                if (tau[i] < -limit) tau[i] = -limit;
            }
        }

        tau_out = tau;
        return ImpedanceStatus::Ok;
    }

    // 功能：返回当前参数（只读）。
    const ImpedanceParamsFor<JointCount>& params() const { return params_; }

private:
    // 功能：参数合法性校验，非法时抛出 std::invalid_argument。
    static void validate(const ImpedanceParamsFor<JointCount>& params) {
        if (!params.K.allFinite() || !params.D.allFinite() ||
            (params.K.array() < 0.0).any() || (params.D.array() < 0.0).any()) {
            throw std::invalid_argument("Invalid impedance gains (K/D)");
        }
        if (!params.torque_limit.allFinite() || (params.torque_limit.array() < 0.0).any() ||
            !params.posture_target.allFinite()) {
            throw std::invalid_argument("Invalid impedance limits or posture target");
        }
        if (!std::isfinite(params.posture_stiffness) || params.posture_stiffness < 0.0 ||
            !std::isfinite(params.dls_lambda) || params.dls_lambda < 0.0) {
            throw std::invalid_argument("Invalid impedance posture stiffness or DLS damping");
        }
        if (!std::isfinite(params.max_position_error) || params.max_position_error < 0.0 ||
            !std::isfinite(params.max_rotation_error) || params.max_rotation_error < 0.0) {
            throw std::invalid_argument("Invalid impedance spring error limits");
        }
        // 配置时只校验当前启用的内置模型。自定义上下文由调用方解释。
        if (params.friction_user == nullptr) return;
        if (params.friction_model == &defaultFrictionModel<JointCount>) {
            const auto& f = *static_cast<const FrictionParamsFor<JointCount>*>(params.friction_user);
            if (!f.coulomb_nm.allFinite() || (f.coulomb_nm.array() < 0.0).any() ||
                !f.viscous_nms_rad.allFinite() || (f.viscous_nms_rad.array() < 0.0).any()) {
                throw std::invalid_argument("Invalid Coulomb or viscous friction coefficient");
            }
        } else if (params.friction_model == &stribeckFrictionModel<JointCount>) {
            const auto& f = *static_cast<const StribeckParamsFor<JointCount>*>(params.friction_user);
            if (!f.coulomb_nm.allFinite() || (f.coulomb_nm.array() < 0.0).any() ||
                !f.static_nm.allFinite() || (f.static_nm.array() < 0.0).any() ||
                !f.viscous_nms_rad.allFinite() || (f.viscous_nms_rad.array() < 0.0).any() ||
                !f.stribeck_vel_rad_s.allFinite() || (f.stribeck_vel_rad_s.array() <= 0.0).any() ||
                !std::isfinite(f.shape_delta) || f.shape_delta <= 0.0) {
                throw std::invalid_argument("Invalid Stribeck friction parameters");
            }
        } else if (params.friction_model == &smoothFrictionModel<JointCount> ||
                   params.friction_model == &smoothObserverFrictionModel<JointCount>) {
            const auto& f = *static_cast<const SmoothFrictionParamsFor<JointCount>*>(params.friction_user);
            if (!f.coulomb_nm.allFinite() || (f.coulomb_nm.array() < 0.0).any() ||
                !f.viscous_nms_rad.allFinite() || (f.viscous_nms_rad.array() < 0.0).any() ||
                !f.max_compensation_nm.allFinite() || (f.max_compensation_nm.array() < 0.0).any() ||
                !std::isfinite(f.compensation) || f.compensation <= 0.0 || f.compensation > 1.0 ||
                !std::isfinite(f.smooth_width_rad_s) || f.smooth_width_rad_s <= 0.0 ||
                !std::isfinite(f.observer_smooth_width_rad_s) || f.observer_smooth_width_rad_s <= 0.0) {
                throw std::invalid_argument("Invalid smooth friction parameters");
            }
        }
    }

    // 功能：旋转矩阵 -> 转动向量（轴角，世界系）；角度趋零时返回零向量。
    static Eigen::Vector3d logRot(const Eigen::Matrix3d& R) {
        const Eigen::AngleAxisd aa(R);
        const double angle = aa.angle();
        if (angle < 1e-12) {
            return Eigen::Vector3d::Zero();
        }
        return angle * aa.axis();
    }

    ImpedanceParamsFor<JointCount> params_;  // 当前生效参数。
};

// 默认六轴阻抗控制器类型别名。
using ImpedanceController = ImpedanceControllerFor<kArmDof>;

}  // namespace arm_ctrl
