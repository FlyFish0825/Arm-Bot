// 差分逆运动学（速度级 IK）公共接口：
// 由参考构型的工具位姿误差与期望工具旋量直接求本拍关节速度，供高频柔顺控制（导纳/阻抗/直线跟踪）使用，
// 与迭代式 IK（inverse_kinematics.hpp）分工：后者解决大范围目标位姿，本模块解决连续小幅运动的逐拍速度。
// 设计约束：纯函数式求解，无内部状态、不依赖模型后端，FK/雅可比由调用方按拍提供；
//           运行期零堆分配（定长 Eigen 运算）；一个实例只由一条控制线程使用。
// 坐标系与单位：世界系；位置 [m]、姿态转动向量 [rad]、线速度 [m/s]、角速度 [rad/s]、关节角 [rad]、关节速度 [rad/s]。
// 参考状态同步：调用方每拍用 q_ref += dq * dt 推进参考关节角，并重新计算 FK 与雅可比后再求解本拍。
#pragma once

#include "arm_ctrl/ctrl_types.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace arm_ctrl {

// 差分逆运动学求解参数（按关节数 JointCount 实例化）。
// 求解式：dq = Jᵀ(JJᵀ + λ²I)⁻¹·(V_d + [pos_gain·e_p; rot_gain·e_r])，随后做统一速度缩放。
template <int JointCount>
struct DifferentialIKParamsFor {
    double pos_gain = 5.0;   // 位置误差增益 [1/s]；须 >= 0。
    double rot_gain = 5.0;   // 姿态误差增益 [1/s]；须 >= 0。
    double fixed_lambda = 0.02;  // DLS 阻尼系数 λ；须 >= 0。增大更稳但跟踪更慢。
    // 各轴速度上限 [rad/s]；须全部 > 0。超限时对整组关节速度统一缩放，保持末端瞬时运动方向。
    JointVecFor<JointCount> max_velocity = JointVecFor<JointCount>::Constant(1.0);
    // 是否按制动距离公式 v_max = sqrt(2·a·d_remain) 进一步收紧各轴速度上限。
    bool use_position_braking = false;
    JointVecFor<JointCount> position_min =      // 各轴位置下限 [rad]（仅制动距离用）。
        JointVecFor<JointCount>::Zero();
    JointVecFor<JointCount> position_max =      // 各轴位置上限 [rad]（仅制动距离用）。
        JointVecFor<JointCount>::Zero();
    double brake_acceleration = 0.0;            // 制动加速度 [rad/s²]；启用制动距离时须 > 0。
    double posture_gain = 0.0;                  // 零空间姿态增益 [1/s]；0 表示关闭零空间项。
    JointVecFor<JointCount> posture_target =    // 零空间姿态目标关节角 [rad]。
        JointVecFor<JointCount>::Zero();
    double sigma_threshold = 0.05;              // 近奇异诊断阈值（最小奇异值）；须 >= 0。
    bool compute_sigma_min = false;             // 是否计算最小奇异值（额外一次 6x6 特征分解）。
};

// 差分逆运动学单拍输入：全部为参考构型 q_ref 对应的世界系量，由调用方按拍提供。
template <int JointCount>
struct DifferentialIKInputFor {
    Pose target_pose;                            // 期望工具位姿 X_d（世界系）[m]/[rad]。
    Pose current_pose;                           // 参考构型工具位姿 FK(q_ref)（世界系）[m]/[rad]。
    TwistVec desired_twist = TwistVec::Zero();   // 期望工具旋量 V_d（世界系）[m/s]/[rad/s]。
    ToolJacobianFor<JointCount> J =              // 参考构型工具雅可比（世界系，6 x JointCount）。
        ToolJacobianFor<JointCount>::Zero();
    JointVecFor<JointCount> q =                  // 参考关节角 q_ref [rad]（制动距离与零空间项用）。
        JointVecFor<JointCount>::Zero();
};

// 差分逆运动学单拍输出：关节速度与本拍诊断标志。
template <int JointCount>
struct DifferentialIKResultFor {
    JointVecFor<JointCount> dq = JointVecFor<JointCount>::Zero();  // 本拍关节速度 [rad/s]。
    // 实际可达工具旋量 J·dq（世界系）[m/s]/[rad/s]；缩放后的真实任务速度，供导纳回拉等下游使用。
    TwistVec achieved_twist = TwistVec::Zero();
    double scale = 1.0;            // 统一速度缩放系数 s ∈ [0, 1]；1 表示未缩放。
    double sigma_min = 0.0;        // 最小奇异值；未启用 compute_sigma_min 时恒为 0。
    bool velocity_limited = false;  // 本拍因 max_velocity 触发缩放。
    bool position_limited = false;  // 本拍因制动距离/位置限位触发缩放。
    bool near_singular = false;     // sigma_min 低于 sigma_threshold（仅启用诊断时可能为 true）。
    bool posture_active = false;    // 零空间姿态项本拍生效。
};

// 差分逆运动学求解结束状态枚举。
enum class DifferentialIKStatus {
    Ok,                // 求解成功，result 已写入。
    NumericalFailure,  // 线性分解失败或结果含非有限值，result 不写入。
    InvalidInput       // 输入含非有限值，result 不写入。
};

// 差分逆运动学求解器（按轴数模板化）；参数经构造或 setParams 设置，solve 为无状态纯计算。
template <int JointCount>
class DifferentialIKFor {
    static_assert(JointCount > 0, "JointCount must be positive");

public:
    // 功能：构造并校验参数。
    // 输入：params - 误差增益、DLS 阻尼、速度上限、制动距离与零空间姿态配置。
    // 输出：可用的求解器；参数非法时抛出 std::invalid_argument。
    explicit DifferentialIKFor(const DifferentialIKParamsFor<JointCount>& params) : params_(params) {
        validate(params_);
    }

    // 功能：在线替换参数（校验规则同构造）。
    // 输入：params - 新参数。
    // 输出：无；非法时抛出 std::invalid_argument（原参数不变）。
    void setParams(const DifferentialIKParamsFor<JointCount>& params) {
        validate(params);
        params_ = params;
    }

    // 功能：单拍求解关节速度：
    //   dq = Jᵀ(JJᵀ + λ²I)⁻¹·(V_d + [pos_gain·e_p; rot_gain·e_r]) + N·posture_gain·(q_posture − q)，
    //   其中 e_p 为位置误差、e_r 为目标姿态相对当前姿态的转动向量、N = I − J⁺J；
    //   随后按各轴速度上限与制动距离上限做统一缩放 s = min(1, min_i 上限_i / |dq_i|)。
    // 输入：in - 目标/当前工具位姿、期望旋量、参考构型雅可比与参考关节角（见类型注释）。
    // 输出：
    //   result - 成功时写入关节速度、可达旋量、缩放系数与诊断标志；失败时保持原值。
    //   返回值 - DifferentialIKStatus。
    DifferentialIKStatus solve(const DifferentialIKInputFor<JointCount>& in,
                               DifferentialIKResultFor<JointCount>& result) const {
        // 1) 输入合法性检查：位姿、旋量、雅可比与参考关节角必须全部有限。
        if (!in.target_pose.matrix().allFinite() || !in.current_pose.matrix().allFinite() ||
            !in.desired_twist.allFinite() || !in.J.allFinite() || !in.q.allFinite()) {
            return DifferentialIKStatus::InvalidInput;
        }

        // 2) 任务空间速度指令 V = V_d + [pos_gain·e_p; rot_gain·e_r]。
        TwistVec task_twist = in.desired_twist;
        task_twist.head<3>() +=
            params_.pos_gain * (in.target_pose.translation() - in.current_pose.translation());
        const Eigen::Matrix3d R_err =
            in.target_pose.rotation() * in.current_pose.rotation().transpose();
        task_twist.tail<3>() += params_.rot_gain * rotationVector(R_err);

        // 3) DLS 伪逆求解：dq = Jᵀ·(JJᵀ + λ²I)⁻¹·V；任务空间恒为六维，定长矩阵无堆分配。
        using TaskMatrix = Eigen::Matrix<double, kCartesianDof, kCartesianDof>;
        const TaskMatrix JJt = in.J * in.J.transpose();
        const TaskMatrix A = JJt + params_.fixed_lambda * params_.fixed_lambda * TaskMatrix::Identity();
        const Eigen::LDLT<TaskMatrix> ldlt(A);
        if (ldlt.info() != Eigen::Success) {
            return DifferentialIKStatus::NumericalFailure;
        }
        JointVecFor<JointCount> dq = in.J.transpose() * ldlt.solve(task_twist);
        if (!dq.allFinite()) {
            return DifferentialIKStatus::NumericalFailure;
        }

        // 4) 可选零空间姿态项：dq += (I − J⁺J)·posture_gain·(q_posture − q)，不干扰笛卡尔任务。
        //    利用 (I − J⁺J)·z = z − Jᵀ·A⁻¹·(J·z)，只需一次向量求解，不必显式构造 J⁺ 与投影矩阵。
        bool posture_active = false;
        if (params_.posture_gain > 0.0) {
            const JointVecFor<JointCount> posture_step =
                params_.posture_gain * (params_.posture_target - in.q);
            dq += posture_step - in.J.transpose() * ldlt.solve(in.J * posture_step);
            posture_active = true;
            if (!dq.allFinite()) {
                return DifferentialIKStatus::NumericalFailure;
            }
        }

        // 5) 统一速度缩放：分别求速度上限与制动距离上限对应的缩放系数，取较小者。
        //    制动距离按运动方向取剩余行程 d_remain，上限 v_max = sqrt(2·a·d_remain)；
        //    已在限位外（d_remain <= 0）时该轴上限为 0，整组速度被缩到零。
        double scale_velocity = 1.0;
        double scale_braking = 1.0;
        for (int i = 0; i < JointCount; ++i) {
            const double speed = std::abs(dq[i]);
            if (speed <= 0.0) {
                continue;
            }
            scale_velocity = std::min(scale_velocity, params_.max_velocity[i] / speed);
            if (params_.use_position_braking) {
                const double remaining = dq[i] > 0.0 ? params_.position_max[i] - in.q[i]
                                                     : in.q[i] - params_.position_min[i];
                const double distance = std::max(remaining, 0.0);
                const double brake_speed =
                    std::sqrt(2.0 * params_.brake_acceleration * distance);
                scale_braking = std::min(scale_braking, brake_speed / speed);
            }
        }
        const double scale = std::min(1.0, std::min(scale_velocity, scale_braking));
        dq *= scale;

        // 6) 可达任务速度与奇异度诊断；特征分解失败时保持 sigma_min 为 0、不置近奇异标志。
        const TwistVec achieved_twist = in.J * dq;
        double sigma_min = 0.0;
        bool near_singular = false;
        if (params_.compute_sigma_min) {
            const Eigen::SelfAdjointEigenSolver<TaskMatrix> eigen(JJt);
            if (eigen.info() == Eigen::Success) {
                // JJᵀ 的特征值即奇异值平方，SelfAdjointEigenSolver 按升序排列。
                sigma_min = std::sqrt(std::max(eigen.eigenvalues()(0), 0.0));
                near_singular = sigma_min < params_.sigma_threshold;
            }
        }
        if (!dq.allFinite() || !achieved_twist.allFinite() || !std::isfinite(scale) ||
            !std::isfinite(sigma_min)) {
            return DifferentialIKStatus::NumericalFailure;
        }

        result.dq = dq;
        result.achieved_twist = achieved_twist;
        result.scale = scale;
        result.sigma_min = sigma_min;
        result.velocity_limited = scale_velocity < 1.0;
        result.position_limited = params_.use_position_braking && scale_braking < 1.0;
        result.near_singular = near_singular;
        result.posture_active = posture_active;
        return DifferentialIKStatus::Ok;
    }

    // 功能：返回当前参数（只读）。
    const DifferentialIKParamsFor<JointCount>& params() const { return params_; }

private:
    // 功能：参数合法性校验，非法时抛出 std::invalid_argument。
    // 输入：params - 待校验参数。
    // 输出：无。
    static void validate(const DifferentialIKParamsFor<JointCount>& params) {
        if (!std::isfinite(params.pos_gain) || params.pos_gain < 0.0 ||
            !std::isfinite(params.rot_gain) || params.rot_gain < 0.0 ||
            !std::isfinite(params.fixed_lambda) || params.fixed_lambda < 0.0 ||
            !std::isfinite(params.posture_gain) || params.posture_gain < 0.0 ||
            !std::isfinite(params.sigma_threshold) || params.sigma_threshold < 0.0) {
            throw std::invalid_argument("Invalid differential IK gains or damping");
        }
        if (!params.max_velocity.allFinite() || (params.max_velocity.array() <= 0.0).any() ||
            !params.posture_target.allFinite()) {
            throw std::invalid_argument("Invalid differential IK velocity limits or posture target");
        }
        if (params.use_position_braking) {
            if (!params.position_min.allFinite() || !params.position_max.allFinite() ||
                (params.position_min.array() >= params.position_max.array()).any() ||
                !std::isfinite(params.brake_acceleration) || params.brake_acceleration <= 0.0) {
                throw std::invalid_argument("Invalid differential IK braking limits");
            }
        }
    }

    // 功能：旋转矩阵 -> 转动向量（轴角，世界系）；转角趋零时返回零向量。
    // 输入：R - 相对旋转矩阵。
    // 输出：对应的转动向量 [rad]。
    static Eigen::Vector3d rotationVector(const Eigen::Matrix3d& R) {
        const Eigen::AngleAxisd aa(R);
        const double angle = aa.angle();
        if (angle < 1e-12) {
            return Eigen::Vector3d::Zero();
        }
        return angle * aa.axis();
    }

    DifferentialIKParamsFor<JointCount> params_;  // 当前生效参数。
};

// 默认六轴差分逆运动学求解器类型别名。
using DifferentialIK = DifferentialIKFor<kArmDof>;

}  // namespace arm_ctrl
