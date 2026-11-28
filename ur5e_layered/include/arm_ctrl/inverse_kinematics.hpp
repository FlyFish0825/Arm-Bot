#ifndef ARM_CTRL_INVERSE_KINEMATICS_HPP
#define ARM_CTRL_INVERSE_KINEMATICS_HPP

#include "arm_ctrl/robot_model.hpp"

#include <random>

namespace arm_ctrl {

enum class IKMode { FixedDLS, AdaptiveDLS, SelectiveDLS };
enum class IKStatus { Converged, MaxIterations, LineSearchFailed, NumericalFailure, JointLimitViolation };

template <int JointCount>
struct IKParamsFor {
    int max_iter = 200;
    int max_backtrack = 10;
    double pos_tol = 1e-4;        // [m]
    double rot_tol = 1e-3;        // [rad]
    double rot_weight = 0.3;      // [m/rad]
    double fixed_lambda = 0.02;
    double sigma_threshold = 0.05;
    double lambda_max = 0.03;
    double max_step = 0.2;        // [rad] 每轴最大迭代增量。
    int warm_recover_iter = 500;
    int random_seeds = 8;
    JointVecFor<JointCount> select_weight = JointVecFor<JointCount>::Ones();
};

using IKParams = IKParamsFor<kArmDof>;

// 单初值求解以世界系工具位姿容差判断成功。
template <int JointCount>
IKStatus inverseKinematics(const RobotModelFor<JointCount>& model, const Pose& target_world,
                           const typename RobotModelFor<JointCount>::Vector& q_init,
                           typename RobotModelFor<JointCount>::Vector& q_result,
                           IKMode mode = IKMode::FixedDLS, const IKParamsFor<JointCount>& params = {});

// 多初值求解的成功出口检查所有轴的位置限位。失败的最后迭代值用于诊断。
template <int JointCount>
IKStatus inverseKinematicsMultiStart(const RobotModelFor<JointCount>& model, const Pose& target_world,
                                     const typename RobotModelFor<JointCount>::Vector& q_warm,
                                     const typename RobotModelFor<JointCount>::Vector& q_current,
                                     typename RobotModelFor<JointCount>::Vector& q_result,
                                     std::mt19937& rng, IKMode mode = IKMode::FixedDLS,
                                     const IKParamsFor<JointCount>& params = {});

}  // namespace arm_ctrl

#ifndef ARM_CTRL_DETAIL_INVERSE_KINEMATICS_IMPL_HPP
#include "arm_ctrl/detail/inverse_kinematics_impl.hpp"
#endif

#endif  // ARM_CTRL_INVERSE_KINEMATICS_HPP
