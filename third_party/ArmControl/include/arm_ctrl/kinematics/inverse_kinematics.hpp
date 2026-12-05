// 逆运动学（IK）公共接口：定义阻尼最小二乘（DLS）求解模式、状态码、参数结构体及单/多初值求解函数。
#ifndef ARM_CTRL_INVERSE_KINEMATICS_HPP
#define ARM_CTRL_INVERSE_KINEMATICS_HPP

#include "arm_ctrl/model/robot_model.hpp"

#include <random>

namespace arm_ctrl {

// 阻尼最小二乘（DLS）逆运动学阻尼策略枚举。
enum class IKMode {
    FixedDLS,      // 固定阻尼系数（使用 params.fixed_lambda，通过 LDLT 求解）。
    AdaptiveDLS,   // 自适应阻尼（基于最小奇异值统一计算阻尼，使用 SVD）。
    SelectiveDLS   // 选择性阻尼（按各奇异值独立计算阻尼，使用 SVD）。
};

// 逆运动学求解结束状态枚举。
enum class IKStatus {
    Converged,            // 在容差内成功收敛（多初值接口同时保证满足关节限位）。
    MaxIterations,        // 达到最大迭代次数仍未收敛到设定容差。
    LineSearchFailed,     // 回溯线搜索失败或受限位投影约束导致可行下降方向耗尽。
    NumericalFailure,     // 输入含 NaN/Inf 或线性/奇异值分解出现数值失败。
    JointLimitViolation,  // 收敛但解超出模型对称关节限位（仅多初值管理器返回）。
    TimeBudgetExceeded,   // 单次求解超出 params.time_budget_us 时间预算。
};

// 逆运动学求解器配置参数模板结构体（按关节数 JointCount 实例化）。
template <int JointCount>
struct IKParamsFor {
    int max_iter = 200;               // 外层最大迭代次数。
    int max_backtrack = 10;           // 单步回溯线搜索的最大缩步次数（每次 alpha 减半）。
    double pos_tol = 1e-4;            // 位置收敛容差 [m]。
    double rot_tol = 1e-3;            // 姿态收敛容差（轴角误差模长）[rad]。
    double rot_weight = 0.3;          // 旋转误差相对平移误差的权重 [m/rad]。
    double fixed_lambda = 0.02;       // FixedDLS 模式的固定阻尼因子 λ。
    double sigma_threshold = 0.05;    // 自适应/选择性阻尼触发平滑增阻尼的奇异值阈值。
    double lambda_max = 0.03;         // 奇异值为零时的最大阻尼上限。
    double max_step = 0.2;            // 单次迭代允许的关节最大步长 [rad]（按无穷范数缩放）。
    int warm_recover_iter = 500;      // 多初值中暖启动达到 max_iter 后的额外恢复迭代次数。
    int random_seeds = 8;             // 多初值中暖启动失败后尝试的随机种子个数。
    JointVecFor<JointCount> select_weight = JointVecFor<JointCount>::Ones();  // 多初值选优时与当前角距离的各轴加权系数。
    // 为 true 时迭代解全程投影/夹持在 angleLimits 内（避免收敛到限位外分支）；
    // 为 false 时保持原始 DLS 行为，由调用方（如多初值管理器）自行判定限位。
    bool enforce_limits = false;
    // 整次求解调用的时间预算 [us]，0 表示不限制。多初值的全部尝试共享预算。
    // 超时返回 TimeBudgetExceeded，q_result 恢复为调用时的 q_init 或 q_warm。
    double time_budget_us = 0.0;
};

// 默认 6 轴机械臂的逆运动学参数类型别名。
using IKParams = IKParamsFor<kArmDof>;

// 功能：单初值逆运动学求解（以世界系工具位姿误差落入容差内为成功判据）。
// 输入：
//   model        - 机械臂运动学模型；
//   target_world - 期望世界系工具位姿（平移单位 [m]）；
//   q_init       - 初始迭代关节角（暖启动初值）[rad]；
//   mode         - DLS 阻尼模式（默认 FixedDLS）；
//   params       - IK 求解参数（容差、阻尼、限位投影开关、时间预算等）。
// 输出：
//   q_result     - 求解得到的关节角 [rad]（若超时则恢复为 q_init）；
//   返回值       - IKStatus 收敛或失败状态码。
template <int JointCount>
IKStatus inverseKinematics(const RobotModelFor<JointCount>& model, const Pose& target_world,
                           const typename RobotModelFor<JointCount>::Vector& q_init,
                           typename RobotModelFor<JointCount>::Vector& q_result,
                           IKMode mode = IKMode::FixedDLS, const IKParamsFor<JointCount>& params = {});

// 功能：多初值逆运动学求解器；依次尝试暖启动、暖启动恢复及随机种子池，并在收敛后校验关节位置限位，
//       最终在可行解中选择与 q_current 加权距离最近的解。
// 输入：
//   model        - 机械臂运动学模型；
//   target_world - 期望世界系工具位姿 [m]；
//   q_warm       - 首选暖启动初值 [rad]；
//   q_current    - 当前实际关节角（用于在多个合法随机解中挑选最近构型）[rad]；
//   rng          - 伪随机数生成器（仅在需要采样随机种子时推进状态）；
//   mode         - DLS 阻尼模式；
//   params       - IK 求解参数（随机种子数、恢复迭代数、共享时间预算等）。
// 输出：
//   q_result     - 最优可行关节解 [rad]（超时恢复为 q_warm；其他失败时保留最后迭代值供诊断）；
//   返回值       - IKStatus 状态码（成功时同时确保所有轴满足对称限位）。
template <int JointCount>
IKStatus inverseKinematicsMultiStart(const RobotModelFor<JointCount>& model, const Pose& target_world,
                                     const typename RobotModelFor<JointCount>::Vector& q_warm,
                                     const typename RobotModelFor<JointCount>::Vector& q_current,
                                     typename RobotModelFor<JointCount>::Vector& q_result,
                                     std::mt19937& rng, IKMode mode = IKMode::FixedDLS,
                                     const IKParamsFor<JointCount>& params = {});

}  // namespace arm_ctrl

#ifndef ARM_CTRL_DETAIL_INVERSE_KINEMATICS_IMPL_HPP
#include "arm_ctrl/kinematics/detail/inverse_kinematics_impl.hpp"
#endif

#endif  // ARM_CTRL_INVERSE_KINEMATICS_HPP
