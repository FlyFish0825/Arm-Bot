// 盒约束二次规划逆运动学（QP-IK）公共接口：
// 每步迭代以「高斯-牛顿 + 盒约束 QP」求关节增量，关节位置限位与信赖域步长作为硬约束进入 QP，
// 因此迭代全程的关节解都落在限位内，无需像 DLS 求解器那样「解完再投影/校验」。
// 与 inverse_kinematics.hpp 的 DLS 求解器并列：后者提供多初值与线搜索兜底，本模块提供限位内必然可行的单初值迭代。
// 设计约束：构造时一次性初始化 DAQP 工作区，运行期零堆分配；非线程安全，每条机械臂在所属控制线程中独占一个实例。
// 坐标系与单位：世界系；位置 [m]、姿态转动向量 [rad]、关节角 [rad]。
#pragma once

#include "arm_ctrl/ctrl_types.hpp"
#include "arm_ctrl/detail/daqp_workspace.hpp"
#include "arm_ctrl/kinematics/inverse_kinematics.hpp"  // 复用 detail 位姿误差加权与时间预算工具
#include "arm_ctrl/model/robot_model.hpp"

#include <array>

namespace arm_ctrl {

// QP-IK 求解结束状态枚举。
enum class BoxQPIKStatus {
    Converged,           // 位置与姿态误差同时落入容差。
    MaxIterations,       // 达到最大迭代次数仍未收敛到设定容差（q_result 为最后一次迭代值，仍在限位内）。
    QpInfeasible,        // 初值不在关节限位内，或底层 QP 判定约束不可行。
    QpFailure,           // 底层 QP 求解器异常退出，或解未通过有限性/边界后验校验。
    NumericalFailure,    // 输入含 NaN/Inf。
    TimeBudgetExceeded,  // 超出 params.time_budget_us 时间预算（q_result 恢复为 q_init）。
};

// QP-IK 求解器配置参数模板结构体（按关节数 JointCount 实例化）。
// 每次迭代求解 min 0.5·Δqᵀ(JᵀWJ + damping·I)Δq − step_gain·ΔqᵀJᵀW·e，s.t. 限位∩信赖域盒约束。
template <int JointCount>
struct BoxQPIKParamsFor {
    int max_iter = 64;              // 外层最大迭代次数；须 >= 1。
    double pos_tol = 1e-4;          // 位置收敛容差 [m]；须 > 0。
    double rot_tol = 1e-3;          // 姿态收敛容差（轴角误差模长）[rad]；须 > 0。
    double rot_weight = 0.3;        // 旋转误差相对平移误差的权重 [m/rad]；须 >= 0。
    double damping = 1e-3;          // QP 海森矩阵对角阻尼，保证严格正定；须 > 0。
    double step_gain = 0.8;         // 步长增益，乘在 QP 一次项上；须 > 0。取代线搜索，过大易在非线性强的区域振荡。
    double max_joint_step = 0.08;   // 单步单关节最大位移 [rad]；须 > 0。
    double max_step_norm = 0.12;    // 单步关节位移欧氏范数上限 [rad]；须 > 0。
    double time_budget_us = 0.0;    // 整次求解调用的时间预算 [us]，0 表示不限制；须 >= 0。
};

// 默认六轴机械臂的 QP-IK 参数类型别名。
using BoxQPIKParams = BoxQPIKParamsFor<kArmDof>;

// 盒约束 QP 逆运动学求解器模板类（按轴数实例化）：
// 构造时按关节数初始化 DAQP 工作区，之后可反复调用 solve() 做零堆分配求解。
template <int JointCount>
class BoxQPIKFor {
    static_assert(JointCount > 0, "JointCount must be positive");

public:
    using Vector = JointVecFor<JointCount>;  // 定长关节向量类型。

    // 功能：构造并校验参数，同时按关节数一次性初始化 DAQP 工作区。
    // 输入：params - 迭代次数、容差、阻尼、步长增益、信赖域与时间预算配置。
    // 输出：可用的求解器；参数非法时抛出 std::invalid_argument，工作区初始化失败时抛出 std::runtime_error。
    explicit BoxQPIKFor(const BoxQPIKParamsFor<JointCount>& params = {});

    // 求解器持有绑定到自身缓冲区的 DAQP 工作区，拷贝或移动都会使工作区指针悬空，故显式禁用。
    BoxQPIKFor(const BoxQPIKFor&) = delete;
    BoxQPIKFor& operator=(const BoxQPIKFor&) = delete;

    // 功能：在线替换参数（校验规则同构造，不重新初始化工作区）。
    // 输入：params - 新参数。
    // 输出：无；非法时抛出 std::invalid_argument（原参数不变）。
    void setParams(const BoxQPIKParamsFor<JointCount>& params);

    // 功能：单初值 QP 逆解，从 q_init 出发迭代直到位姿误差落入容差或触发终止条件。
    // 输入：
    //   model        - 机械臂运动学模型（提供 FK、工具雅可比与对称关节限位）；
    //   target_world - 期望世界系工具位姿（平移单位 [m]）；
    //   q_init       - 初始迭代关节角（暖启动初值）[rad]，须落在模型关节限位内。
    // 输出：
    //   q_result     - 求解得到的关节角 [rad]；超时恢复为 q_init，其余情况为最后一次迭代值（恒在限位内）；
    //   返回值       - BoxQPIKStatus 收敛或失败状态码。
    BoxQPIKStatus solve(const RobotModelFor<JointCount>& model, const Pose& target_world,
                        const Vector& q_init, Vector& q_result);

    // 功能：返回当前参数（只读）。
    const BoxQPIKParamsFor<JointCount>& params() const { return params_; }

private:
    // 功能：参数合法性校验，非法时抛出 std::invalid_argument。
    // 输入：params - 待校验参数。
    // 输出：无。
    static void validate(const BoxQPIKParamsFor<JointCount>& params);

    using Hessian = Eigen::Matrix<double, JointCount, JointCount, Eigen::RowMajor>;  // 行主序海森矩阵（DAQP 按行主序读取）。

    BoxQPIKParamsFor<JointCount> params_;   // 当前生效参数。
    Hessian H_ = Hessian::Identity();       // QP 目标函数二次项矩阵 JᵀWJ + damping·I。
    Vector f_ = Vector::Zero();             // QP 目标函数一次项向量 −step_gain·JᵀW·e。
    std::array<double, JointCount> lower_{};  // 本步关节增量下界缓冲区 [rad]。
    std::array<double, JointCount> upper_{};  // 本步关节增量上界缓冲区 [rad]。
    std::array<int, JointCount> sense_{};     // 约束类型掩码缓冲区（全 0 为硬约束）。
    std::array<double, JointCount> a_placeholder_{};  // 一般约束矩阵占位缓冲区（rows = 0 时不被读取）。
    detail::DaqpWorkspace workspace_;        // 底层 DAQP 工作区；须最后声明，确保先于缓冲区析构。
};

// 默认六轴盒约束 QP 逆运动学求解器类型别名。
using BoxQPIK = BoxQPIKFor<kArmDof>;

}  // namespace arm_ctrl

#ifndef ARM_CTRL_DETAIL_BOX_QP_IK_IMPL_HPP
#include "arm_ctrl/kinematics/detail/box_qp_ik_impl.hpp"
#endif
