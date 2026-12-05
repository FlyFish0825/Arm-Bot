// 多臂安全速度二次规划（QP）求解接口（基于 DAQP）：
// 支持同轴数多臂（MultiArmVelocityQP）与异构轴数多臂（JointGroupVelocityQP），
// 在关节位置/速度硬约束以及调用方提供的软/硬线性约束（如避障、接触限制）下跟踪末端期望旋量。
#ifndef ARM_CTRL_SAFETY_VELOCITY_QP_HPP
#define ARM_CTRL_SAFETY_VELOCITY_QP_HPP

#include "arm_ctrl/ctrl_types.hpp"
#include "arm_ctrl/control/joint_motion_bounds.hpp"

#include <algorithm>
#include <cstddef>
#include <limits>
#include <memory>
#include <optional>
#include <tuple>
#include <utility>

namespace arm_ctrl {

// 单臂速度任务描述结构体（按当前机械臂的关节数 JointCount 实例化）。
template <int JointCount>
struct ArmVelocityTaskFor {
    JointVecFor<JointCount> q = JointVecFor<JointCount>::Zero();        // 当前实测或参考关节角 [rad]，用于计算位置安全速度边界。
    ToolJacobianFor<JointCount> J = ToolJacobianFor<JointCount>::Zero(); // 当前构型下的世界系工具雅可比（6 x JointCount）。
    TwistVec desired_twist = TwistVec::Zero();                           // 期望世界系工具旋量：[线速度 m/s; 角速度 rad/s]。
    bool locked = false;                                                 // 为 true 时锁定该臂：直接强制 dq == known_dq，不自由优化。
    JointVecFor<JointCount> known_dq = JointVecFor<JointCount>::Zero();  // locked 为 true 时指定的已知关节速度 [rad/s]。
    std::optional<JointMotionBoundsFor<JointCount>> motion_bounds;      // 可选单拍加速度、制动约束；默认沿用位置/速度边界。
};

// 默认六轴单臂速度任务类型别名。
using ArmVelocityTask = ArmVelocityTaskFor<kArmDof>;

// 跨全部机械臂的线性不等式速度约束：row · dq >= lower_bound。
template <int TotalJoints>
struct VelocityConstraintFor {
    JointVecFor<TotalJoints> row = JointVecFor<TotalJoints>::Zero();  // 约束行系数向量（按各臂顺序拼接，全零行表示仅约束常数下界）。
    double lower_bound = 0.0;                                         // 不等式下界 [由行系数物理量纲决定]。
    bool soft = true;                                                 // true 表示软约束（允许以松弛量违背）；false 表示硬约束。
};

// 速度 QP 求解返回状态枚举。
enum class VelocityQPStatus {
    Solved,                  // 最优求解成功，所有硬约束与软约束均在容差内满足。
    SoftConstraintViolated,  // 求得可行解（硬约束满足），但至少一条软约束存在超出容差的松弛违背。
    Infeasible,              // 约束冲突不可行（如上下界倒挂或硬约束不可满足）。
    InvalidInput,            // 输入含 NaN/Inf、接触数超容量或数值越界。
    SolverFailure            // 底层 DAQP 求解器异常退出或解未通过后验容差校验。
};

// 速度 QP 求解结果结构体。
template <int TotalJoints>
struct VelocityQPResultFor {
    VelocityQPStatus status = VelocityQPStatus::InvalidInput;        // 本次求解状态码。
    JointVecFor<TotalJoints> dq = JointVecFor<TotalJoints>::Zero();  // 最优拼接关节速度向量（依各臂声明顺序排列）[rad/s]。
    double max_soft_violation = 0.0;                                 // 所有激活软约束中的最大违背残差（>= 0）。
    int solver_code = 0;                                             // 底层 DAQP 原始返回码（用于故障诊断）。
};

namespace detail {

// 传递给 DAQP 后端初始化工作区的原始问题缓冲区指针集（不持有内存所有权）。
struct DaqpProblemBuffers {
    int variables;   // 优化变量总数 n（即总关节数）。
    int rows;        // 附加一般线性不等式行数（即 MaxContacts）。
    double* H;       // 目标函数二次型海森矩阵指针（n x n 行主序）。
    double* f;       // 目标函数一次项向量指针（长度为 n）。
    double* A;       // 一般线性约束矩阵指针（rows x n 行主序）。
    double* lower;   // 变量与约束的统一下界数组指针（长度为 variables + rows）。
    double* upper;   // 变量与约束的统一上界数组指针（长度为 variables + rows）。
    int* sense;      // 约束类型标志数组指针（如软约束掩码，长度为 variables + rows）。
};

// DAQP 工作区生命周期与更新求解封装（通过 PIMPL 隔离 DAQP C 头文件）。
// 初始化后运行期无堆内存分配；非线程安全。
class DaqpWorkspace {
public:
    DaqpWorkspace();
    ~DaqpWorkspace();

    // 功能：返回 DAQP 定义的无穷大常量，用于标记无界约束。
    static double infinity();
    // 功能：返回 DAQP 软约束标志掩码（DAQP_SOFT）。
    static int softMask();

    // 功能：根据调用方持有的问题缓冲区内存创建并配置 DAQP 求解工作区。
    // 输入：buffers - 指向宿主对象内部定长缓冲区的指针集合。
    // 输出：无返回值；DAQP setup 失败时抛出 std::runtime_error。
    void initialize(const DaqpProblemBuffers& buffers);

    // 功能：刷新 Hessian/梯度/约束数据并运行一次 DAQP 求解。
    // 输入：无（从 initialize 绑定的宿主缓冲区读取最新数值）。
    // 输出：
    //   dq          - 长度为 variables 的双精度数组指针，写入求得的原始关节速度；
    //   solver_code - 写入 DAQP 原始退出码；
    //   返回值      - 映射后的 VelocityQPStatus（Solved / Infeasible / SolverFailure）。
    VelocityQPStatus solve(double* dq, int& solver_code);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;  // 隐藏 DAQPProblem 与 DAQPWorkspace C 结构体。
};

// 同构多臂内存布局策略：ArmCount 条臂，每条臂均为 JointCount 轴。
template <int ArmCount, int JointCount>
struct UniformVelocityLayout {
    static_assert(ArmCount > 0 && JointCount > 0, "Arm and joint counts must be positive");
    static_assert(static_cast<long long>(ArmCount) * JointCount <= std::numeric_limits<int>::max(),
                  "Total joint count exceeds solver dimensions");
    static constexpr int kArms = ArmCount;                                      // 机械臂数量。
    static constexpr int kJoints = ArmCount * JointCount;                       // 总关节变量数。
    using Limits = std::array<JointLimitsFor<JointCount>, ArmCount>;            // 各臂限位数组类型。
    using Tasks = std::array<ArmVelocityTaskFor<JointCount>, ArmCount>;         // 各臂任务数组类型。
    // 返回第 arm 条臂的关节数。
    static constexpr int count(std::size_t) { return JointCount; }
    // 返回第 arm 条臂在拼接向量中的起始下标偏移。
    static constexpr int offset(std::size_t arm) { return static_cast<int>(arm) * JointCount; }
};

// 异构多臂内存布局策略：各臂可拥有不同的关节自由度数（由变长非类型模板参数 JointCounts... 指定）。
template <int... JointCounts>
struct MixedVelocityLayout {
    static_assert(sizeof...(JointCounts) > 0 && ((JointCounts > 0) && ...),
                  "At least one arm with a positive joint count is required");
    static constexpr std::size_t kArms = sizeof...(JointCounts);                // 机械臂数量。
    static constexpr long long kTotal = (0LL + ... + JointCounts);
    static_assert(kTotal <= std::numeric_limits<int>::max(), "Total joint count exceeds solver dimensions");
    static constexpr int kJoints = static_cast<int>(kTotal);                    // 全部臂的总关节变量数。
    static constexpr std::array<int, kArms> counts{JointCounts...};             // 各臂关节数编译期查找表。
    using Limits = std::tuple<JointLimitsFor<JointCounts>...>;                  // 各臂限位元组类型。
    using Tasks = std::tuple<ArmVelocityTaskFor<JointCounts>...>;               // 各臂任务元组类型。
    // 返回第 arm 条臂的关节数。
    static constexpr int count(std::size_t arm) { return counts[arm]; }
    // 返回第 arm 条臂在拼接向量中的起始下标偏移（前面所有臂关节数之和）。
    static constexpr int offset(std::size_t arm) {
        int result = 0;
        for (std::size_t i = 0; i < arm; ++i) {
            result += counts[i];
        }
        return result;
    }
};

// 速度 QP 单次求解输入结构体模板（结合布局 Layout 与最大接触/附加约束容量 MaxContacts）。
template <typename Layout, int MaxContacts>
struct VelocityQPInputForLayout {
    typename Layout::Tasks arms;                                                // 各臂的关节状态、雅可比与期望旋量任务。
    std::array<VelocityConstraintFor<Layout::kJoints>, MaxContacts> contacts;   // 预分配容量的附加线性不等式约束数组。
    std::size_t contact_count = 0;                                              // 本拍实际激活的附加约束条数（须 <= MaxContacts）。
};

// 通用多臂速度 QP 求解器模板类：
// 初始化后固定关节数与约束槽容量，在所属控制线程内反复调用 solve() 零堆分配求解。
template <typename Layout, int MaxContacts>
class VelocityQPForLayout {
    static constexpr int kVariables = Layout::kJoints;
    static_assert(MaxContacts >= 0 && MaxContacts <= std::numeric_limits<int>::max() - kVariables,
                  "MaxContacts must be non-negative and fit in the solver dimension");
    static constexpr int kBoundCount = kVariables + MaxContacts;

public:
    using Limits = typename Layout::Limits;                        // 各臂关节限位集合类型。
    using Input = VelocityQPInputForLayout<Layout, MaxContacts>;   // 求解输入类型。
    using Result = VelocityQPResultFor<kVariables>;                // 求解输出类型。

    // 功能：构造指定控制周期与各臂物理限位的速度 QP 求解器，并一次性初始化 DAQP 工作区。
    // 输入：dt_s - 控制周期 [s]（须 > 0）；limits - 各臂关节位置上下限与最大速度约束。
    // 输出：构造完成的求解器；周期或限位参数非法时抛出 std::invalid_argument。
    VelocityQPForLayout(double dt_s, const Limits& limits);

    // 功能：组装全部机械臂任务二次目标（最小化 ||J*dq - desired_twist||² + ε||dq||²）与硬/软不等式约束并求解最优关节速度。
    // 输入：input - 本拍各臂任务、锁定标志及最多 MaxContacts 条线性约束。
    // 输出：VelocityQPResultFor（含状态码、拼接关节速度 dq [rad/s]、最大软约束违背量与求解器码）。
    Result solve(const Input& input) { return solveImpl(input, false); }

    // 功能：求本拍最小关节速度制动参考；每条臂须提供 motion_bounds 及同步的上一拍速度。
    // 输入：沿用当前全部位置、制动能力、锁定臂和碰撞约束；禁止反向或增加单轴速度幅值。
    // 输出：同 solve；缺少制动能力返回 InvalidInput，约束冲突返回 Infeasible。
    Result solveBrake(const Input& input) {
        auto result = solveImpl(input, true);
        if (result.status != VelocityQPStatus::Solved) return result;
        // 若硬约束要求所有运动轴保持原速，则这拍没有可执行的减速动作。
        // 使用与 DAQP 后验检查相同的速度容差，避免把数值抖动当成有效制动。
        constexpr double tolerance = 2e-6;
        bool moving = false, decelerating = false;
        int index = 0;
        // 检查单臂：以其上拍速度 [rad/s] 和当前盒约束分辨实际减速，累计到整个关节组。
        const auto check = [&](const auto& arm) {
            for (double previous : arm.motion_bounds->previous_dq) {
                const double speed = std::abs(result.dq[index]);
                const double nearest = std::clamp(0.0, lower_[index], upper_[index]);
                // 低加速度、短周期时，单拍可用减速量本身就可能小于求解容差。
                const double threshold = std::max(32 * std::numeric_limits<double>::epsilon() * std::abs(previous),
                    std::min(tolerance, 0.5 * std::abs(previous - nearest)));
                moving |= std::abs(previous) > tolerance;
                decelerating |= speed <= tolerance && std::abs(previous) > tolerance;
                decelerating |= std::abs(previous) - speed > threshold;
                ++index;
            }
        };
        std::apply([&](const auto&... arms) { (check(arms), ...); }, input.arms);
        if (moving && !decelerating) {
            result.status = VelocityQPStatus::Infeasible;
            result.dq.setZero();
        }
        return result;
    }

    // 功能：在编译期查询第 Arm 条臂的关节自由度数。
    template <std::size_t Arm>
    static constexpr int jointCount() {
        static_assert(Arm < Layout::kArms, "Arm index is out of range");
        return Layout::count(Arm);
    }

    // 功能：在编译期查询第 Arm 条臂在拼接输出向量 dq 中的起始下标偏移。
    template <std::size_t Arm>
    static constexpr int jointOffset() {
        static_assert(Arm < Layout::kArms, "Arm index is out of range");
        return Layout::offset(Arm);
    }

private:
    // 功能：按制动标志选取目标函数，复用同一套约束装配、求解及后验检查。输入输出同公开入口。
    Result solveImpl(const Input& input, bool braking);
    // 功能：校验并填入第 Arm 条臂的 Hessian 块、梯度向量与位置/速度硬边界。
    // 输入：input - QP 输入；result - 若发现边界冲突将写入 Infeasible 状态。
    // 输出：输入合法且可行返回 true，否则返回 false。
    template <std::size_t Arm>
    bool prepareArm(const Input& input, Result& result, bool braking);

    // 功能：利用编译期索引序列展开依次调用各臂的 prepareArm。
    template <std::size_t... Arms>
    bool prepareArms(const Input& input, Result& result, bool braking, std::index_sequence<Arms...>) {
        return (prepareArm<Arms>(input, result, braking) && ...);
    }

    using Hessian = Eigen::Matrix<double, kVariables, kVariables, Eigen::RowMajor>;       // 行主序二次型矩阵类型。
    using ContactMatrix = Eigen::Matrix<double, MaxContacts, kVariables, Eigen::RowMajor>; // 行主序一般约束矩阵类型。

    double dt_;                                // 控制周期 [s]，用于将位置限位折算为一步速度上/下界。
    Limits limits_;                            // 缓存的各臂位置与速度物理限位。
    Hessian H_ = Hessian::Identity();          // QP 目标函数二次项矩阵（分块对角）。
    JointVecFor<kVariables> f_ = JointVecFor<kVariables>::Zero();  // QP 目标函数一次项向量。
    ContactMatrix A_;                          // 一般线性约束矩阵缓冲区（MaxContacts x kVariables）。
    std::array<double, kBoundCount> lower_;    // 统一变量下界与约束下界缓冲区。
    std::array<double, kBoundCount> upper_;    // 统一变量上界与约束上界缓冲区。
    std::array<int, kBoundCount> sense_{};     // 统一约束类型掩码缓冲区（0 为硬约束，DAQP_SOFT 为软约束）。
    DaqpWorkspace workspace_;                  // 底层 DAQP 工作区。
};

}  // namespace detail

// 各臂轴数相同时的多臂速度 QP 别名（使用 std::array 按下标访问各臂）。
template <int ArmCount, int MaxContacts = kMaxActiveContacts, int JointCount = kArmDof>
using MultiArmVelocityQP = detail::VelocityQPForLayout<detail::UniformVelocityLayout<ArmCount, JointCount>, MaxContacts>;

// 各臂轴数不同时的联合速度 QP 别名（limits 与 input.arms 按顺序使用 std::tuple）。
template <int MaxContacts, int... JointCounts>
using JointGroupVelocityQP = detail::VelocityQPForLayout<detail::MixedVelocityLayout<JointCounts...>, MaxContacts>;

// 同构多臂线性约束类型别名。
template <int ArmCount, int JointCount = kArmDof>
using ArmVelocityConstraint = VelocityConstraintFor<ArmCount * JointCount>;

// 同构多臂速度 QP 输入与结果类型别名。
template <int ArmCount, int MaxContacts = kMaxActiveContacts, int JointCount = kArmDof>
using ArmVelocityQPInput = typename MultiArmVelocityQP<ArmCount, MaxContacts, JointCount>::Input;

template <int ArmCount, int JointCount = kArmDof>
using ArmVelocityQPResult = VelocityQPResultFor<ArmCount * JointCount>;

// 旧版双臂六轴兼容类型别名。
using SafetyVelocityQP = MultiArmVelocityQP<kNumArms>;
using DualArmQPInput = SafetyVelocityQP::Input;
using VelocityQPResult = SafetyVelocityQP::Result;
using VelocityConstraint = ArmVelocityConstraint<kNumArms>;

}  // namespace arm_ctrl

#ifndef ARM_CTRL_DETAIL_SAFETY_VELOCITY_QP_IMPL_HPP
#include "arm_ctrl/control/detail/safety_velocity_qp_impl.hpp"
#endif

#endif  // ARM_CTRL_SAFETY_VELOCITY_QP_HPP
