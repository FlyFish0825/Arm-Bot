#ifndef ARM_CTRL_SAFETY_VELOCITY_QP_HPP
#define ARM_CTRL_SAFETY_VELOCITY_QP_HPP

#include "arm_ctrl/ctrl_types.hpp"

#include <cstddef>
#include <limits>
#include <memory>
#include <tuple>
#include <utility>

namespace arm_ctrl {

template <int JointCount>
struct ArmVelocityTaskFor {
    JointVecFor<JointCount> q = JointVecFor<JointCount>::Zero();  // [rad]
    ToolJacobianFor<JointCount> J = ToolJacobianFor<JointCount>::Zero();
    TwistVec desired_twist = TwistVec::Zero();                   // 世界系 [线; 角]
    bool locked = false;
    JointVecFor<JointCount> known_dq = JointVecFor<JointCount>::Zero();  // [rad/s]
};

using ArmVelocityTask = ArmVelocityTaskFor<kArmDof>;

template <int TotalJoints>
struct VelocityConstraintFor {
    JointVecFor<TotalJoints> row = JointVecFor<TotalJoints>::Zero();
    double lower_bound = 0.0;  // row.dot(dq) >= lower_bound。
    bool soft = true;
};

enum class VelocityQPStatus { Solved, SoftConstraintViolated, Infeasible, InvalidInput, SolverFailure };

template <int TotalJoints>
struct VelocityQPResultFor {
    VelocityQPStatus status = VelocityQPStatus::InvalidInput;
    JointVecFor<TotalJoints> dq = JointVecFor<TotalJoints>::Zero();  // 依各臂顺序拼接 [rad/s]。
    double max_soft_violation = 0.0;
    int solver_code = 0;
};

namespace detail {

struct DaqpProblemBuffers {
    int variables;
    int rows;
    double* H;
    double* f;
    double* A;
    double* lower;
    double* upper;
    int* sense;
};

class DaqpWorkspace {
public:
    DaqpWorkspace();
    ~DaqpWorkspace();

    static double infinity();
    static int softMask();
    void initialize(const DaqpProblemBuffers& buffers);
    VelocityQPStatus solve(double* dq, int& solver_code);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

template <int ArmCount, int JointCount>
struct UniformVelocityLayout {
    static_assert(ArmCount > 0 && JointCount > 0, "Arm and joint counts must be positive");
    static_assert(static_cast<long long>(ArmCount) * JointCount <= std::numeric_limits<int>::max(),
                  "Total joint count exceeds solver dimensions");
    static constexpr int kArms = ArmCount;
    static constexpr int kJoints = ArmCount * JointCount;
    using Limits = std::array<JointLimitsFor<JointCount>, ArmCount>;
    using Tasks = std::array<ArmVelocityTaskFor<JointCount>, ArmCount>;
    static constexpr int count(std::size_t) { return JointCount; }
    static constexpr int offset(std::size_t arm) { return static_cast<int>(arm) * JointCount; }
};

template <int... JointCounts>
struct MixedVelocityLayout {
    static_assert(sizeof...(JointCounts) > 0 && ((JointCounts > 0) && ...),
                  "At least one arm with a positive joint count is required");
    static constexpr std::size_t kArms = sizeof...(JointCounts);
    static constexpr long long kTotal = (0LL + ... + JointCounts);
    static_assert(kTotal <= std::numeric_limits<int>::max(), "Total joint count exceeds solver dimensions");
    static constexpr int kJoints = static_cast<int>(kTotal);
    static constexpr std::array<int, kArms> counts{JointCounts...};
    using Limits = std::tuple<JointLimitsFor<JointCounts>...>;
    using Tasks = std::tuple<ArmVelocityTaskFor<JointCounts>...>;
    static constexpr int count(std::size_t arm) { return counts[arm]; }
    static constexpr int offset(std::size_t arm) {
        int result = 0;
        for (std::size_t i = 0; i < arm; ++i) {
            result += counts[i];
        }
        return result;
    }
};

template <typename Layout, int MaxContacts>
struct VelocityQPInputForLayout {
    typename Layout::Tasks arms;
    std::array<VelocityConstraintFor<Layout::kJoints>, MaxContacts> contacts;
    std::size_t contact_count = 0;
};

// 初始化后固定关节数和容量，由所属控制线程复用。
template <typename Layout, int MaxContacts>
class VelocityQPForLayout {
    static constexpr int kVariables = Layout::kJoints;
    static_assert(MaxContacts >= 0 && MaxContacts <= std::numeric_limits<int>::max() - kVariables,
                  "MaxContacts must be non-negative and fit in the solver dimension");
    static constexpr int kBoundCount = kVariables + MaxContacts;

public:
    using Limits = typename Layout::Limits;
    using Input = VelocityQPInputForLayout<Layout, MaxContacts>;
    using Result = VelocityQPResultFor<kVariables>;

    VelocityQPForLayout(double dt_s, const Limits& limits);
    Result solve(const Input& input);

    template <std::size_t Arm>
    static constexpr int jointCount() {
        static_assert(Arm < Layout::kArms, "Arm index is out of range");
        return Layout::count(Arm);
    }

    template <std::size_t Arm>
    static constexpr int jointOffset() {
        static_assert(Arm < Layout::kArms, "Arm index is out of range");
        return Layout::offset(Arm);
    }

private:
    template <std::size_t Arm>
    bool prepareArm(const Input& input, Result& result);

    template <std::size_t... Arms>
    bool prepareArms(const Input& input, Result& result, std::index_sequence<Arms...>) {
        return (prepareArm<Arms>(input, result) && ...);
    }

    using Hessian = Eigen::Matrix<double, kVariables, kVariables, Eigen::RowMajor>;
    using ContactMatrix = Eigen::Matrix<double, MaxContacts, kVariables, Eigen::RowMajor>;

    double dt_;
    Limits limits_;
    Hessian H_ = Hessian::Identity();
    JointVecFor<kVariables> f_ = JointVecFor<kVariables>::Zero();
    ContactMatrix A_;
    std::array<double, kBoundCount> lower_;
    std::array<double, kBoundCount> upper_;
    std::array<int, kBoundCount> sense_{};
    DaqpWorkspace workspace_;
};

}  // namespace detail

// 各臂轴数相同时，用数组按下标访问。
template <int ArmCount, int MaxContacts = kMaxActiveContacts, int JointCount = kArmDof>
using MultiArmVelocityQP = detail::VelocityQPForLayout<detail::UniformVelocityLayout<ArmCount, JointCount>, MaxContacts>;

// 各臂可以有不同轴数，limits 与 input.arms 按顺序使用 std::tuple。
template <int MaxContacts, int... JointCounts>
using JointGroupVelocityQP = detail::VelocityQPForLayout<detail::MixedVelocityLayout<JointCounts...>, MaxContacts>;

template <int ArmCount, int JointCount = kArmDof>
using ArmVelocityConstraint = VelocityConstraintFor<ArmCount * JointCount>;

template <int ArmCount, int MaxContacts = kMaxActiveContacts, int JointCount = kArmDof>
using ArmVelocityQPInput = typename MultiArmVelocityQP<ArmCount, MaxContacts, JointCount>::Input;

template <int ArmCount, int JointCount = kArmDof>
using ArmVelocityQPResult = VelocityQPResultFor<ArmCount * JointCount>;

// 旧双臂六轴源码入口。
using SafetyVelocityQP = MultiArmVelocityQP<kNumArms>;
using DualArmQPInput = SafetyVelocityQP::Input;
using VelocityQPResult = SafetyVelocityQP::Result;
using VelocityConstraint = ArmVelocityConstraint<kNumArms>;

}  // namespace arm_ctrl

#ifndef ARM_CTRL_DETAIL_SAFETY_VELOCITY_QP_IMPL_HPP
#include "arm_ctrl/detail/safety_velocity_qp_impl.hpp"
#endif

#endif  // ARM_CTRL_SAFETY_VELOCITY_QP_HPP
