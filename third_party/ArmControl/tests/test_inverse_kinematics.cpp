// ArmControl 逆运动学（IK）单元测试：覆盖三种 DLS 模式、腕部奇异、多初值限位/恢复/随机池及时间预算超时保护。
#include "arm_ctrl/kinematics/inverse_kinematics.hpp"
#include "arm_ctrl/model/robot_model.hpp"
#include "test_support.hpp"

#include <array>
#include <limits>

using namespace arm_ctrl;

namespace {

// 功能：校验 IK 求解结果的正运动学位姿是否同时满足位置与姿态容差。
// 输入：model - 机械臂模型；target - 期望位姿；result - IK 解向量 [rad]；params - 含容差的 IK 参数。
// 输出：无（不满足容差时由 require 触发断言失败）。
void verifyPose(const RobotModel& model, const Pose& target, const JointVec& result,
                const IKParams& params) {
    const auto actual = model.kinematics(result).T_world_tool;
    require((actual.translation() - target.translation()).norm() < params.pos_tol,
            "IK position exceeds tolerance");
    require(Eigen::AngleAxisd(target.linear() * actual.linear().transpose()).angle() < params.rot_tol,
            "IK orientation exceeds tolerance");
}

// 功能：校验 IK 求解结果的所有关节角均在模型对称限位 [-angleLimits, angleLimits] 内。
// 输入：model - 机械臂模型；result - 待检查的关节角向量 [rad]。
// 输出：无（越界时由 require 触发断言失败）。
void verifyLimits(const RobotModel& model, const JointVec& result) {
    require((result.array().abs() <= model.angleLimits().array()).all(), "IK returned an out-of-limit joint");
}

}  // namespace

// 功能：运行逆运动学全部回归测试（配合 NoEigenMalloc 检查求解过程无堆内存分配）。
// 输入：无。
// 输出：全部断言通过返回 0，任一失败抛出异常或终止。
int main() {
    ArmParams placement;
    placement.base_pose_in_world.xyz_m = {0.5, -0.13, 0.19};
    const RobotModel model(placement);
    [[maybe_unused]] const NoEigenMalloc guard;  // 启用 Eigen 运行期禁 malloc 检查，确保 IK 实时路径零堆分配。
    const std::array<IKMode, 3> modes{IKMode::FixedDLS, IKMode::AdaptiveDLS, IKMode::SelectiveDLS};
    std::mt19937 sample_rng(23);
    std::uniform_real_distribution<double> position_offset(-0.6, 0.6);
    std::uniform_real_distribution<double> warm_offset(-0.12, 0.12);
    const IKParams defaults;

    // 1. 验证三种 DLS 模式在 24 组随机可达目标附近均能正常收敛。
    for (int sample = 0; sample < 24; ++sample) {
        JointVec q = model.home();
        JointVec perturbation;
        for (int joint = 0; joint < kArmDof; ++joint) {
            q[joint] += position_offset(sample_rng);
            perturbation[joint] = warm_offset(sample_rng);
        }
        const Pose target = model.kinematics(q).T_world_tool;
        for (const auto mode : modes) {
            JointVec result;
            require(inverseKinematics(model, target, q + perturbation, result, mode) == IKStatus::Converged,
                    "a DLS mode failed for a reachable target from a nearby seed");
            verifyPose(model, target, result, defaults);
        }
    }

    // 2. 接近腕部奇异姿态，仍须给出有限角度且达到工具位姿容差。
    JointVec singular = model.home();
    singular[4] = 0.0;
    const Pose singular_target = model.kinematics(singular).T_world_tool;
    for (const auto mode : modes) {
        JointVec result;
        const JointVec warm = singular + 0.03 * JointVec::Unit(4);
        require(inverseKinematics(model, singular_target, warm, result, mode) == IKStatus::Converged,
                "a DLS mode failed at the wrist singularity");
        require(result.allFinite(), "singular IK produced non-finite angles");
        verifyPose(model, singular_target, result, defaults);
    }

    // 3. 验证多初值求解：精确暖启动通过、超限解被拒绝、以及 warm_recover_iter 恢复路径。
    std::mt19937 rng(7);
    const JointVec home = model.home();
    const Pose home_target = model.kinematics(home).T_world_tool;
    JointVec result;
    require(inverseKinematicsMultiStart(model, home_target, home, home, result, rng) == IKStatus::Converged,
            "valid exact warm start was rejected");
    verifyLimits(model, result);

    IKParams no_pool;
    no_pool.random_seeds = 0;
    JointVec illegal = home;
    illegal[2] = 3.35;  // 构造超出 UR5e 关节限位的构型。
    const Pose illegal_target = model.kinematics(illegal).T_world_tool;
    require(inverseKinematicsMultiStart(model, illegal_target, illegal, home, result, rng,
                                      IKMode::FixedDLS, no_pool) == IKStatus::JointLimitViolation,
            "warm start incorrectly reports an over-limit solution as converged");

    IKParams recover = no_pool;
    recover.max_iter = 0;  // 迫使首次尝试以 MaxIterations 退出从而进入 warm_recover_iter 路径。
    const JointVec legal_seed = home + 0.05 * JointVec::Unit(2);
    require(inverseKinematicsMultiStart(model, home_target, legal_seed, home, result, rng,
                                      IKMode::FixedDLS, recover) == IKStatus::Converged,
            "the recovery path failed to accept a valid solution");
    verifyPose(model, home_target, result, recover);
    verifyLimits(model, result);

    const JointVec illegal_seed = illegal - 0.04 * JointVec::Unit(2);
    require(inverseKinematicsMultiStart(model, illegal_target, illegal_seed, home, result, rng,
                                      IKMode::FixedDLS, recover) == IKStatus::JointLimitViolation,
            "the recovery path accepted an over-limit solution");

    // 4. 从第一个随机种子构造目标，可确定性测试暖启动超限后进入随机池并找到等效合法解。
    std::mt19937 seed_rng(37);
    std::uniform_real_distribution<double> distribution(-1.0, 1.0);
    JointVec sampled;
    for (int i = 0; i < kArmDof; ++i) {
        sampled[i] = distribution(seed_rng) * model.angleLimits()[i];
    }
    constexpr double two_turns = 12.566370614359172;
    const JointVec equivalent_illegal = sampled + two_turns * JointVec::Unit(0);
    const Pose pool_target = model.kinematics(sampled).T_world_tool;
    rng.seed(37);
    IKParams pool = no_pool;
    pool.random_seeds = 1;
    require(inverseKinematicsMultiStart(model, pool_target, equivalent_illegal, sampled, result, rng,
                                      IKMode::FixedDLS, pool) == IKStatus::Converged,
            "a legal random restart failed to replace an illegal warm start");
    verifyPose(model, pool_target, result, pool);
    verifyLimits(model, result);

    // 5. 验证不可达位姿不报收敛，并测试单/多初值时间预算超时恢复与输入输出别名安全。
    Pose unreachable = home_target;
    unreachable.translation().x() += 4.0;
    require(inverseKinematicsMultiStart(model, unreachable, home, home, result, rng,
                                      IKMode::FixedDLS, no_pool) != IKStatus::Converged,
            "an unreachable pose was reported as converged");

    IKParams expired_budget;
    expired_budget.enforce_limits = true;
    expired_budget.time_budget_us = 1e-9;  // 小于 steady_clock 单个计时粒度，确保立即触发超时。
    result = illegal;
    require(inverseKinematics(model, unreachable, result, result, IKMode::FixedDLS,
                              expired_budget) == IKStatus::TimeBudgetExceeded,
            "single-start IK did not report timeout");
    require(result == illegal, "single-start timeout did not preserve the aliased input");

    const auto rng_before_timeout = rng;
    result = legal_seed;
    require(inverseKinematicsMultiStart(model, unreachable, result, home, result, rng,
                                        IKMode::FixedDLS, expired_budget) == IKStatus::TimeBudgetExceeded,
            "multi-start IK did not report timeout");
    require(result == legal_seed, "multi-start timeout did not preserve the warm start");
    require(rng == rng_before_timeout, "multi-start IK sampled seeds after timing out");

    // 6. 验证含 NaN 的非有限输入触发 NumericalFailure。
    JointVec invalid = home;
    invalid[0] = std::numeric_limits<double>::quiet_NaN();
    require(inverseKinematics(model, home_target, invalid, result) == IKStatus::NumericalFailure,
            "non-finite seed was not rejected");
    return 0;
}
