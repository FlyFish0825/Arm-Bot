// ArmControl 盒约束 QP 逆运动学（QP-IK）单元测试：
// 覆盖可达目标收敛、腕部奇异、冷启动与不可达目标下的限位不变式、时间预算超时恢复、非法输入与非法参数。
#include "arm_ctrl/kinematics/box_qp_ik.hpp"
#include "arm_ctrl/model/robot_model.hpp"
#include "serial_chain_fixture.hpp"
#include "test_support.hpp"

#include <limits>
#include <random>
#include <stdexcept>

using namespace arm_ctrl;

namespace {

// 功能：校验 IK 求解结果的正运动学位姿是否同时满足位置与姿态容差。
// 输入：model - 机械臂模型；target - 期望位姿；result - IK 解向量 [rad]；params - 含容差的 QP-IK 参数。
// 输出：无（不满足容差时由 require 触发断言失败）。
void verifyPose(const RobotModel& model, const Pose& target, const JointVec& result,
                const BoxQPIKParams& params) {
    const auto actual = model.kinematics(result).T_world_tool;
    require((actual.translation() - target.translation()).norm() < params.pos_tol,
            "QP IK position exceeds tolerance");
    require(Eigen::AngleAxisd(target.linear() * actual.linear().transpose()).angle() < params.rot_tol,
            "QP IK orientation exceeds tolerance");
}

// 功能：校验 IK 求解结果的所有关节角均在模型对称限位 [-angleLimits, angleLimits] 内。
// 输入：model - 机械臂模型；result - 待检查的关节角向量 [rad]。
// 输出：无（越界时由 require 触发断言失败）。
void verifyLimits(const RobotModel& model, const JointVec& result) {
    require(result.allFinite(), "QP IK produced non-finite angles");
    require((result.array().abs() <= model.angleLimits().array()).all(),
            "QP IK returned an out-of-limit joint");
}

// 功能：对任意关节数 JointCount 的串联机械臂验证 QP-IK 的收敛性与限位不变式（零堆分配）。
// 输入：模板参数 JointCount - 待测自由度数（如 7）。
// 输出：无（失败时由 require 终止测试）。
template <int JointCount>
void checkChain() {
    using Vector = JointVecFor<JointCount>;
    const RobotModelFor<JointCount> model(test::serialChain<JointCount>());
    BoxQPIKFor<JointCount> solver;
    [[maybe_unused]] const NoEigenMalloc guard;

    std::mt19937 rng(11);
    std::uniform_real_distribution<double> offset(-0.5, 0.5);
    for (int sample = 0; sample < 12; ++sample) {
        Vector q = model.home();
        Vector seed = q;
        for (int joint = 0; joint < JointCount; ++joint) {
            q[joint] += offset(rng);
            seed[joint] += 0.1 * offset(rng);
        }
        const Pose target = model.kinematics(q).T_world_tool;
        Vector result;
        require(solver.solve(model, target, seed, result) == BoxQPIKStatus::Converged,
                "QP IK failed for a reachable target from a nearby seed");
        require((model.kinematics(result).T_world_tool.translation() - target.translation()).norm() <
                    solver.params().pos_tol,
                "QP IK position exceeds tolerance on a multi-axis chain");
        require((result.array().abs() <= model.angleLimits().array()).all(),
                "QP IK returned an out-of-limit joint on a multi-axis chain");
    }
}

}  // namespace

// 功能：运行盒约束 QP 逆运动学全部回归测试（配合 NoEigenMalloc 检查求解过程无堆内存分配）。
// 输入：无。
// 输出：全部断言通过返回 0，任一失败终止测试进程。
int main() {
    ArmParams placement;
    placement.base_pose_in_world.xyz_m = {0.5, -0.13, 0.19};
    const RobotModel model(placement);
    BoxQPIK solver;
    [[maybe_unused]] const NoEigenMalloc guard;  // 启用 Eigen 运行期禁 malloc 检查，确保实时路径零堆分配。
    const BoxQPIKParams defaults;
    const JointVec home = model.home();

    // 1. 验证 24 组随机可达目标在附近初值下均能收敛，且解满足位姿容差与关节限位。
    std::mt19937 sample_rng(23);
    std::uniform_real_distribution<double> position_offset(-0.6, 0.6);
    std::uniform_real_distribution<double> warm_offset(-0.12, 0.12);
    for (int sample = 0; sample < 24; ++sample) {
        JointVec q = home;
        JointVec perturbation;
        for (int joint = 0; joint < kArmDof; ++joint) {
            q[joint] += position_offset(sample_rng);
            perturbation[joint] = warm_offset(sample_rng);
        }
        const Pose target = model.kinematics(q).T_world_tool;
        JointVec result;
        require(solver.solve(model, target, q + perturbation, result) == BoxQPIKStatus::Converged,
                "QP IK failed for a reachable target from a nearby seed");
        verifyPose(model, target, result, defaults);
        verifyLimits(model, result);
    }

    // 2. 接近腕部奇异姿态：即使未收敛到容差，解也必须有限且落在限位内（盒约束保证）。
    JointVec singular = home;
    singular[4] = 0.0;
    const Pose singular_target = model.kinematics(singular).T_world_tool;
    JointVec result;
    const JointVec warm = singular + 0.03 * JointVec::Unit(4);
    const auto singular_status = solver.solve(model, singular_target, warm, result);
    require(singular_status == BoxQPIKStatus::Converged ||
                singular_status == BoxQPIKStatus::MaxIterations,
            "QP IK reported an unexpected status at the wrist singularity");
    verifyLimits(model, result);
    if (singular_status == BoxQPIKStatus::Converged) {
        verifyPose(model, singular_target, result, defaults);
    }

    // 3. 冷启动（初值远离目标）与不可达目标：均不得报收敛，且返回的关节角必须仍在限位内。
    JointVec far = home;
    far[0] = -1.2;
    far[2] = 1.1;
    const Pose far_target = model.kinematics(home).T_world_tool;
    const auto cold_status = solver.solve(model, far_target, far, result);
    require(cold_status == BoxQPIKStatus::Converged || cold_status == BoxQPIKStatus::MaxIterations,
            "QP IK reported an unexpected status for a cold start");
    verifyLimits(model, result);
    if (cold_status == BoxQPIKStatus::Converged) {
        verifyPose(model, far_target, result, defaults);
    }

    Pose unreachable = far_target;
    unreachable.translation().x() += 4.0;
    require(solver.solve(model, unreachable, home, result) != BoxQPIKStatus::Converged,
            "an unreachable pose was reported as converged");
    verifyLimits(model, result);

    // 4. 目标位姿由超限构型生成：QP-IK 只可能给出限位内的解（存在等效合法分支时允许收敛）。
    JointVec illegal = home;
    illegal[2] = 3.35;  // 超出 UR5e 肘部关节限位 3.1415 rad 的构型。
    const Pose illegal_target = model.kinematics(illegal).T_world_tool;
    const auto illegal_status = solver.solve(model, illegal_target, home, result);
    require(illegal_status == BoxQPIKStatus::Converged ||
                illegal_status == BoxQPIKStatus::MaxIterations,
            "QP IK reported an unexpected status for an over-limit target pose");
    verifyLimits(model, result);
    if (illegal_status == BoxQPIKStatus::Converged) {
        verifyPose(model, illegal_target, result, defaults);
    }

    // 5. 初值本身在限位外时，信赖域内没有可行增量，必须报 QpInfeasible。
    require(solver.solve(model, illegal_target, illegal, result) == BoxQPIKStatus::QpInfeasible,
            "an out-of-limit seed did not report an infeasible box");

    // 5. 时间预算超时：返回超时状态并把 q_result 恢复为调用时的初值（含输入输出别名场景）。
    BoxQPIKParams expired;
    expired.time_budget_us = 1e-9;  // 小于 steady_clock 单个计时粒度，确保立即触发超时。
    result = home;
    require(solver.solve(model, unreachable, result, result) != BoxQPIKStatus::TimeBudgetExceeded,
            "QP IK timed out without an explicit budget");
    solver.setParams(expired);
    result = home;
    require(solver.solve(model, unreachable, result, result) == BoxQPIKStatus::TimeBudgetExceeded,
            "QP IK did not report timeout");
    require(result == home, "QP IK timeout did not preserve the aliased input");
    solver.setParams(defaults);

    // 6. 含 NaN 的非有限输入触发 NumericalFailure。
    JointVec invalid = home;
    invalid[0] = std::numeric_limits<double>::quiet_NaN();
    require(solver.solve(model, far_target, invalid, result) == BoxQPIKStatus::NumericalFailure,
            "non-finite seed was not rejected");

    // 7. 非法参数在构造与 setParams 时均抛出 std::invalid_argument，且 setParams 失败不改动原参数。
    BoxQPIKParams bad = defaults;
    bad.damping = 0.0;
    bool threw = false;
    try {
        const BoxQPIK broken(bad);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    require(threw, "an invalid damping was accepted by the constructor");
    threw = false;
    try {
        solver.setParams(bad);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    require(threw, "an invalid damping was accepted by setParams");
    require(solver.params().damping == defaults.damping, "a rejected setParams modified the parameters");

    // 8. 7 轴串联臂上的模板泛化验证。
    checkChain<7>();
    return 0;
}
