// 差分逆运动学单元测试：覆盖速度跟踪、有限差分一致性、位姿误差反馈、
// 奇异构型有限性、非法输入与失败清零，并在禁堆分配守卫下运行。
#include "arm_ctrl/kinematics/differential_ik.hpp"
#include "arm_ctrl/model/robot_model.hpp"
#include "serial_chain_fixture.hpp"
#include "test_support.hpp"

#include <cmath>
#include <limits>

using namespace arm_ctrl;

namespace {

// 功能：由两个工具位姿和周期计算数值微分旋量，用于校验差分 IK 的速度输出。
// 输入：from - 起始世界系位姿；to - 结束世界系位姿；dt - 时间间隔 [s]，须 > 0。
// 输出：世界系六维旋量 [m/s; rad/s]。
TwistVec numericTwist(const Pose& from, const Pose& to, double dt) {
    TwistVec result;
    result.head<3>() = (to.translation() - from.translation()) / dt;
    const Eigen::AngleAxisd delta(to.linear() * from.linear().transpose());
    result.tail<3>() = delta.axis() * (delta.angle() / dt);
    return result;
}

}  // namespace

// 功能：运行差分 IK 全部回归测试。
// 输入：无。
// 输出：全部断言通过返回 0；失败由 require 终止进程。
int main() {
    using SevenModel = RobotModelFor<7>;
    using SevenVec = JointVecFor<7>;

    // 模型构造可能分配内存，放在禁堆守卫之前。
    const SevenModel seven(test::serialChain<7>());
    const RobotModel six;
    [[maybe_unused]] const NoEigenMalloc guard;

    // 1. 有限差分一致性：数值微分应与 J*dq 一致，小阻尼时应接近期望旋量。
    const SevenVec home = seven.home();
    SevenVec q = home;
    for (int i = 0; i < 7; ++i) {
        q[i] += 0.08 * std::sin(0.7 * (i + 1));
    }
    const auto kin = seven.kinematics(q);
    const TwistVec desired =
        (TwistVec() << 0.05, -0.03, 0.02, 0.10, -0.05, 0.08).finished();
    DifferentialIKParams tracking;
    tracking.lambda = 1e-5;     // 小阻尼，便于验证速度跟踪。
    tracking.rot_weight = 1.0;  // 不额外加权，J*dq 直接对应期望旋量。
    tracking.pose_gain = 0.0;   // 纯前馈。
    SevenVec dq;
    require(differentialIK(seven, q, desired, dq, tracking) == DifferentialIKStatus::Solved,
            "differential IK failed for a finite twist");
    require(dq.allFinite(), "differential IK produced non-finite dq");
    const double dt = 1e-4;
    const auto kin_minus = seven.kinematics(q - dq * dt);
    const auto kin_plus = seven.kinematics(q + dq * dt);
    const TwistVec numeric =
        numericTwist(kin_minus.T_world_tool, kin_plus.T_world_tool, 2.0 * dt);
    const TwistVec analytic = seven.toolJacobian(kin) * dq;
    require((numeric - analytic).norm() < 1e-4, "finite difference does not match J*dq");
    require((analytic - desired).norm() < 1e-3, "damped DLS did not track the desired twist");

    // 2. 零前馈、无目标位姿时输出应为零速度。
    SevenVec dq_zero;
    require(differentialIK(seven, home, TwistVec::Zero(), dq_zero, tracking) ==
                DifferentialIKStatus::Solved,
            "zero twist solve failed");
    require(dq_zero.norm() < 1e-12, "zero twist produced non-zero dq");

    // 3. 位姿误差反馈：目标沿 +x 偏 1 mm，本拍速度应朝目标运动并使误差下降。
    DifferentialIKParams feedback;
    feedback.lambda = 1e-3;
    feedback.rot_weight = 0.3;
    feedback.pose_gain = 30.0;
    const auto home_kin = seven.kinematics(home);
    Pose target = home_kin.T_world_tool;
    target.translation().x() += 1e-3;
    TwistVec pose_error;
    SevenVec dq_feedback;
    require(differentialIK(seven, home, TwistVec::Zero(), target, dq_feedback, feedback,
                           &pose_error) == DifferentialIKStatus::Solved,
            "pose-feedback differential IK failed");
    require(pose_error.head<3>().x() > 5e-4,
            "pose error output does not reflect the target offset");
    require(dq_feedback.allFinite(), "pose-feedback differential IK produced non-finite dq");
    const double feedback_step = 1e-3;
    const auto home_next = seven.kinematics(home + dq_feedback * feedback_step);
    const double error_before =
        (target.translation() - home_kin.T_world_tool.translation()).norm();
    const double error_after =
        (target.translation() - home_next.T_world_tool.translation()).norm();
    require(error_after < error_before, "pose feedback did not reduce the position error");

    // 4. pose_gain=0 时忽略目标位姿，仅保留速度前馈。
    DifferentialIKParams no_feedback = feedback;
    no_feedback.pose_gain = 0.0;
    SevenVec dq_no_feedback;
    require(differentialIK(seven, home, TwistVec::Zero(), target, dq_no_feedback, no_feedback) ==
                DifferentialIKStatus::Solved,
            "zero-gain pose-feedback solve failed");
    require(dq_no_feedback.norm() < 1e-12, "pose_gain=0 still generated a feedback velocity");

    // 5. 奇异位形附近固定阻尼仍应给出有限速度。
    JointVec singular = six.home();
    singular[4] = 0.0;  // 复用 IK 测试中的腕部奇异构型。
    const TwistVec singular_twist =
        (TwistVec() << 0.1, 0.0, 0.0, 0.0, 0.0, 0.0).finished();
    DifferentialIKParams singular_params;
    JointVec dq_singular;
    require(differentialIK(six, singular, singular_twist, dq_singular, singular_params) ==
                DifferentialIKStatus::Solved,
            "singular differential IK failed");
    require(dq_singular.allFinite(), "singular differential IK produced non-finite dq");
    require(dq_singular.cwiseAbs().maxCoeff() < 1e6,
            "singular differential IK produced an unbounded dq");

    // 6. 非法输入与参数：返回 InvalidInput，dq_out 与位姿误差输出均清零。
    const double nan = std::numeric_limits<double>::quiet_NaN();
    SevenVec q_nan = home;
    q_nan[0] = nan;
    SevenVec dq_bad = SevenVec::Constant(1.0);
    require(differentialIK(seven, q_nan, desired, dq_bad, tracking) ==
                DifferentialIKStatus::InvalidInput,
            "non-finite q was not rejected");
    require(dq_bad.norm() == 0.0, "InvalidInput did not zero dq");

    TwistVec twist_nan = desired;
    twist_nan[0] = nan;
    dq_bad.setConstant(1.0);
    require(differentialIK(seven, home, twist_nan, dq_bad, tracking) ==
                DifferentialIKStatus::InvalidInput,
            "non-finite twist was not rejected");
    require(dq_bad.norm() == 0.0, "InvalidInput did not zero dq for a bad twist");

    Pose target_nan = home_kin.T_world_tool;
    target_nan.translation().x() = nan;
    dq_bad.setConstant(1.0);
    require(differentialIK(seven, home, TwistVec::Zero(), target_nan, dq_bad, tracking) ==
                DifferentialIKStatus::InvalidInput,
            "non-finite target pose was not rejected");
    require(dq_bad.norm() == 0.0, "InvalidInput did not zero dq for a bad pose");

    TwistVec error_bad = TwistVec::Constant(1.0);
    require(differentialIK(seven, q_nan, desired, dq_bad, tracking, &error_bad) ==
                DifferentialIKStatus::InvalidInput,
            "non-finite q with error output was not rejected");
    require(error_bad.norm() == 0.0, "InvalidInput did not zero the pose error output");

    DifferentialIKParams bad_lambda = tracking;
    bad_lambda.lambda = 0.0;
    dq_bad.setConstant(1.0);
    require(differentialIK(seven, home, desired, dq_bad, bad_lambda) ==
                DifferentialIKStatus::InvalidInput,
            "zero damping was not rejected");
    require(dq_bad.norm() == 0.0, "zero damping did not zero dq");

    DifferentialIKParams bad_weight = tracking;
    bad_weight.rot_weight = 0.0;
    dq_bad.setConstant(1.0);
    require(differentialIK(seven, home, desired, dq_bad, bad_weight) ==
                DifferentialIKStatus::InvalidInput,
            "zero rotation weight was not rejected");
    require(dq_bad.norm() == 0.0, "zero rotation weight did not zero dq");

    DifferentialIKParams bad_gain = feedback;
    bad_gain.pose_gain = -1.0;
    dq_bad.setConstant(1.0);
    require(differentialIK(seven, home, TwistVec::Zero(), target, dq_bad, bad_gain) ==
                DifferentialIKStatus::InvalidInput,
            "negative pose gain was not rejected");
    require(dq_bad.norm() == 0.0, "negative pose gain did not zero dq");

    // 7. 零空间姿态项：只改变零空间分量，工具旋量应与无姿态项时基本一致。
    DifferentialIKParams posture_params;
    posture_params.lambda = 1e-3;
    posture_params.rot_weight = 1.0;
    posture_params.pose_gain = 0.0;
    DifferentialIKPostureFor<7> posture;
    posture.target = home + SevenVec::Constant(0.3);
    posture.gain = 2.0;
    DifferentialIKDiagnostics posture_diag;
    SevenVec dq_posture;
    SevenVec dq_plain;
    require(differentialIK(seven, home, desired, dq_posture, posture_params, nullptr, posture,
                           &posture_diag) == DifferentialIKStatus::Solved,
            "nullspace posture solve failed");
    require(posture_diag.posture_active, "posture term was not reported as active");
    require(differentialIK(seven, home, desired, dq_plain, posture_params) == DifferentialIKStatus::Solved,
            "plain solve for posture comparison failed");
    require((dq_posture - dq_plain).norm() > 1e-3, "nullspace posture had no effect on dq");
    const auto home_jacobian = seven.toolJacobian(seven.kinematics(home));
    const TwistVec twist_posture = home_jacobian * dq_posture;
    const TwistVec twist_plain = home_jacobian * dq_plain;
    require((twist_posture - twist_plain).norm() < 1e-3,
            "nullspace posture changed the tool twist");

    // 8. 姿态项未启用时不生效；非法姿态增益被拒绝并清零诊断输出。
    DifferentialIKPostureFor<7> posture_off = posture;
    posture_off.gain = 0.0;
    DifferentialIKDiagnostics off_diag;
    SevenVec dq_off;
    require(differentialIK(seven, home, desired, dq_off, posture_params, nullptr, posture_off,
                           &off_diag) == DifferentialIKStatus::Solved,
            "posture-disabled solve failed");
    require(!off_diag.posture_active, "posture term was reported active while disabled");
    require((dq_off - dq_plain).norm() < 1e-9, "disabled posture term still changed dq");

    DifferentialIKPostureFor<7> bad_posture = posture;
    bad_posture.gain = -1.0;
    DifferentialIKDiagnostics bad_diag;
    bad_diag.sigma_min = 1.0;
    bad_diag.near_singular = true;
    bad_diag.posture_active = true;
    dq_bad.setConstant(1.0);
    require(differentialIK(seven, home, desired, dq_bad, posture_params, nullptr, bad_posture,
                           &bad_diag) == DifferentialIKStatus::InvalidInput,
            "negative posture gain was not rejected");
    require(dq_bad.norm() == 0.0, "negative posture gain did not zero dq");
    require(bad_diag.sigma_min == 0.0 && !bad_diag.near_singular && !bad_diag.posture_active,
            "InvalidInput did not clear the diagnostics output");

    // 9. 奇异诊断：正常构型给出正的 sigma_min 且不报近奇异，腕部奇异构型应被标记。
    //    合成 7 轴链在该位形的最小奇异值约 1.4e-2，UR5e 腕部奇异构型约 3e-9，阈值取两者之间。
    DifferentialIKParams diag_params;
    diag_params.compute_sigma_min = true;
    diag_params.sigma_threshold = 1e-3;
    DifferentialIKDiagnostics normal_diag;
    SevenVec dq_diag;
    require(differentialIK(seven, q, desired, dq_diag, diag_params, nullptr, {}, &normal_diag) ==
                DifferentialIKStatus::Solved,
            "diagnostic solve failed");
    require(normal_diag.sigma_min > 0.0, "sigma_min was not computed");
    require(!normal_diag.near_singular, "a well-conditioned pose was reported near singular");

    DifferentialIKDiagnostics singular_diag;
    JointVec dq_diag_singular;
    require(differentialIK(six, singular, singular_twist, dq_diag_singular, diag_params, nullptr,
                           {}, &singular_diag) == DifferentialIKStatus::Solved,
            "singular diagnostic solve failed");
    require(singular_diag.sigma_min < normal_diag.sigma_min,
            "the singular pose did not show a smaller sigma_min");
    require(singular_diag.near_singular, "the wrist singularity was not detected");

    return 0;
}
