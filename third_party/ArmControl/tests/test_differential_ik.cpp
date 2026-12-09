// DifferentialIKFor 单元测试：参数校验、DLS 求解与任务速度跟踪、统一速度缩放、制动距离限速、
// 零空间姿态项、奇异诊断、非法输入保护与零堆分配。
// 单位：长度 [m]、角度 [rad]、线速度 [m/s]、角速度 [rad/s]、关节速度 [rad/s]。
// 判定：全部断言通过时返回 0，任一失败打印并返回 1。

#include "arm_ctrl/kinematics/differential_ik.hpp"

#include <Eigen/Geometry>

#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                  \
    do {                                                                             \
        if (!(cond)) {                                                               \
            std::printf("  [失败] %s:%d: %s\n", __FILE__, __LINE__, #cond);          \
            ++g_failures;                                                            \
        }                                                                            \
    } while (0)

using arm_ctrl::DifferentialIKFor;
using arm_ctrl::DifferentialIKInputFor;
using arm_ctrl::DifferentialIKParamsFor;
using arm_ctrl::DifferentialIKResultFor;
using arm_ctrl::DifferentialIKStatus;

constexpr int kN = 6;

// 功能：构造 N=6 的单位雅可比输入（世界系恒等位姿、零期望旋量），便于手算校验。
DifferentialIKInputFor<kN> makeIdentityInput() {
    DifferentialIKInputFor<kN> in;
    in.target_pose = arm_ctrl::Pose::Identity();
    in.current_pose = arm_ctrl::Pose::Identity();
    in.J.setIdentity();
    return in;
}

// 功能：参数校验与在线改参语义（非法参数抛异常且不生效）。
void testValidation() {
    std::printf("[1] 参数校验\n");
    auto make = [] {
        DifferentialIKParamsFor<kN> p;
        p.pos_gain = 5.0;
        p.rot_gain = 5.0;
        return p;
    };

    DifferentialIKParamsFor<kN> bad = make();
    bad.pos_gain = -1.0;
    bool thrown = false;
    try { DifferentialIKFor<kN> s(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    bad = make();
    bad.max_velocity[2] = 0.0;  // 速度上限必须为正
    thrown = false;
    try { DifferentialIKFor<kN> s(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    bad = make();
    bad.use_position_braking = true;  // 启用制动距离但未给有效限位与加速度
    thrown = false;
    try { DifferentialIKFor<kN> s(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    DifferentialIKFor<kN> solver(make());
    DifferentialIKParamsFor<kN> bad2 = make();
    bad2.fixed_lambda = -0.1;
    thrown = false;
    try { solver.setParams(bad2); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);
    CHECK(std::abs(solver.params().fixed_lambda - 0.02) < 1e-12);  // 非法参数不生效
}

// 功能：λ=0 且 J=I 时，dq 应精确等于任务速度 V_d + [pos_gain·e_p; rot_gain·e_r]。
void testTaskTracking() {
    std::printf("[2] 任务速度跟踪\n");
    DifferentialIKParamsFor<kN> p;
    p.fixed_lambda = 0.0;  // 关闭阻尼，便于与解析解逐项比对
    p.pos_gain = 5.0;
    p.rot_gain = 4.0;
    DifferentialIKFor<kN> solver(p);

    auto in = makeIdentityInput();
    in.target_pose.translation() << 0.01, -0.02, 0.0;
    in.target_pose.linear() =
        Eigen::AngleAxisd(0.02, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    in.desired_twist << 0.1, 0.0, 0.0, 0.0, 0.0, 0.05;

    DifferentialIKResultFor<kN> r;
    CHECK(solver.solve(in, r) == DifferentialIKStatus::Ok);
    const double expect[kN] = {0.1 + 5.0 * 0.01, 5.0 * -0.02, 0.0, 0.0, 0.0, 0.05 + 4.0 * 0.02};
    for (int i = 0; i < kN; ++i) CHECK(std::abs(r.dq[i] - expect[i]) < 1e-9);
    CHECK(std::abs(r.scale - 1.0) < 1e-12);
    CHECK(!r.velocity_limited && !r.position_limited && !r.posture_active);
    // 可达旋量必须等于 J·dq，供导纳回拉等下游使用。
    CHECK((r.achieved_twist - in.J * r.dq).norm() < 1e-12);
}

// 功能：超过各轴速度上限时整组统一缩放，保持末端瞬时运动方向不变。
void testVelocityScaling() {
    std::printf("[3] 统一速度缩放\n");
    DifferentialIKParamsFor<kN> p;
    p.fixed_lambda = 0.0;
    p.max_velocity.setConstant(0.05);
    DifferentialIKFor<kN> solver(p);

    auto in = makeIdentityInput();
    in.desired_twist << 1.0, 0.5, 0.0, 0.0, 0.0, 0.0;  // 最大分量 1.0 rad/s
    DifferentialIKResultFor<kN> r;
    CHECK(solver.solve(in, r) == DifferentialIKStatus::Ok);
    CHECK(r.velocity_limited);
    CHECK(std::abs(r.scale - 0.05) < 1e-12);
    CHECK(std::abs(r.dq[0] - 0.05) < 1e-12);
    CHECK(std::abs(r.dq[1] - 0.025) < 1e-12);  // 方向比例保持不变
    CHECK((r.dq - 0.05 * in.desired_twist).norm() < 1e-12);
}

// 功能：制动距离限速 v_max = sqrt(2·a·d_remain)，越限位时整组速度缩到零。
void testPositionBraking() {
    std::printf("[4] 制动距离限速\n");
    DifferentialIKParamsFor<kN> p;
    p.fixed_lambda = 0.0;
    p.use_position_braking = true;
    p.position_min.setConstant(-1.0);
    p.position_max.setConstant(0.001);
    p.brake_acceleration = 2.0;
    DifferentialIKFor<kN> solver(p);

    auto in = makeIdentityInput();  // q = 0，剩余行程 0.001 rad
    in.desired_twist[0] = 1.0;
    DifferentialIKResultFor<kN> r;
    CHECK(solver.solve(in, r) == DifferentialIKStatus::Ok);
    const double v_max = std::sqrt(2.0 * 2.0 * 0.001);  // 0.0632455... rad/s
    CHECK(r.position_limited);
    CHECK(std::abs(r.dq[0] - v_max) < 1e-12);

    // 已在限位之外且继续向外运动：剩余行程为 0，整组速度被缩到零。
    in.q[0] = 0.5;
    CHECK(solver.solve(in, r) == DifferentialIKStatus::Ok);
    CHECK(r.dq.isZero(0.0));
    CHECK(r.position_limited);
    CHECK(r.achieved_twist.isZero(0.0));
}

// 功能：零空间姿态项只改变冗余自由度，不干扰笛卡尔任务（N=7）。
void testNullSpace() {
    std::printf("[5] 零空间姿态项（N=7）\n");
    DifferentialIKParamsFor<7> p;
    p.posture_gain = 2.0;
    p.posture_target << 0.1, -0.1, 0.2, -0.2, 0.1, -0.1, 0.1;
    DifferentialIKFor<7> with_posture(p);
    p.posture_gain = 0.0;
    DifferentialIKFor<7> without_posture(p);

    DifferentialIKInputFor<7> in;
    in.target_pose = arm_ctrl::Pose::Identity();
    in.current_pose = arm_ctrl::Pose::Identity();
    in.J.setZero();
    for (int i = 0; i < 6; ++i) {  // 满行秩的 6x7 雅可比（对角 + 尾列耦合）
        in.J(i, i) = 0.6 + 0.1 * i;
        in.J(i, 6) = 0.05 * (i + 1);
    }
    DifferentialIKResultFor<7> r0, r1;
    CHECK(without_posture.solve(in, r0) == DifferentialIKStatus::Ok);
    CHECK(with_posture.solve(in, r1) == DifferentialIKStatus::Ok);
    CHECK(!r0.posture_active && r1.posture_active);
    const arm_ctrl::JointVecFor<7> delta = r1.dq - r0.dq;
    CHECK(delta.norm() > 1e-6);                      // 姿态项确实生效
    CHECK((in.J * delta).norm() < 5e-3 * delta.norm());  // 近似零空间
}

// 功能：奇异诊断：秩亏雅可比下最小奇异值接近 0 并置近奇异标志，DLS 解仍保持有限。
void testSingularityDiagnostics() {
    std::printf("[6] 奇异诊断\n");
    DifferentialIKParamsFor<kN> p;
    p.compute_sigma_min = true;
    p.sigma_threshold = 0.05;
    DifferentialIKFor<kN> solver(p);

    auto in = makeIdentityInput();
    in.J.row(5) = in.J.row(4);  // 末两行相同 -> 秩亏
    in.desired_twist << 0.1, 0.1, 0.1, 0.1, 0.1, 0.1;
    DifferentialIKResultFor<kN> r;
    CHECK(solver.solve(in, r) == DifferentialIKStatus::Ok);
    CHECK(r.near_singular);
    CHECK(r.sigma_min < 1e-6);
    CHECK(r.dq.allFinite());

    // 满秩构型不置近奇异标志；关闭诊断时 sigma_min 恒为 0。
    auto full = makeIdentityInput();
    full.desired_twist[0] = 0.1;
    CHECK(solver.solve(full, r) == DifferentialIKStatus::Ok);
    CHECK(!r.near_singular);
    CHECK(std::abs(r.sigma_min - 1.0) < 1e-9);
    p.compute_sigma_min = false;
    solver.setParams(p);
    CHECK(solver.solve(full, r) == DifferentialIKStatus::Ok);
    CHECK(r.sigma_min == 0.0 && !r.near_singular);
}

// 功能：非法输入时返回 InvalidInput 且不写 result。
void testInvalidInput() {
    std::printf("[7] 非法输入保护\n");
    DifferentialIKParamsFor<kN> p;
    DifferentialIKFor<kN> solver(p);
    auto in = makeIdentityInput();
    in.J(2, 2) = std::numeric_limits<double>::quiet_NaN();
    DifferentialIKResultFor<kN> r;
    r.dq.setConstant(3.0);
    CHECK(solver.solve(in, r) == DifferentialIKStatus::InvalidInput);
    CHECK((r.dq.array() == 3.0).all());
}

// 功能：热路径零堆分配（需 -DEIGEN_RUNTIME_NO_MALLOC；含零空间与奇异诊断路径）。
void testNoHeap() {
#ifdef EIGEN_RUNTIME_NO_MALLOC
    std::printf("[8] 零堆分配\n");
    DifferentialIKParamsFor<7> p;
    p.posture_gain = 1.0;
    p.compute_sigma_min = true;
    p.use_position_braking = true;
    p.position_min.setConstant(-2.0);
    p.position_max.setConstant(2.0);
    p.brake_acceleration = 5.0;
    DifferentialIKFor<7> solver(p);
    DifferentialIKInputFor<7> in;
    in.target_pose = arm_ctrl::Pose::Identity();
    in.current_pose = arm_ctrl::Pose::Identity();
    in.J.setZero();
    for (int i = 0; i < 6; ++i) {
        in.J(i, i) = 0.6 + 0.1 * i;
        in.J(i, 6) = 0.05 * (i + 1);
    }
    in.desired_twist.setConstant(0.05);
    DifferentialIKResultFor<7> r;
    Eigen::internal::set_is_malloc_allowed(false);
    for (int i = 0; i < 1000; ++i) {
        (void)solver.solve(in, r);
    }
    Eigen::internal::set_is_malloc_allowed(true);
#else
    std::printf("[8] 零堆分配（跳过：未定义 EIGEN_RUNTIME_NO_MALLOC）\n");
#endif
}

}  // namespace

int main() {
    testValidation();
    testTaskTracking();
    testVelocityScaling();
    testPositionBraking();
    testNullSpace();
    testSingularityDiagnostics();
    testInvalidInput();
    testNoHeap();

    if (g_failures == 0) {
        std::printf("differential IK tests: ALL PASSED\n");
        return 0;
    }
    std::printf("differential IK tests: %d failure(s)\n", g_failures);
    return 1;
}
