// AdmittanceController 单元测试：参数校验、稳态/限幅/各向异性/转动导纳/冻结恢复/
// 虚拟状态回拉与滞后冻结/在线改参/零堆分配与单拍耗时统计。单位：长度 [m]、角度 [rad]、时间 [s]、耗时 [us]。
// 判定：全部断言通过时返回 0，任一失败打印并返回 1。

#include "arm_ctrl/control/admittance_controller.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                  \
    do {                                                                             \
        if (!(cond)) {                                                               \
            std::printf("  [失败] %s:%d: %s\n", __FILE__, __LINE__, #cond);          \
            ++g_failures;                                                            \
        }                                                                            \
    } while (0)

using arm_ctrl::AdmittanceController;
using arm_ctrl::AdmittanceParams;
using arm_ctrl::AdmittanceStatus;

// 功能：构造带固定平移与姿态的基准位姿（用于复位与目标组合校验）。
arm_ctrl::Pose makeBasePose() {
    arm_ctrl::Pose pose = arm_ctrl::Pose::Identity();
    pose.translation() = Eigen::Vector3d(0.3, 0.2, 0.5);
    pose.linear() = Eigen::AngleAxisd(0.4, Eigen::Vector3d(1, 1, 0).normalized()).toRotationMatrix();
    return pose;
}

// 功能：快捷构造参数（各方向同一组 M/D/K，限幅放宽，无牵引绳）。
AdmittanceParams makeParams(double M, double D, double K) {
    AdmittanceParams p;
    p.M.setConstant(M);
    p.D.setConstant(D);
    p.K.setConstant(K);
    p.max_vel_trans = 10.0;
    p.max_vel_rot = 10.0;
    p.leash_trans = 0.0;
    p.leash_rot = 0.0;
    return p;
}

// 功能：参数校验与未就绪/非法输入状态的检查。
void testValidationAndStates() {
    std::printf("[1] 参数校验与状态\n");
    AdmittanceParams bad = makeParams(1.0, 1.0, 1.0);
    bad.M[2] = 0.0;
    bool thrown = false;
    try { AdmittanceController c(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    bad = makeParams(1.0, 1.0, 1.0);
    bad.dt_s = 0.0;
    thrown = false;
    try { AdmittanceController c(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    AdmittanceController c(makeParams(1.0, 20.0, 100.0));
    arm_ctrl::Pose target = makeBasePose();
    arm_ctrl::TwistVec twist;
    CHECK(c.update(arm_ctrl::WrenchVec::Zero(), target, twist) == AdmittanceStatus::NotReady);

    CHECK(c.reset(makeBasePose()));
    CHECK(c.ready());
    arm_ctrl::Pose nan_pose = makeBasePose();
    nan_pose.translation().x() = std::numeric_limits<double>::quiet_NaN();
    AdmittanceController c2(makeParams(1.0, 20.0, 100.0));
    CHECK(!c2.reset(nan_pose));

    arm_ctrl::WrenchVec nan_wrench = arm_ctrl::WrenchVec::Zero();
    nan_wrench[1] = std::numeric_limits<double>::quiet_NaN();
    arm_ctrl::Pose sentinel = makeBasePose();
    const arm_ctrl::Pose before = sentinel;
    CHECK(c.update(nan_wrench, sentinel, twist) == AdmittanceStatus::InvalidInput);
    CHECK(sentinel.matrix() == before.matrix());
    CHECK(c.displacement().isZero(0.0));
}

// 功能：验证半隐式积分的逐轴步长边界及在线更新失败后的状态保留。
// 输入：无；设置零阻尼弹簧、纯阻尼和混合参数，周期取 0.5 s 以便手算。
// 输出：无；通过 CHECK 核对配置是否被接受以及后续一拍的运动。
void testDiscreteStability() {
    AdmittanceParams p = makeParams(1.0, 0.0, 0.0);
    p.dt_s = 0.5;
    p.K[0] = 4.0;  // 零阻尼实验仍可用，ωn·dt = 1。
    AdmittanceController c(p);
    CHECK(c.reset(makeBasePose()));
    arm_ctrl::Pose target;
    arm_ctrl::TwistVec twist;
    arm_ctrl::WrenchVec wrench = arm_ctrl::WrenchVec::Zero();
    wrench[0] = 1.0;
    CHECK(c.update(wrench, target, twist) == AdmittanceStatus::Ok);
    const auto before = c.displacement();

    // 输入为第六轴阻尼与刚度；在构造和在线改参入口分别核对拒绝行为。
    auto check_rejected = [&](double damping, double stiffness) {
        auto bad = p;
        bad.D[5] = damping;
        bad.K[5] = stiffness;
        bool ctor_rejected = false, update_rejected = false;
        try { AdmittanceController invalid(bad); } catch (const std::invalid_argument&) { ctor_rejected = true; }
        try { c.setGains(bad); } catch (const std::invalid_argument&) { update_rejected = true; }
        CHECK(ctor_rejected && update_rejected);
        CHECK(c.displacement() == before);
    };
    check_rejected(0.0, 16.0);  // 无阻尼，ωn·dt = 2。
    check_rejected(5.0, 0.0);   // 纯阻尼，D·dt/M > 2。
    check_rejected(3.0, 4.0);   // 两项叠加恰好到达边界。
    wrench.setZero();
    wrench[5] = 1.0;
    CHECK(c.update(wrench, target, twist) == AdmittanceStatus::Ok);
    CHECK(std::abs(c.displacement()[0] - 0.25) < 1e-12);
    CHECK(std::abs(c.displacement()[5] - 0.25) < 1e-12);
}

// 功能：各向同性一阶/二阶稳态：x_ss = F/K，v_ss = 0。
void testSteadyState() {
    std::printf("[2] 稳态位移 x=F/K\n");
    AdmittanceController c(makeParams(1.0, 20.0, 100.0));  // zeta = 1
    CHECK(c.reset(makeBasePose()));
    arm_ctrl::WrenchVec wrench = arm_ctrl::WrenchVec::Zero();
    wrench[0] = 10.0;
    arm_ctrl::Pose target;
    arm_ctrl::TwistVec twist;
    for (int i = 0; i < 3000; ++i) {
        (void)c.update(wrench, target, twist);
    }
    CHECK(std::abs(c.displacement()[0] - 0.1) < 1e-6);
    CHECK(std::abs(c.velocity().norm()) < 1e-6);
    CHECK(std::abs(target.translation().x() - (0.3 + 0.1)) < 1e-6);
    CHECK((target.linear() - makeBasePose().linear()).norm() < 1e-12);
}

// 功能：平移速度限幅：速度模长不超过上限，位移按极限速度线性增长。
void testVelocityCap() {
    std::printf("[3] 速度限幅\n");
    AdmittanceParams p = makeParams(1.0, 0.0, 0.0);
    p.max_vel_trans = 0.01;
    AdmittanceController c(p);
    CHECK(c.reset(makeBasePose()));
    arm_ctrl::WrenchVec wrench = arm_ctrl::WrenchVec::Zero();
    wrench[0] = 10.0;
    arm_ctrl::Pose target;
    arm_ctrl::TwistVec twist;
    bool cap_ok = true;
    for (int i = 0; i < 100; ++i) {
        (void)c.update(wrench, target, twist);
        if (twist.head<3>().norm() > 0.01 + 1e-12) cap_ok = false;
    }
    CHECK(cap_ok);
    CHECK(std::abs(c.displacement()[0] - 0.01 * 0.002 * 100) < 1e-9);
}

// 功能：各向异性：x 向 K=100、z 向 K=600，仅施加 x 向力时 z 向不产生位移。
void testAnisotropy() {
    std::printf("[4] 各向异性增益\n");
    AdmittanceParams p = makeParams(1.0, 1.0, 1.0);
    p.K << 100.0, 100.0, 600.0, 10.0, 10.0, 10.0;
    p.D << 20.0, 20.0, 2.0 * std::sqrt(600.0), 6.32, 6.32, 6.32;
    AdmittanceController c(p);
    CHECK(c.reset(makeBasePose()));
    arm_ctrl::WrenchVec wrench = arm_ctrl::WrenchVec::Zero();
    wrench[0] = 10.0;
    arm_ctrl::Pose target;
    arm_ctrl::TwistVec twist;
    for (int i = 0; i < 6000; ++i) {
        (void)c.update(wrench, target, twist);
    }
    CHECK(std::abs(c.displacement()[0] - 0.1) < 1e-4);
    CHECK(std::abs(c.displacement()[2]) < 1e-12);
    CHECK(std::abs(c.displacement()[1]) < 1e-12);
}

// 功能：转动导纳：绕 z 轴力矩产生 0.1 rad 姿态偏移。
void testRotation() {
    std::printf("[5] 转动导纳\n");
    AdmittanceParams p = makeParams(1.0, 1.0, 1.0);
    const double M_rot = 0.05, K_rot = 10.0;
    p.M.tail<3>().setConstant(M_rot);
    p.K.tail<3>().setConstant(K_rot);
    p.D.tail<3>().setConstant(2.0 * std::sqrt(M_rot * K_rot));
    AdmittanceController c(p);
    CHECK(c.reset(makeBasePose()));
    arm_ctrl::WrenchVec wrench = arm_ctrl::WrenchVec::Zero();
    wrench[5] = 1.0;  // 绕 z 轴 1 N·m
    arm_ctrl::Pose target;
    arm_ctrl::TwistVec twist;
    for (int i = 0; i < 6000; ++i) {
        (void)c.update(wrench, target, twist);
    }
    CHECK(std::abs(c.displacement()[5] - 0.1) < 1e-3);
    const Eigen::Matrix3d dR = target.linear() * makeBasePose().linear().transpose();
    const double angle = Eigen::AngleAxisd(dR).angle();
    CHECK(std::abs(angle - 0.1) < 1e-3);
}

// 功能：检查旋转限幅的触边、顶住、反向离开，以及换轴时世界系角速度与目标姿态的一致性。
// 输入：无；从非单位基准姿态出发，使用 0.1 rad 行程和世界系分段力矩 [N·m]。
// 输出：无；CHECK 核对每拍实际旋转与输出角速度，并检查边界处的运动方向。
void testRotationLeashAndTwist() {
    auto p = makeParams(1.0, 0.0, 0.0);
    p.M.tail<3>().setConstant(0.05);
    p.max_vel_rot = 0.4;
    p.leash_rot = 0.1;
    AdmittanceController c(p);
    arm_ctrl::Pose target = makeBasePose();
    CHECK(c.reset(target));
    arm_ctrl::TwistVec twist;
    arm_ctrl::WrenchVec wrench = arm_ctrl::WrenchVec::Zero();
    // 按当前外力推进一拍，用输出的世界系角速度从上一目标重建新姿态，返回导纳状态。
    auto step = [&]() {
        const Eigen::Matrix3d previous = target.linear();
        const auto status = c.update(wrench, target, twist);
        const Eigen::Vector3d omega = twist.tail<3>();
        Eigen::Matrix3d reconstructed = previous;
        if (omega.norm() > 1e-12) {
            reconstructed = Eigen::AngleAxisd(omega.norm() * p.dt_s, omega.normalized()) * previous;
        }
        CHECK((target.linear() - reconstructed).norm() < 1e-11);
        CHECK(c.velocity() == twist);
        return status;
    };
    wrench[5] = 0.2;
    for (int i = 0; i < 500; ++i) step();
    CHECK(step() == AdmittanceStatus::Leashed);
    CHECK(std::abs(c.displacement()[5] - p.leash_rot) < 1e-12);
    CHECK(twist.tail<3>().isZero(1e-12));
    wrench[5] = -0.2;
    CHECK(step() == AdmittanceStatus::Ok);
    CHECK(twist[5] < 0.0 && c.displacement()[5] < p.leash_rot);

    wrench.setZero();
    wrench[3] = 0.2;
    for (int i = 0; i < 100; ++i) step();
    CHECK(c.displacement()[3] > 0.0);
    CHECK(std::abs(c.displacement().tail<3>().norm() - p.leash_rot) < 1e-12);
    CHECK(std::abs(twist[4]) > 1e-4);  // 变轴时出现世界系 Y 分量，转动向量导数本身的 Y 分量为零。
    target = makeBasePose();
    CHECK(c.reset(target));
    wrench.setZero();
    CHECK(step() == AdmittanceStatus::Ok);
    CHECK(twist.tail<3>().isZero(1e-12));
}

// 功能：检查触边当拍、持续顶住、立即反推及沿球面滑动时的平移输出。
// 输入：无；使用世界系外力和固定 2 ms 周期，分别构造部分行程和整拍恰好到达边界。
// 输出：无；通过 CHECK 记录位移、速度或状态不符合预期的断言。
void testLeash() {
    std::printf("[6] 漂移限幅\n");
    AdmittanceParams p = makeParams(1.0, 0.0, 0.0);
    p.max_vel_trans = 1.0;
    p.leash_trans = 0.005;
    AdmittanceController c(p);
    CHECK(c.reset(makeBasePose()));
    arm_ctrl::WrenchVec wrench = arm_ctrl::WrenchVec::Zero();
    wrench[0] = 10.0;
    arm_ctrl::Pose target;
    arm_ctrl::TwistVec twist;
    bool leash_seen = false, within = true, velocity_matches = true;
    Eigen::Vector3d previous_position = makeBasePose().translation();  // 上一拍目标位置 [m]。
    for (int i = 0; i < 1000; ++i) {
        const auto st = c.update(wrench, target, twist);
        const Eigen::Vector3d actual_velocity = (target.translation() - previous_position) / p.dt_s;
        velocity_matches &= (twist.head<3>() - actual_velocity).norm() < 1e-10;
        velocity_matches &= (c.velocity() - twist).isZero(0.0);
        previous_position = target.translation();
        if (st == AdmittanceStatus::Leashed) leash_seen = true;
        if (c.displacement().head<3>().norm() > 0.005 + 1e-12) within = false;
    }
    CHECK(leash_seen);
    CHECK(within);
    CHECK(velocity_matches);
    CHECK(twist.head<3>().isZero(1e-12));

    // 长时间顶住后反推一拍，位移和速度立即向内。
    wrench[0] = -10.0;
    CHECK(c.update(wrench, target, twist) == AdmittanceStatus::Ok);
    CHECK(std::abs(twist[0] + 0.02) < 1e-12);
    CHECK(c.displacement()[0] < p.leash_trans);

    // 用一步恰好到达 +X 边界；下一拍仅施加 +Y 力，检验向外速度已清除、切向仍能运动。
    p.leash_trans = p.max_vel_trans * p.dt_s;
    c.setGains(p);
    CHECK(c.reset(makeBasePose()));
    wrench[0] = 500.0;
    (void)c.update(wrench, target, twist);
    CHECK(std::abs(twist[0] - 1.0) < 1e-12);
    CHECK(std::abs(c.displacement()[0] - p.leash_trans) < 1e-12);
    wrench.setZero();
    wrench[1] = 10.0;
    previous_position = target.translation();
    CHECK(c.update(wrench, target, twist) == AdmittanceStatus::Leashed);
    CHECK(twist[1] > 0.019 && twist[0] < 0.0);
    CHECK((twist.head<3>() - (target.translation() - previous_position) / p.dt_s).norm() < 1e-10);
    CHECK(std::abs(c.displacement().head<3>().norm() - p.leash_trans) < 1e-12);
    CHECK((target.translation() - (makeBasePose().translation() +
                                   c.displacement().head<3>())).norm() < 1e-12);
}

// 功能：冻结/恢复：冻结期间输出保持且旋量为零；恢复后从零速度继续。
void testFreezeResume() {
    std::printf("[7] 冻结/恢复\n");
    AdmittanceController c(makeParams(1.0, 20.0, 100.0));
    CHECK(c.reset(makeBasePose()));
    arm_ctrl::WrenchVec wrench = arm_ctrl::WrenchVec::Zero();
    wrench[0] = 10.0;
    arm_ctrl::Pose target;
    arm_ctrl::TwistVec twist;
    for (int i = 0; i < 50; ++i) {
        (void)c.update(wrench, target, twist);
    }
    c.freeze();
    CHECK(c.frozen());
    const arm_ctrl::Vec6 x_frozen = c.displacement();
    arm_ctrl::Pose target_a, target_b;
    arm_ctrl::TwistVec twist_a, twist_b;
    CHECK(c.update(wrench, target_a, twist_a) == AdmittanceStatus::Frozen);
    CHECK(c.update(wrench, target_b, twist_b) == AdmittanceStatus::Frozen);
    CHECK(target_a.matrix() == target_b.matrix());
    CHECK(twist_b.isZero(0.0));
    CHECK((c.displacement() - x_frozen).isZero(0.0));

    c.resume();
    CHECK(!c.frozen());
    CHECK(c.velocity().isZero(0.0));
    const auto st = c.update(wrench, target, twist);
    CHECK(st == AdmittanceStatus::Ok || st == AdmittanceStatus::Leashed);
    CHECK(std::abs(c.displacement()[0] - x_frozen[0]) < 1e-3);  // 恢复当拍位移基本不变
}

// 功能：在线改参：刚度从 100 改为 800 后稳态位移随之变为 F/K。
void testSetGains() {
    std::printf("[8] 在线改参\n");
    AdmittanceController c(makeParams(1.0, 20.0, 100.0));
    CHECK(c.reset(makeBasePose()));
    arm_ctrl::WrenchVec wrench = arm_ctrl::WrenchVec::Zero();
    wrench[0] = 10.0;
    arm_ctrl::Pose target;
    arm_ctrl::TwistVec twist;
    for (int i = 0; i < 3000; ++i) {
        (void)c.update(wrench, target, twist);
    }
    CHECK(std::abs(c.displacement()[0] - 0.1) < 1e-6);

    c.setGains(makeParams(1.0, 40.0, 800.0));
    for (int i = 0; i < 6000; ++i) {
        (void)c.update(wrench, target, twist);
    }
    CHECK(std::abs(c.displacement()[0] - 10.0 / 800.0) < 1e-6);

    AdmittanceParams bad = makeParams(1.0, 1.0, 1.0);
    bad.M[0] = -1.0;
    bool thrown = false;
    try { c.setGains(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);
    CHECK(std::abs(c.displacement()[0] - 10.0 / 800.0) < 1e-6);  // 非法参数不生效
}

// 功能：有限但极端的输入使积分溢出时：整拍返回 InvalidInput、输出与内部状态保持上一拍，
// 且下一拍无需 reset() 即恢复，与"跳过该拍"的对照控制器逐拍一致。
void testOverflowRecovery() {
    std::printf("[9b] 非有限输出防护与恢复\n");
    AdmittanceParams p;
    p.M.setConstant(1e-9);
    p.D.setConstant(0.0);
    p.K.setConstant(0.0);
    p.max_vel_trans = 0.1;
    p.max_vel_rot = 0.5;
    p.leash_trans = 0.015;
    p.leash_rot = 0.1;

    AdmittanceController c(p);
    AdmittanceController ref(p);  // 对照：不执行异常拍，其余完全相同
    const arm_ctrl::Pose base = makeBasePose();
    CHECK(c.reset(base));
    CHECK(ref.reset(base));

    arm_ctrl::WrenchVec normal = arm_ctrl::WrenchVec::Zero();
    normal[0] = 1e-10;  // 每拍仅增加 2e-4 m/s，不触发限速饱和，内部速度丢失可被检出。
    arm_ctrl::Pose t, ref_t;
    arm_ctrl::TwistVec tw, ref_tw;

    // 先同步走 10 拍，建立非零速度/漂移。
    for (int i = 0; i < 10; ++i) {
        CHECK(c.update(normal, t, tw) == AdmittanceStatus::Ok);
        CHECK(ref.update(normal, ref_t, ref_tw) == AdmittanceStatus::Ok);
        CHECK(c.displacement() == ref.displacement());
    }
    const arm_ctrl::Vec6 x_prev = c.displacement();
    const arm_ctrl::TwistVec v_prev = c.velocity();

    // 异常拍：wrench=1e308、M=1e-9 -> 积分溢出；输出哨兵值不得被改写。
    arm_ctrl::WrenchVec huge = arm_ctrl::WrenchVec::Zero();
    huge[0] = 1e308;
    t = base;
    tw.setConstant(9.0);
    CHECK(c.update(huge, t, tw) == AdmittanceStatus::InvalidInput);
    CHECK(t.matrix() == base.matrix());
    CHECK((tw.array() == 9.0).all());
    CHECK(c.displacement() == x_prev);
    CHECK(c.velocity() == v_prev);

    // 后续 50 拍恢复普通外力：与对照控制器逐拍一致，证明内部状态未被污染。
    for (int i = 0; i < 50; ++i) {
        CHECK(c.update(normal, t, tw) == AdmittanceStatus::Ok);
        CHECK(ref.update(normal, ref_t, ref_tw) == AdmittanceStatus::Ok);
        if (i == 0) {
            // 恢复首拍速度必须从 0.002 继续累加到 0.0022；若失败分支清掉了内部速度则为 0.0002。
            CHECK(std::abs(tw[0] - 0.0022) < 1e-12);
        }
        CHECK(c.displacement() == ref.displacement());
        CHECK(c.velocity() == ref.velocity());
        CHECK(t.matrix() == ref_t.matrix());
    }
}

// 功能：求模平方和溢出的工况：1e200 N 外力、M=1 时正确限幅为 0.1 m/s、位移 0.0002 m，
// 不能被 inf 参与缩放错算成零速度。
void testNormOverflow() {
    std::printf("[9c] 求模溢出防护\n");
    AdmittanceParams p;
    p.M.setConstant(1.0);
    p.D.setConstant(0.0);
    p.K.setConstant(0.0);
    p.max_vel_trans = 0.1;
    p.max_vel_rot = 0.5;
    p.leash_trans = 0.015;
    p.leash_rot = 0.1;
    AdmittanceController c(p);
    CHECK(c.reset(makeBasePose()));
    arm_ctrl::WrenchVec w = arm_ctrl::WrenchVec::Zero();
    w[0] = 1e200;
    arm_ctrl::Pose target;
    arm_ctrl::TwistVec twist;
    CHECK(c.update(w, target, twist) == AdmittanceStatus::Ok);
    CHECK(std::abs(twist[0] - 0.1) < 1e-12);
    CHECK(std::abs(c.displacement()[0] - 0.0002) < 1e-15);
    CHECK(std::abs(target.translation().x() -
                   (makeBasePose().translation().x() + 0.0002)) < 1e-15);
}

// 功能：角速度提取在普通/接近 π 转角下的正确性（接近 π 时 sinθ 很小，不能用它判断小角度）。
// 输出：打印各工况的实际转角、输出角速度与"用 ω 重建姿态"的误差，供验收记录。
void testRotationVelocityExtremes() {
    std::printf("[9d] 角速度提取：接近 π\n");
    const double kPi = std::acos(-1.0);
    auto run_case = [&](const Eigen::Vector3d& axis, double angle, double dt_s, bool check_axis,
                        const char* tag) {
        AdmittanceParams p;
        p.dt_s = dt_s;
        p.M.setConstant(1.0);
        p.D.setConstant(0.0);
        p.K.setConstant(0.0);
        p.max_vel_trans = 10.0;
        p.max_vel_rot = 1e3;  // 小周期下单拍完成大转角需要高瞬时角速度
        p.leash_trans = 0.0;
        p.leash_rot = 0.0;
        AdmittanceController c(p);
        const arm_ctrl::Pose base = arm_ctrl::Pose::Identity();
        CHECK(c.reset(base));
        arm_ctrl::WrenchVec w = arm_ctrl::WrenchVec::Zero();
        w.tail<3>() = angle * axis / (p.dt_s * p.dt_s);  // 单拍漂移 = w·dt² = angle·axis
        arm_ctrl::Pose tgt;
        arm_ctrl::TwistVec tw;
        CHECK(c.update(w, tgt, tw) == AdmittanceStatus::Ok);
        const Eigen::AngleAxisd actual(tgt.linear());
        const double out = tw.tail<3>().norm();
        const Eigen::Matrix3d recon =
            (out > 0.0)
                ? Eigen::AngleAxisd(out * p.dt_s, tw.tail<3>() / out).toRotationMatrix()
                : Eigen::Matrix3d::Identity();
        const double err = (tgt.linear() - recon).norm();
        std::printf("    %s (dt=%.3f s): 实际转角=%.16f rad, 输出|ω|=%.16f rad/s, 重建误差=%.2e\n",
                    tag, p.dt_s, actual.angle(), out, err);
        CHECK(std::abs(actual.angle() - angle) < 1e-12);
        CHECK(std::abs(out * p.dt_s - angle) < 1e-12 * std::max(1.0, angle));
        CHECK(err < 1e-11);
        if (check_axis) {
            // 角位移 = 角速度投影 × 周期，与目标转角比较（不能除以周期）。
            CHECK(std::abs(tw.tail<3>().dot(axis) * p.dt_s - angle) <
                  1e-12 * std::max(1.0, angle));
        }
    };
    run_case(Eigen::Vector3d::UnitZ(), std::nextafter(kPi, 0.0), 1.0, true, "Z 轴 π-ε");
    run_case(Eigen::Vector3d(1, 2, 3).normalized(), std::nextafter(kPi, 0.0), 1.0, true,
             "(1,2,3) 轴 π-ε");
    run_case(Eigen::Vector3d::UnitY(), 0.5, 1.0, true, "Y 轴 0.5 rad");
    run_case(Eigen::Vector3d(0.3, -0.4, 0.5).normalized(), kPi, 1.0, false, "任意轴恰好 π");
    // 非单位周期：验证"角速度 × 周期 = 角位移"的量纲约定（旧的除以周期断言会在此误报）。
    run_case(Eigen::Vector3d::UnitZ(), std::nextafter(kPi, 0.0), 0.125, true, "Z 轴 π-ε, dt=0.125s");
    run_case(Eigen::Vector3d::UnitY(), 0.5, 0.002, true, "Y 轴 0.5 rad, dt=2ms");

    // 在线缩小旋转行程：目标当拍裁回新边界，输出角速度应反映真实位姿变化（约 -25 rad/s）。
    {
        AdmittanceParams p;
        p.dt_s = 0.002;
        p.M.setConstant(1.0);
        p.D.setConstant(0.0);
        p.K.setConstant(0.0);
        p.max_vel_trans = 0.1;
        p.max_vel_rot = 10.0;
        p.leash_trans = 0.0;
        p.leash_rot = 0.1;
        AdmittanceController c(p);
        CHECK(c.reset(arm_ctrl::Pose::Identity()));
        arm_ctrl::WrenchVec w = arm_ctrl::WrenchVec::Zero();
        w[5] = 25.0;  // v_z = 0.05 rad/s，每拍漂移 1e-4 rad
        arm_ctrl::Pose tgt, prev;
        arm_ctrl::TwistVec tw;
        prev = arm_ctrl::Pose::Identity();
        for (int i = 0; i < 1000; ++i) {
            (void)c.update(w, tgt, tw);
            prev = tgt;
        }
        AdmittanceParams q = p;
        q.leash_rot = 0.05;
        c.setGains(q);
        (void)c.update(w, tgt, tw);
        const double actual = Eigen::AngleAxisd(tgt.linear() * prev.linear().transpose()).angle();
        std::printf("    在线缩限幅: 实际角速度=%.6f rad/s, 输出ω_z=%.6f rad/s\n",
                    actual / p.dt_s, tw[5]);
        CHECK(tw[5] < -20.0);
        CHECK(std::abs(-tw[5] * p.dt_s - actual) < 1e-6);
    }
}

// 功能：从 reset 起步的极小首拍转动不被 expRot 的小角度死区吞掉。
void testTinyFirstRotation() {
    std::printf("[9e] 微小首拍转动\n");
    AdmittanceParams p;
    p.dt_s = 0.002;
    p.M.setConstant(1.0);
    p.D.setConstant(0.0);
    p.K.setConstant(0.0);
    p.max_vel_trans = 0.1;
    p.max_vel_rot = 0.5;
    p.leash_trans = 0.0;
    p.leash_rot = 0.0;
    AdmittanceController c(p);
    CHECK(c.reset(arm_ctrl::Pose::Identity()));
    arm_ctrl::WrenchVec w = arm_ctrl::WrenchVec::Zero();
    w[5] = 1e-7;
    arm_ctrl::Pose tgt;
    arm_ctrl::TwistVec tw;
    CHECK(c.update(w, tgt, tw) == AdmittanceStatus::Ok);
    std::printf("    r_z=%.3e rad, ω_z=%.3e rad/s, R(1,0)=%.3e\n",
                c.displacement()[5], tw[5], tgt.linear()(1, 0));
    CHECK(std::abs(c.displacement()[5] - 4e-13) < 1e-15);
    CHECK(std::abs(tw[5] - 2e-10) < 1e-13);
    CHECK(std::abs(tgt.linear()(1, 0) - 4e-13) < 1e-15);
}

// 功能：极端限幅顺序：候选速度远超上限但上限可表示时，输出应等于上限而非被下溢清零。
void testClampUnderflow() {
    std::printf("[9f] 极端限幅顺序\n");
    AdmittanceParams p;
    p.dt_s = 0.002;
    p.M.setConstant(1.0);
    p.D.setConstant(0.0);
    p.K.setConstant(0.0);
    p.max_vel_trans = 1e-100;
    p.max_vel_rot = 1e-100;
    p.leash_trans = 0.0;
    p.leash_rot = 0.0;
    AdmittanceController c(p);
    CHECK(c.reset(makeBasePose()));
    arm_ctrl::WrenchVec w = arm_ctrl::WrenchVec::Zero();
    w[0] = 1e250 / p.dt_s;  // 候选速度 1e250 m/s
    arm_ctrl::Pose tgt;
    arm_ctrl::TwistVec tw;
    CHECK(c.update(w, tgt, tw) == AdmittanceStatus::Ok);
    const double ratio_t = tw[0] / p.max_vel_trans;
    std::printf("    平移: |v|=%.3e m/s, v/cap=%.12f\n", tw.head<3>().norm(), ratio_t);
    CHECK(tw[0] > 0.0);
    CHECK(std::abs(ratio_t - 1.0) < 1e-12);

    arm_ctrl::WrenchVec wz = arm_ctrl::WrenchVec::Zero();
    wz[5] = 1e250 / p.dt_s;  // 候选角速度 1e250 rad/s
    CHECK(c.update(wz, tgt, tw) == AdmittanceStatus::Ok);
    const double ratio_r = tw[5] / p.max_vel_rot;
    std::printf("    旋转: |ω|=%.3e rad/s, ω/cap=%.12f\n", tw.tail<3>().norm(), ratio_r);
    CHECK(tw[5] > 0.0);
    CHECK(std::abs(ratio_r - 1.0) < 1e-12);
}

// 功能：虚拟状态回拉：滞后超限时按回拉速度上限修正漂移，并清除继续远离可行参考的速度分量。
// 输入：无；单拍施加足够大的外力使平移滞后超过阈值，可行参考固定为基准位姿。
// 输出：无；CHECK 核对回拉量、速度清零、返回状态与滞后计时。
void testPullbackTranslation() {
    std::printf("[6b] 虚拟状态回拉（平移）\n");
    AdmittanceParams p = makeParams(1.0, 0.0, 0.0);
    p.max_vel_trans = 100.0;
    p.pullback_gain = 8.0;         // 回拉增益 [1/s]
    p.pullback_vel_trans = 0.05;   // 回拉速度上限 [m/s]
    p.lag_freeze_trans = 0.02;     // 滞后阈值 [m]
    p.lag_freeze_time_s = 0.0;     // 不冻结
    AdmittanceController c(p);
    const arm_ctrl::Pose base = makeBasePose();
    CHECK(c.reset(base));

    arm_ctrl::WrenchVec wrench = arm_ctrl::WrenchVec::Zero();
    wrench[0] = 1e4;  // 单拍速度 20 m/s、位移 0.04 m，超过 0.02 m 滞后阈值
    arm_ctrl::Pose target;
    arm_ctrl::TwistVec twist;
    CHECK(c.update(wrench, base, target, twist) == AdmittanceStatus::Pullback);
    // 回拉量 = min(gain·lag, 上限)·dt = 0.05·0.002 = 1e-4 m。
    CHECK(std::abs(c.displacement()[0] - (0.04 - 1e-4)) < 1e-12);
    CHECK(std::abs(c.lagExceedTime() - p.dt_s) < 1e-12);
    // 输出旋量如实反映本拍实际位移（含回拉修正）。
    CHECK(std::abs(twist[0] - (0.04 - 1e-4) / p.dt_s) < 1e-9);
    // 向外的速度分量已被清除：下一拍无外力时位移不再增长，只按回拉速度继续收敛。
    const double after_first = c.displacement()[0];
    CHECK(c.update(arm_ctrl::WrenchVec::Zero(), base, target, twist) == AdmittanceStatus::Pullback);
    CHECK(std::abs(c.displacement()[0] - (after_first - 1e-4)) < 1e-12);

    // 滞后回落到阈值以下后计时清零，且不再回拉。
    CHECK(c.reset(base));
    wrench[0] = 10.0;  // 单拍位移仅 4e-5 m，远小于阈值
    CHECK(c.update(wrench, base, target, twist) == AdmittanceStatus::Ok);
    CHECK(c.lagExceedTime() == 0.0);
    CHECK(std::abs(c.displacement()[0] - 4e-5) < 1e-12);
}

// 功能：转动滞后同样按转动回拉速度上限修正，且不干扰平移。
void testPullbackRotation() {
    std::printf("[6c] 虚拟状态回拉（转动）\n");
    AdmittanceParams p = makeParams(1.0, 0.0, 0.0);
    p.M.tail<3>().setConstant(0.05);
    p.max_vel_rot = 100.0;
    p.pullback_gain = 8.0;
    p.pullback_vel_rot = 0.2;      // 转动回拉速度上限 [rad/s]
    p.lag_freeze_rot = 0.1;        // 转动滞后阈值 [rad]
    p.lag_freeze_time_s = 0.0;
    AdmittanceController c(p);
    const arm_ctrl::Pose base = makeBasePose();
    CHECK(c.reset(base));

    arm_ctrl::WrenchVec wrench = arm_ctrl::WrenchVec::Zero();
    wrench[5] = 2.0;  // 单拍角速度 0.08 rad/s、角位移 1.6e-4 rad
    arm_ctrl::Pose target;
    arm_ctrl::TwistVec twist;
    // 可行参考绕 z 轴落后 0.3 rad：虚拟目标超前，滞后远超阈值。
    arm_ctrl::Pose feasible = base;
    feasible.linear() = Eigen::AngleAxisd(-0.3, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
                        base.linear();
    CHECK(c.update(wrench, feasible, target, twist) == AdmittanceStatus::Pullback);
    // 回拉量 = min(8·0.3, 0.2)·dt = 0.2·0.002 = 4e-4 rad，作用在转动向量 z 分量上。
    CHECK(std::abs(c.displacement()[5] - (1.6e-4 - 4e-4)) < 1e-9);
    CHECK(c.displacement().head<3>().isZero(0.0));  // 平移不受影响
    // 向外的角速度分量已被清除：下一拍无外力时角位移只按回拉速度继续收敛。
    const double after_first = c.displacement()[5];
    CHECK(c.update(arm_ctrl::WrenchVec::Zero(), feasible, target, twist) == AdmittanceStatus::Pullback);
    CHECK(std::abs(c.displacement()[5] - (after_first - 4e-4)) < 1e-9);
}

// 功能：滞后持续超限达到 lag_freeze_time_s 后冻结积分，冻结期间输出保持且旋量为零。
void testPullbackFreeze() {
    std::printf("[6d] 滞后持续超限冻结\n");
    AdmittanceParams p = makeParams(1.0, 0.0, 0.0);
    p.max_vel_trans = 100.0;
    p.pullback_gain = 8.0;
    p.pullback_vel_trans = 0.05;
    p.lag_freeze_trans = 0.02;
    p.lag_freeze_time_s = 0.5;
    AdmittanceController c(p);
    const arm_ctrl::Pose base = makeBasePose();
    CHECK(c.reset(base));

    arm_ctrl::WrenchVec wrench = arm_ctrl::WrenchVec::Zero();
    wrench[0] = 1e4;
    arm_ctrl::Pose target;
    arm_ctrl::TwistVec twist;
    bool frozen_seen = false;
    int steps = 0;
    for (; steps < 400 && !frozen_seen; ++steps) {
        const auto status = c.update(wrench, base, target, twist);
        if (status == AdmittanceStatus::Frozen) frozen_seen = true;
    }
    CHECK(frozen_seen);
    CHECK(c.frozen());
    CHECK(c.lagExceedTime() >= p.lag_freeze_time_s - 1e-9);
    CHECK(steps >= 250 && steps <= 252);  // 0.5 s / 2 ms

    // 冻结后不再积分：状态与输出保持不变、旋量为零。
    const arm_ctrl::Vec6 x_frozen = c.displacement();
    arm_ctrl::Pose again;
    arm_ctrl::TwistVec twist_again;
    CHECK(c.update(wrench, base, again, twist_again) == AdmittanceStatus::Frozen);
    CHECK((c.displacement() - x_frozen).isZero(0.0));
    CHECK(twist_again.isZero(0.0));
    CHECK((again.matrix() - target.matrix()).norm() < 1e-12);

    c.resume();
    CHECK(!c.frozen());
}

// 功能：可行参考含非有限值时整拍拒绝，状态与输出保持上一拍。
void testPullbackInvalidFeasible() {
    std::printf("[6e] 非法可行参考\n");
    AdmittanceParams p = makeParams(1.0, 0.0, 0.0);
    p.pullback_gain = 8.0;
    AdmittanceController c(p);
    const arm_ctrl::Pose base = makeBasePose();
    CHECK(c.reset(base));
    arm_ctrl::WrenchVec wrench = arm_ctrl::WrenchVec::Zero();
    wrench[0] = 10.0;
    arm_ctrl::Pose target;
    arm_ctrl::TwistVec twist;
    CHECK(c.update(wrench, base, target, twist) == AdmittanceStatus::Ok);
    const arm_ctrl::Vec6 x_prev = c.displacement();
    const arm_ctrl::TwistVec v_prev = c.velocity();

    arm_ctrl::Pose invalid = base;
    invalid.translation().y() = std::numeric_limits<double>::quiet_NaN();
    arm_ctrl::Pose keep = target;
    arm_ctrl::TwistVec keep_twist = twist;
    CHECK(c.update(wrench, invalid, keep, keep_twist) == AdmittanceStatus::InvalidInput);
    CHECK(keep.matrix() == target.matrix());
    CHECK(keep_twist == twist);
    CHECK(c.displacement() == x_prev);
    CHECK(c.velocity() == v_prev);
}

// 功能：热路径零堆分配（需以 -DEIGEN_RUNTIME_NO_MALLOC 编译）。
void testNoHeap() {
#ifdef EIGEN_RUNTIME_NO_MALLOC
    std::printf("[9] 零堆分配\n");
    AdmittanceController c(makeParams(1.0, 20.0, 100.0));
    CHECK(c.reset(makeBasePose()));
    arm_ctrl::WrenchVec wrench = arm_ctrl::WrenchVec::Zero();
    wrench[0] = 5.0;
    arm_ctrl::Pose target;
    arm_ctrl::TwistVec twist;
    Eigen::internal::set_is_malloc_allowed(false);
    for (int i = 0; i < 1000; ++i) {
        (void)c.update(wrench, target, twist);
    }
    // 在线改参同样应在零分配约束下完成
    c.setGains(makeParams(2.0, 40.0, 400.0));
    (void)c.update(wrench, target, twist);
    Eigen::internal::set_is_malloc_allowed(true);
#else
    std::printf("[9] 零堆分配（跳过：未定义 EIGEN_RUNTIME_NO_MALLOC）\n");
#endif
}

// 功能：单拍 update 耗时统计（2ms 周期语义下纯计算开销）。
void testPerformance() {
    std::printf("[10] 单拍耗时\n");
    AdmittanceController c(makeParams(1.0, 20.0, 100.0));
    CHECK(c.reset(makeBasePose()));
    arm_ctrl::WrenchVec wrench = arm_ctrl::WrenchVec::Zero();
    wrench[0] = 5.0;
    arm_ctrl::Pose target;
    arm_ctrl::TwistVec twist;
    const int n = 200000;
    std::vector<double> us;
    us.reserve(static_cast<std::size_t>(n));
    for (int i = 0; i < 1000; ++i) {
        (void)c.update(wrench, target, twist);  // 预热
    }
    for (int i = 0; i < n; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        (void)c.update(wrench, target, twist);
        const auto t1 = std::chrono::steady_clock::now();
        us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    std::sort(us.begin(), us.end());
    auto q = [&](double p) { return us[static_cast<std::size_t>(p * (us.size() - 1))]; };
    double sum = 0.0;
    for (double x : us) sum += x;
    std::printf("    update: mean=%.3f p50=%.3f p99=%.3f p99.9=%.3f max=%.3f us (n=%d)\n",
                sum / us.size(), q(0.5), q(0.99), q(0.999), us.back(), n);
}

}  // namespace

int main() {
    testValidationAndStates();
    testDiscreteStability();
    testSteadyState();
    testVelocityCap();
    testAnisotropy();
    testRotation();
    testRotationLeashAndTwist();
    testLeash();
    testPullbackTranslation();
    testPullbackRotation();
    testPullbackFreeze();
    testPullbackInvalidFeasible();
    testFreezeResume();
    testSetGains();
    testOverflowRecovery();
    testNormOverflow();
    testRotationVelocityExtremes();
    testTinyFirstRotation();
    testClampUnderflow();
    testNoHeap();
    testPerformance();

    if (g_failures == 0) {
        std::printf("admittance controller tests: ALL PASSED\n");
        return 0;
    }
    std::printf("admittance controller tests: %d failure(s)\n", g_failures);
    return 1;
}
