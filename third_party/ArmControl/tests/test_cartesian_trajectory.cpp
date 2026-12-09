// CartesianTrajectory 单元测试：参数校验、未就绪保护、直线平移路径、姿态 slerp 路径、
// 速度限幅、终点到达、运动中换目标、起终点重合的平凡轨迹、非法目标保护与零堆分配。
// 单位：位置 [m]、姿态 [rad]、线速度 [m/s]、角速度 [rad/s]、周期 [s]。
// 判定：全部断言通过时返回 0，任一失败打印并返回 1。

#include "arm_ctrl/control/cartesian_trajectory.hpp"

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

using arm_ctrl::CartesianLimits;
using arm_ctrl::CartesianStepStatus;
using arm_ctrl::CartesianTrajectory;
using arm_ctrl::Pose;
using arm_ctrl::TwistVec;

constexpr double kDt = 0.002;

// 功能：构造默认笛卡尔运动约束（平移 0.25 m/s、转动 1 rad/s）。
CartesianLimits makeLimits() {
    CartesianLimits limits;
    limits.max_velocity_trans = 0.25;
    limits.max_acceleration_trans = 1.0;
    limits.max_jerk_trans = 10.0;
    limits.max_velocity_rot = 1.0;
    limits.max_acceleration_rot = 5.0;
    limits.max_jerk_rot = 50.0;
    return limits;
}

// 功能：构造位姿（平移 [m] + 绕 z 轴转角 [rad]）。
Pose makePose(double x, double y, double z, double angle_z) {
    Pose pose = Pose::Identity();
    pose.translation() << x, y, z;
    pose.linear() = Eigen::AngleAxisd(angle_z, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return pose;
}

// 功能：参数校验与未就绪保护。
void testValidation() {
    std::printf("[1] 参数校验与未就绪\n");
    bool thrown = false;
    try { CartesianTrajectory t(0.0, makeLimits()); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    auto bad = makeLimits();
    bad.max_velocity_trans = 0.0;
    thrown = false;
    try { CartesianTrajectory t(kDt, bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    auto nan_limits = makeLimits();
    nan_limits.max_jerk_rot = std::numeric_limits<double>::quiet_NaN();
    thrown = false;
    try { CartesianTrajectory t(kDt, nan_limits); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    CartesianTrajectory traj(kDt, makeLimits());
    Pose pose;
    TwistVec twist;
    CHECK(traj.update(pose, twist) == CartesianStepStatus::NotReady);  // 未 reset
    Pose invalid = Pose::Identity();
    invalid.translation().x() = std::numeric_limits<double>::quiet_NaN();
    CHECK(!traj.reset(invalid));
    CHECK(!traj.setTarget(Pose::Identity()));  // 未就绪时登记目标失败
}

// 功能：纯平移目标沿直线运动，速度不超限，终点精确到达。
void testStraightLine() {
    std::printf("[2] 直线平移\n");
    CartesianTrajectory traj(kDt, makeLimits());
    const Pose start = makePose(0.0, 0.0, 0.0, 0.0);
    const Pose target = makePose(0.3, 0.0, 0.0, 0.0);
    CHECK(traj.reset(start));
    CHECK(traj.setTarget(target));
    CHECK(std::abs(traj.translationLength() - 0.3) < 1e-12);
    CHECK(traj.rotationAngle() < 1e-12);

    Pose pose;
    TwistVec twist;
    double previous_x = -1.0;
    int steps = 0;
    bool finished = false;
    while (steps < 5000) {
        const auto status = traj.update(pose, twist);
        ++steps;
        if (status == CartesianStepStatus::SolverFailure) {
            CHECK(false);
            break;
        }
        CHECK(std::abs(pose.translation().y()) < 1e-12);  // 始终在直线上
        CHECK(std::abs(pose.translation().z()) < 1e-12);
        CHECK(pose.translation().x() >= previous_x - 1e-12);  // 单调前进
        previous_x = pose.translation().x();
        CHECK(twist.head<3>().norm() <= 0.25 * (1.0 + 1e-9));  // 线速度不超限
        CHECK(twist.head<3>().y() == 0.0 && twist.head<3>().z() == 0.0);  // 速度沿路径方向
        CHECK((pose.linear() - start.linear()).norm() < 1e-12);  // 姿态保持不变
        if (status == CartesianStepStatus::Finished) {
            finished = true;
            break;
        }
    }
    CHECK(finished);
    CHECK((pose.translation() - target.translation()).norm() < 1e-9);  // 终点精确到达
    CHECK(steps > 100);  // 0.3 m 按 0.25 m/s 限速不可能几拍走完
}

// 功能：纯姿态目标按测地线（绕固定轴匀速转动）插值，转动速度不超限。
void testSlerp() {
    std::printf("[3] 姿态 slerp\n");
    CartesianTrajectory traj(kDt, makeLimits());
    const Pose start = makePose(0.1, 0.2, 0.3, 0.0);
    const Pose target = makePose(0.1, 0.2, 0.3, 1.0);  // 绕 z 轴转 1 rad
    CHECK(traj.reset(start));
    CHECK(traj.setTarget(target));
    CHECK(traj.translationLength() < 1e-12);
    CHECK(std::abs(traj.rotationAngle() - 1.0) < 1e-12);

    Pose pose;
    TwistVec twist;
    double previous_angle = -1.0;
    bool finished = false;
    for (int i = 0; i < 5000; ++i) {
        const auto status = traj.update(pose, twist);
        if (status == CartesianStepStatus::SolverFailure) {
            CHECK(false);
            break;
        }
        const Eigen::AngleAxisd relative(pose.linear() * start.linear().transpose());
        CHECK(std::abs(std::abs(relative.axis().z()) - 1.0) < 1e-9);  // 转动轴保持为 z
        CHECK(relative.angle() >= previous_angle - 1e-12);           // 转角单调增加
        previous_angle = relative.angle();
        CHECK(twist.tail<3>().norm() <= 1.0 * (1.0 + 1e-9));          // 角速度不超限
        CHECK((pose.translation() - start.translation()).norm() < 1e-12);  // 平移不动
        if (status == CartesianStepStatus::Finished) {
            finished = true;
            break;
        }
    }
    CHECK(finished);
    CHECK((pose.linear() - target.linear()).norm() < 1e-9);
}

// 功能：平移与转动同时进行时，两组约束取较严格者，终点位姿与目标一致。
void testCombined() {
    std::printf("[4] 平移 + 转动合成\n");
    CartesianTrajectory traj(kDt, makeLimits());
    const Pose start = makePose(0.0, 0.0, 0.0, 0.0);
    const Pose target = makePose(0.2, 0.1, -0.05, 0.6);
    CHECK(traj.reset(start));
    CHECK(traj.setTarget(target));
    CHECK(std::abs(traj.translationLength() - (target.translation() - start.translation()).norm()) < 1e-12);
    CHECK(std::abs(traj.rotationAngle() - 0.6) < 1e-12);

    Pose pose;
    TwistVec twist;
    bool finished = false;
    for (int i = 0; i < 5000; ++i) {
        const auto status = traj.update(pose, twist);
        if (status == CartesianStepStatus::SolverFailure) {
            CHECK(false);
            break;
        }
        CHECK(twist.head<3>().norm() <= 0.25 * (1.0 + 1e-9));
        CHECK(twist.tail<3>().norm() <= 1.0 * (1.0 + 1e-9));
        if (status == CartesianStepStatus::Finished) {
            finished = true;
            break;
        }
    }
    CHECK(finished);
    CHECK((pose.translation() - target.translation()).norm() < 1e-9);
    CHECK((pose.linear() - target.linear()).norm() < 1e-9);
}

// 功能：起终点重合时无需时间缩放，首拍即完成且旋量为零。
void testTrivial() {
    std::printf("[5] 平凡轨迹\n");
    CartesianTrajectory traj(kDt, makeLimits());
    const Pose start = makePose(0.1, 0.0, 0.0, 0.2);
    CHECK(traj.reset(start));
    CHECK(traj.setTarget(start));
    CHECK(traj.translationLength() == 0.0 && traj.rotationAngle() == 0.0);

    Pose pose;
    TwistVec twist;
    CHECK(traj.update(pose, twist) == CartesianStepStatus::Finished);
    CHECK((pose.matrix() - start.matrix()).norm() < 1e-12);
    CHECK(twist.isZero(0.0));
}

// 功能：运动中换目标沿用当前位姿为新起点；非法目标不破坏原轨迹。
void testRetarget() {
    std::printf("[6] 运动中换目标与非法目标\n");
    CartesianTrajectory traj(kDt, makeLimits());
    const Pose start = makePose(0.0, 0.0, 0.0, 0.0);
    const Pose first = makePose(0.3, 0.0, 0.0, 0.0);
    CHECK(traj.reset(start));
    CHECK(traj.setTarget(first));

    Pose pose;
    TwistVec twist;
    for (int i = 0; i < 200; ++i) {
        CHECK(traj.update(pose, twist) == CartesianStepStatus::Working);
    }
    const double remaining_first = traj.translationLength();  // 路径长度按新起点重算
    CHECK(remaining_first > 0.0);

    Pose invalid = first;
    invalid.translation().y() = std::numeric_limits<double>::quiet_NaN();
    CHECK(!traj.setTarget(invalid));
    CHECK(std::abs(traj.translationLength() - remaining_first) < 1e-12);  // 原轨迹保持不变

    const Pose second = makePose(pose.translation().x(), 0.1, 0.0, 0.0);
    CHECK(traj.setTarget(second));
    CHECK(std::abs(traj.translationLength() - 0.1) < 1e-9);  // 新起点到新终点的距离
    bool finished = false;
    for (int i = 0; i < 5000; ++i) {
        const auto status = traj.update(pose, twist);
        if (status == CartesianStepStatus::SolverFailure) {
            CHECK(false);
            break;
        }
        if (status == CartesianStepStatus::Finished) {
            finished = true;
            break;
        }
    }
    CHECK(finished);
    CHECK((pose.translation() - second.translation()).norm() < 1e-9);
}

// 功能：热路径零堆分配（需 -DEIGEN_RUNTIME_NO_MALLOC；含重新规划路径）。
void testNoHeap() {
#ifdef EIGEN_RUNTIME_NO_MALLOC
    std::printf("[7] 零堆分配\n");
    CartesianTrajectory traj(kDt, makeLimits());
    Pose pose;
    TwistVec twist;
    Eigen::internal::set_is_malloc_allowed(false);
    for (int i = 0; i < 200; ++i) {
        if (i % 50 == 0) {
            (void)traj.reset(makePose(0.0, 0.0, 0.0, 0.0));
            (void)traj.setTarget(makePose(0.2, 0.05, 0.0, 0.3));
        }
        (void)traj.update(pose, twist);
    }
    Eigen::internal::set_is_malloc_allowed(true);
#else
    std::printf("[7] 零堆分配（跳过：未定义 EIGEN_RUNTIME_NO_MALLOC）\n");
#endif
}

}  // namespace

int main() {
    testValidation();
    testStraightLine();
    testSlerp();
    testCombined();
    testTrivial();
    testRetarget();
    testNoHeap();

    if (g_failures == 0) {
        std::printf("cartesian trajectory tests: ALL PASSED\n");
        return 0;
    }
    std::printf("cartesian trajectory tests: %d failure(s)\n", g_failures);
    return 1;
}
