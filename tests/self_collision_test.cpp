// 自碰撞监控验证程序：合成胶囊数学检查、脚本位姿逼近（跨臂/躯干）、阈值预警与单拍耗时统计。
// 用途：验证 school_collision 胶囊监控在学校双臂模型上的检测正确性与实时性。
// 单位：长度 [m]、角度 [rad]、耗时 [us]；世界系 = base_link 系。
// 判定：数学自检通过、逼近过程出现警告/停机阈值穿越、单拍平均耗时低于 2 ms（500 Hz 周期）时返回 0。
#include "collision/school_collision.hpp"
#include "school_arm.hpp"

#include <arm_ctrl/kinematics/inverse_kinematics.hpp>
#include <arm_ctrl/io/urdf_model.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace {

// 功能：构造一个胶囊（端点 a、b 与半径 r，单位 m）。
self_collision::Capsule makeCapsule(const Eigen::Vector3d& a, const Eigen::Vector3d& b, double r) {
    self_collision::Capsule capsule;
    capsule.a = a;
    capsule.b = b;
    capsule.radius = r;
    return capsule;
}

// 功能：胶囊距离数学自检：重叠球、平行线段、垂直线段交叉三种解析可验证情形。
// 输入：无。
// 输出：全部通过返回 true；任一失败时打印期望/实际值并返回 false。
bool checkCapsuleMath() {
    bool ok = true;
    const auto expect = [&ok](const char* name, double actual, double expected) {
        const bool pass = std::abs(actual - expected) < 1e-9;
        std::printf("  [%s] %s: 实际 %.6f m，期望 %.6f m\n", pass ? "通过" : "失败", name, actual,
                    expected);
        ok = ok && pass;
    };
    // 1. 两个球心距 0.15 m、半径各 0.10 m：表面距离 = 0.15 - 0.20 = -0.05 m（穿透）。
    const auto sphere_a = makeCapsule({0, 0, 0}, {0, 0, 0}, 0.10);
    const auto sphere_b = makeCapsule({0.15, 0, 0}, {0.15, 0, 0}, 0.10);
    expect("重叠球", self_collision::capsuleDistance(sphere_a, sphere_b), -0.05);
    // 2. 两条平行线段相距 0.30 m、半径各 0.05 m：表面距离 = 0.30 - 0.10 = 0.20 m。
    const auto line_a = makeCapsule({0, 0, 0}, {1, 0, 0}, 0.05);
    const auto line_b = makeCapsule({0, 0.3, 0}, {1, 0.3, 0}, 0.05);
    expect("平行线段", self_collision::capsuleDistance(line_a, line_b), 0.20);
    // 3. 两条中点相交的垂直线段、半径各 0.05 m：轴线距离 0，表面距离 = -0.10 m。
    const auto cross_a = makeCapsule({0, -0.5, 0}, {0, 0.5, 0}, 0.05);
    const auto cross_b = makeCapsule({-0.5, 0, 0}, {0.5, 0, 0}, 0.05);
    expect("垂直线段交叉", self_collision::capsuleDistance(cross_a, cross_b), -0.10);
    return ok;
}

// 功能：用 ArmControl IK 把左臂末端移动到目标位姿，并把解写回 MuJoCo qpos 后前向计算。
// 输入：
//   arm    - 双臂仿真对象（qpos 将被改写并执行 mj_forward）；
//   model  - 左臂 7 轴 ArmControl 模型；
//   target - 末端目标位姿（base_link/世界系）；
//   seed   - 上一拍 IK 解（暖启动；收敛时就地更新）。
// 输出：IK 收敛状态；未收敛时保持原位姿不变。
arm_ctrl::IKStatus moveLeftArm(school::SchoolArm& arm, const arm_ctrl::RobotModelFor<7>& model,
                               const arm_ctrl::Pose& target, arm_ctrl::JointVecFor<7>& seed) {
    arm_ctrl::IKParamsFor<7> ik_params;
    ik_params.enforce_limits = true;
    ik_params.time_budget_us = 5000.0;
    arm_ctrl::JointVecFor<7> candidate;
    const auto status = arm_ctrl::inverseKinematics(model, target, seed, candidate,
                                                    arm_ctrl::IKMode::FixedDLS, ik_params);
    if (status != arm_ctrl::IKStatus::Converged) {
        return status;
    }
    seed = candidate;
    for (int i = 0; i < 7; ++i) {
        const int joint = mj_name2id(arm.model(), mjOBJ_JOINT, school::kJointNames[i]);
        arm.data()->qpos[arm.model()->jnt_qposadr[joint]] = candidate[i];
    }
    mj_forward(arm.model(), arm.data());
    return status;
}

// 功能：沿直线插值目标位姿逼近并逐点测量最小胶囊距离，统计阈值穿越情况。
// 输入：
//   arm     - 双臂仿真对象；
//   monitor - 已构建的自碰撞监控器；
//   model   - 左臂 ArmControl 模型；
//   start   - 起始末端位姿（保持其姿态）；
//   goal    - 终点平移位置 [m]；
//   steps   - 插值点数（含起终点）。
// 输出：通过 out 返回首末最小距离 [m]、是否触发警告/停机阈值及最小距离对文本。
struct ApproachResult {
    double first_distance = 0.0;  // 起点最小距离 [m]。
    double final_distance = 0.0;  // 终点最小距离 [m]。
    bool warned = false;          // 是否出现过 0 < d < 警告阈值。
    bool stopped = false;         // 是否出现过 d < 停机阈值。
    std::string final_pair;       // 终点最小距离对应的刚体对。
};

ApproachResult runApproach(school::SchoolArm& arm, school_collision::Monitor& monitor,
                           const arm_ctrl::RobotModelFor<7>& model, const arm_ctrl::Pose& start,
                           const Eigen::Vector3d& goal, int steps) {
    ApproachResult result;
    arm_ctrl::JointVecFor<7> seed = model.home();
    const Eigen::Vector3d origin = start.translation();
    for (int i = 0; i < steps; ++i) {
        const double t = steps > 1 ? static_cast<double>(i) / (steps - 1) : 1.0;
        arm_ctrl::Pose target = start;
        target.translation() = (1.0 - t) * origin + t * goal;
        const auto status = moveLeftArm(arm, model, target, seed);
        monitor.update(arm);
        const double distance = monitor.stats().last_min.distance;
        if (i == 0) {
            result.first_distance = distance;
        }
        result.final_distance = distance;
        result.final_pair = monitor.lastMinPairText();
        result.warned = result.warned || (distance > 0.0 && distance < school_collision::kWarnDistance);
        result.stopped = result.stopped || (distance < school_collision::kStopDistance);
        std::printf("  t=%.2f  IK=%s  d=%7.4f m  (%s)\n", t,
                    status == arm_ctrl::IKStatus::Converged ? "收敛" : "未收敛", distance,
                    monitor.lastMinPairText().c_str());
    }
    return result;
}

}  // namespace

// 功能：程序入口：执行数学自检、两段逼近测试与单拍耗时统计，并输出总体结论。
// 输入：argc/argv - 未使用（模型路径由编译期宏 ARM_SCENE_PATH / ARM_URDF_PATH 指定）。
// 输出：全部判定通过返回 0，否则返回 1。
int main(int /*argc*/, char** /*argv*/) {
    bool ok = true;

    std::printf("=== 1. 胶囊距离数学自检 ===\n");
    ok = checkCapsuleMath() && ok;

    std::printf("\n=== 2. 加载模型并构建监控器 ===\n");
    school::SchoolArm arm(ARM_SCENE_PATH);
    school_collision::Monitor monitor;
    monitor.build(*arm.model());
    if (!monitor.ready()) {
        std::printf("失败: 监控器未就绪\n");
        return 1;
    }

    const auto urdf_params =
        arm_ctrl::urdf::importUrdfModel<7>(ARM_URDF_PATH, "base_link", "left_eef");
    arm_ctrl::RobotModelFor<7> left_model(urdf_params.params);
    const arm_ctrl::Pose home_pose = left_model.kinematics(left_model.home()).T_world_tool;

    std::printf("\n=== 3. 左臂末端逼近右臂末端 ===\n");
    const Eigen::Vector3d right_tool = arm.rightToolPose().translation();
    const auto cross = runApproach(arm, monitor, left_model, home_pose, right_tool, 9);
    const bool cross_closed = cross.final_distance < cross.first_distance - 0.10;
    std::printf("  首末距离 %.4f -> %.4f m；警告阈值穿越=%s 停机阈值穿越=%s\n",
                cross.first_distance, cross.final_distance, cross.warned ? "是" : "否",
                cross.stopped ? "是" : "否");
    std::printf("  [%s] 跨臂逼近使距离显著减小（要求 > 0.10 m 降幅）\n", cross_closed ? "通过" : "失败");
    ok = cross_closed && ok;

    std::printf("\n=== 4. 左臂末端逼近躯干立柱 ===\n");
    arm.reset();
    const Eigen::Vector3d torso_target(0.0, 0.10, 1.00);  // 躯干立柱内部的目标点 [m]。
    const auto torso = runApproach(arm, monitor, left_model, home_pose, torso_target, 9);
    const bool torso_closed = torso.final_distance < torso.first_distance - 0.10;
    std::printf("  首末距离 %.4f -> %.4f m；警告阈值穿越=%s 停机阈值穿越=%s\n",
                torso.first_distance, torso.final_distance, torso.warned ? "是" : "否",
                torso.stopped ? "是" : "否");
    std::printf("  [%s] 躯干逼近使距离显著减小（要求 > 0.10 m 降幅）\n", torso_closed ? "通过" : "失败");
    ok = torso_closed && ok;

    std::printf("\n=== 5. 单拍耗时统计（home 位姿连续 1000 拍）===\n");
    arm.reset();
    constexpr int kTimingTicks = 1000;  // 计时拍数。
    double max_us = 0.0;
    double total_us = 0.0;
    for (int i = 0; i < kTimingTicks; ++i) {
        monitor.update(arm);
        const double tick_us = monitor.stats().last_us;
        total_us += tick_us;
        max_us = std::max(max_us, tick_us);
    }
    const double mean_us = total_us / kTimingTicks;
    const bool realtime = mean_us < 2000.0;
    std::printf("  平均 %.1f us，最大 %.1f us（目标：均值 < 2000 us，500 Hz 周期）\n", mean_us, max_us);
    std::printf("  [%s] 单拍实时性\n", realtime ? "通过" : "失败");
    ok = realtime && ok;

    const bool warned = cross.warned || torso.warned;
    const bool stopped = cross.stopped || torso.stopped;
    std::printf("  [%s] 逼近过程出现警告阈值预警（d < %.0f mm）\n", warned ? "通过" : "失败",
                1000.0 * school_collision::kWarnDistance);
    std::printf("  [%s] 逼近过程出现停机阈值触发（d < %.0f mm）\n", stopped ? "通过" : "失败",
                1000.0 * school_collision::kStopDistance);
    ok = warned && stopped && ok;

    std::printf("\n=== 结论：%s ===\n", ok ? "全部判定通过，可用于仿真安全监控" : "存在未通过项，见上表");
    return ok ? 0 : 1;
}
