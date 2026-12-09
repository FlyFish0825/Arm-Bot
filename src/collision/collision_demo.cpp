// PC 自碰撞原型演示（机身 + 双臂，外部障碍交给上位机）：
//   1. 通过 school_collision 模块从 MuJoCo 模型拟合机身与双臂各连杆的球/胶囊包络；
//   2. 每个仿真步（dt = 2 ms）更新全部有效胶囊对的表面距离，统计最小值与耗时；
//   3. 在 MuJoCo 视图中以半透明胶囊绘制包络，按安全距离着色（绿=安全、黄=警告、红=停止），HUD 显示最近距离。
// 坐标系与单位：世界系（= base_link 系）；长度 [m]、角度 [rad]、耗时 [us]。
// 说明：胶囊几何仅用于显示与监控，不参与 MuJoCo 物理碰撞；演示轨迹沿用主程序的位置/力矩圆周控制。
#include "collision/school_collision.hpp"
#include "generated/left_arm_model.hpp"
#include "support/school_viewer.hpp"
#include "school_arm.hpp"

#include <arm_ctrl/kinematics/inverse_kinematics.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {

// 左臂 7 轴关节向量类型别名（单位：[rad]）。
using LeftJoints = arm_ctrl::JointVecFor<7>;

// ---- 演示轨迹与控制：原型阶段复制自 src/main.cpp（位置/力矩两种模式），后续稳定后再抽取公共模块 ----

// 笛卡尔空间参考状态：目标末端位姿与前馈速度。
struct CartesianReference {
    arm_ctrl::Pose pose;       // 期望末端位姿（相对 base_link/世界系，平移 [m]）。
    arm_ctrl::TwistVec twist;  // 期望世界系六维速度旋量：[线速度 m/s, 角速度 rad/s]。
};

// 控制循环跨步持久化状态。
struct ControlState {
    LeftJoints position_reference;       // 位置模式下每拍积分更新的关节参考角 [rad]。
    LeftJoints last_torque_ik_solution;  // 力矩模式下上一拍收敛的 IK 解 [rad]。
    bool position_active = false;        // 位置模式激活标志。
};

// 功能：返回编译进程序的左臂模型数据。
const arm_ctrl::RobotModelData<7>& leftModelData() {
    return school_model::left_arm();
}

// 功能：懒加载左臂 7 轴 ArmControl 运动学模型单例。
const arm_ctrl::RobotModelFor<7>& leftModel() {
    static const arm_ctrl::RobotModelFor<7> model(leftModelData().params);
    return model;
}

// 功能：生成左臂末端圆周参考轨迹（位置 + 前馈速度），保持初始姿态，在 YZ 平面画圆。
// 输入：time - 当前仿真时间 [s]。
// 输出：t 时刻的笛卡尔参考（半径 50 mm、角速度 1 rad/s、圆心沿 Y 内移 100 mm）。
CartesianReference circleReference(double time) {
    constexpr double radius = 0.05;         // 圆周轨迹半径 [m]。
    constexpr double inward_offset = 0.1;   // 圆心相对 home 位姿沿 Y 向内偏移 [m]。
    const auto& model = leftModel();
    static const auto home_pose = model.kinematics(model.home()).T_world_tool;
    const double cos_phase = std::cos(time);
    const double sin_phase = std::sin(time);
    CartesianReference reference{home_pose, arm_ctrl::TwistVec::Zero()};
    reference.pose.translation().y() += radius * cos_phase - inward_offset;
    reference.pose.translation().z() -= radius * sin_phase;
    reference.twist[1] = -radius * sin_phase;
    reference.twist[2] = -radius * cos_phase;
    return reference;
}

// 功能：局部微分位置步进规划器（与主程序一致）：单步阻尼最小二乘求关节速度并限速积分。
LeftJoints localPositionStep(const CartesianReference& reference, const LeftJoints& q_ref, double dt) {
    constexpr double max_joint_rpm = 10.0;  // 允许的最大关节转速上限 [rpm]。
    constexpr double max_reference_speed = 0.9 * max_joint_rpm * 6.283185307179586 / 60.0;  // [rad/s]
    constexpr double pose_gain = 8.0;       // 笛卡尔位姿误差反馈增益 [1/s]。

    const arm_ctrl::IKParamsFor<7> params;
    const auto& model = leftModel();
    const auto kin = model.kinematics(q_ref);
    const auto pose_error = arm_ctrl::detail::poseError(reference.pose, kin.T_world_tool);
    const arm_ctrl::TwistVec desired_twist = reference.twist + pose_gain * pose_error;
    const auto weighted_twist = arm_ctrl::detail::weightedError(desired_twist, params.rot_weight);
    auto jacobian = model.toolJacobian(kin);
    jacobian.bottomRows<3>() *= params.rot_weight;

    LeftJoints dq;
    if (!arm_ctrl::detail::solveIncrement(jacobian, weighted_twist, arm_ctrl::IKMode::FixedDLS, params, dq)) {
        return q_ref;
    }

    const double peak_speed = dq.cwiseAbs().maxCoeff();
    const double scale = peak_speed > max_reference_speed ? max_reference_speed / peak_speed : 1.0;
    const double max_step = max_reference_speed * dt;
    LeftJoints next = q_ref + (scale * dt) * dq;
    const auto& data = leftModelData();
    for (int j = 0; j < next.size(); ++j) {
        const double bounded = std::clamp(next[j], data.lower_rad[j], data.upper_rad[j]);
        next[j] = std::clamp(bounded, q_ref[j] - max_step, q_ref[j] + max_step);
    }
    return next;
}

// 功能：执行一拍位置控制并下发 14 轴位置指令（右臂保持 home）。
void stepPositionControl(school::SchoolArm& arm, const CartesianReference& reference, ControlState& state) {
    if (!state.position_active) {
        state.position_reference = arm.q().head<7>();
        state.position_active = true;
    }
    state.position_reference = localPositionStep(reference, state.position_reference, arm.dt());
    auto q_ref = arm.home();
    q_ref.head<7>() = state.position_reference;
    arm.stepPosition(q_ref);
}

// 功能：执行一拍力矩控制：带限位投影与时间预算的 IK 求目标关节角，再偏置力补偿 + 关节 PD 下发。
void stepTorqueControl(school::SchoolArm& arm, const arm_ctrl::Pose& target, LeftJoints& last_solution) {
    arm_ctrl::IKParamsFor<7> ik_params;
    ik_params.enforce_limits = true;
    ik_params.time_budget_us = 2000.0;
    LeftJoints candidate;
    const auto ik_status = arm_ctrl::inverseKinematics(
        leftModel(), target, last_solution, candidate, arm_ctrl::IKMode::FixedDLS, ik_params);
    if (ik_status == arm_ctrl::IKStatus::Converged) {
        last_solution = candidate;
    }

    auto q_ref = arm.home();
    q_ref.head<7>() = last_solution;
    const auto q = arm.q();
    const auto dq = arm.dq();
    const auto bias = arm.bias();
    constexpr double kp = 60.0;  // 关节位置比例增益 [N·m/rad]。
    constexpr double kd = 6.0;   // 关节速度阻尼增益 [N·m·s/rad]。
    school::Vector tau = bias + kp * (q_ref - q) - kd * dq;
    const auto& torque_limit = arm.torqueLimit();
    for (int i = 0; i < school::kDof; ++i) {
        tau[i] = std::clamp(tau[i], -torque_limit[i], torque_limit[i]);
    }
    arm.stepTorque(tau);
}

// 自碰撞监控器（单实例演示程序）。
school_collision::Monitor g_monitor;

// 功能：渲染叠加回调：绘制胶囊包络与自碰撞状态文本（由 school_collision 模块提供）。
// 输入：arm - 当前双臂姿态；scene - 渲染场景；hud - 状态文字；refresh - 是否刷新暂停姿态的距离。
// 输出：向场景添加显示几何体并追加状态文字。
void overlayCapsules(const school::SchoolArm& arm, mjvScene& scene, std::string& hud, bool refresh) {
    if (refresh) {
        g_monitor.update(arm, false);
    }
    g_monitor.overlay(scene, hud);
}

// 功能：控制回调：按位置、力矩或手动模式推进一拍，并更新自碰撞距离统计。
// 输入：arm - 双臂仿真对象；mode - 当前控制模式；restart - 是否从界面改变的状态重新建立控制参考。
// 输出：无。
void control(school::SchoolArm& arm, Mode mode, bool restart) {
    const auto& home = leftModel().home();
    static ControlState state{home, home};
    const double time = arm.time();
    if (restart || time == 0.0) {
        state.position_active = false;
        state.last_torque_ik_solution = arm.q().head<7>();
    }

    if (mode == Mode::Manual) {
        arm.step();  // 使用 Control 面板写入的电机力矩。
    } else if (mode == Mode::Position) {
        stepPositionControl(arm, circleReference(time), state);
    } else {
        state.position_active = false;
        stepTorqueControl(arm, circleReference(time).pose, state.last_torque_ik_solution);
    }
    g_monitor.update(arm);
}

// 功能：程序结束前打印自碰撞统计汇总。
void printSummary() {
    std::printf("\n[自碰撞统计]\n");
    if (!g_monitor.ready()) {
        std::printf("  原型未初始化（未运行仿真步）\n");
        return;
    }
    const auto& stats = g_monitor.stats();
    const double mean_us = stats.ticks > 0 ? stats.total_us / static_cast<double>(stats.ticks) : 0.0;
    const double rate_hz = stats.control_dt > 0.0 ? 1.0 / stats.control_dt : 0.0;
    std::printf("  刚体 %zu / 胶囊 %zu / 有效胶囊对 %zu；距离更新 %ld 拍（%.0f Hz）\n",
                g_monitor.bodyCount(), g_monitor.capsuleCount(), g_monitor.pairCount(),
                stats.ticks, rate_hz);
    std::printf("  单拍距离计算耗时: mean %.2f us, max %.2f us\n", mean_us, stats.max_us);
    if (stats.run_min.capsule_a >= 0) {
        std::printf("  全程最小表面距离 %.4f m（%s）\n", stats.run_min.distance,
                    stats.run_min_pair.c_str());
    }
    std::printf("  着色阈值: 红 < %.0f mm, 黄 < %.0f mm\n", 1000.0 * school_collision::kStopDistance,
                1000.0 * school_collision::kWarnDistance);
}

}  // namespace

// 功能：程序入口：启动带胶囊自碰撞可视化的双臂仿真。
// 输入：argc/argv - 命令行参数（可选 [scene.xml] [--info | --preview out.ppm | --simple]）。
// 输出：正常退出返回 0；加载或运行异常返回 1。
int main(int argc, char** argv) {
    const int result = showSchool(argc, argv, control, overlayCapsules);
    printSummary();
    return result;
}
