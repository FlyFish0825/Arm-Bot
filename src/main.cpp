// 主控仿真演示程序：使用编译进程序的学校左臂模型数据与 MuJoCo 场景，
// 控制左臂末端在 YZ 平面沿圆周轨迹运动（支持局部微分位置控制与带限时 IK 力矩控制），右臂保持 home。
// 同时每拍更新胶囊自碰撞监控，并在视图中叠加胶囊包络与最近距离（仅监控显示，不参与物理与控制）。
#include "collision/school_collision.hpp"
#include "generated/left_arm_model.hpp"
#include "support/school_viewer.hpp"
#include "school_arm.hpp"

#include <arm_ctrl/kinematics/inverse_kinematics.hpp>

#include <algorithm>
#include <cmath>

namespace {

// 左臂 7 轴关节向量类型别名（单位：[rad]）。
using LeftJoints = arm_ctrl::JointVecFor<7>;

// 笛卡尔空间参考状态：描述目标末端位姿与前馈速度。
struct CartesianReference {
    arm_ctrl::Pose pose;       // 期望末端位姿（相对 base_link/世界系，平移单位 [m]）。
    arm_ctrl::TwistVec twist;  // 期望世界系六维速度旋量：[线速度 m/s, 角速度 rad/s]。
};

// 控制循环跨步持久化的内部状态，用于在仿真步与模式切换之间保持参考轨迹连续。
struct ControlState {
    LeftJoints position_reference;       // 位置控制模式下每拍积分更新的左臂关节参考角 [rad]。
    LeftJoints last_torque_ik_solution;  // 力矩控制模式下上一拍收敛的 IK 关节解（用作暖启动与兜底保持）[rad]。
    bool position_active = false;        // 位置模式激活标志；刚切入位置模式或重置时需从实测角重新初始化。
};

// 功能：返回编译进程序的左臂模型数据。
// 输入：无（数据来自 generated/left_arm_model.hpp，由 urdf_to_header 生成）。
// 输出：左臂 7 轴参数及原始关节名、非对称角度上下限的只读引用。
const arm_ctrl::RobotModelData<7>& leftModelData() {
    return school_model::left_arm();
}

// 功能：懒加载并返回左臂 7 轴 ArmControl 运动学模型单例。
// 输入：无（依赖 leftModelData() 提供的参数）。
// 输出：构造完成的 RobotModelFor<7> 只读引用，用于正运动学、雅可比矩阵与逆运动学计算。
const arm_ctrl::RobotModelFor<7>& leftModel() {
    static const arm_ctrl::RobotModelFor<7> model(leftModelData().params);
    return model;
}

// 功能：生成左臂末端圆周参考轨迹（位置 + 前馈速度），保持初始姿态不变，在 YZ 平面做圆周运动。
// 输入：
//   time - 当前仿真时间 [s]。
// 输出：t 时刻对应的 CartesianReference（含圆周目标位姿及切向线速度，角速度为零）。
CartesianReference circleReference(double time) {
    constexpr double radius = 0.05;         // 圆周轨迹半径 [m]。
    constexpr double inward_offset = 0.1;   // 圆心相对 home 位姿沿 Y 轴向内偏移量 [m]。
    const auto& model = leftModel();
    static const auto home_pose = model.kinematics(model.home()).T_world_tool;  // 零位末端位姿缓存。

    // 按角频率 1 rad/s 计算圆周相位及对应的位置、切向速度。
    const double cos_phase = std::cos(time);
    const double sin_phase = std::sin(time);
    CartesianReference reference{home_pose, arm_ctrl::TwistVec::Zero()};
    reference.pose.translation().y() += radius * cos_phase - inward_offset;
    reference.pose.translation().z() -= radius * sin_phase;
    reference.twist[1] = -radius * sin_phase;
    reference.twist[2] = -radius * cos_phase;
    return reference;
}

// 功能：局部微分位置步进规划器；在当前参考角处求单步阻尼最小二乘关节速度，限速并按真实 URDF 限位积分。
// 输入：
//   reference - 当前拍的笛卡尔期望位姿与前馈速度；
//   q_ref     - 上一拍左臂关节参考角 [rad]；
//   dt        - 控制步长 [s]。
// 输出：经过速度缩放、URDF 限位夹持及单步步长限制后的下一拍左臂关节参考角 [rad]；求解失败时保持 q_ref。
LeftJoints localPositionStep(const CartesianReference& reference, const LeftJoints& q_ref, double dt) {
    constexpr double max_joint_rpm = 10.0;  // 允许的最大关节转速上限 [rpm]。
    // 位置伺服的实测速度可超过参考速度，给跟踪超调留出 10% 余量。
    constexpr double max_reference_speed = 0.9 * max_joint_rpm * 6.283185307179586 / 60.0;  // [rad/s]
    constexpr double pose_gain = 8.0;  // 笛卡尔位姿误差反馈增益 [1/s]。

    // 1. 在 q_ref 处计算正运动学、位姿误差与加权任务空间期望旋量。
    const arm_ctrl::IKParamsFor<7> params;
    const auto& model = leftModel();
    const auto kin = model.kinematics(q_ref);
    const auto pose_error = arm_ctrl::detail::poseError(reference.pose, kin.T_world_tool);
    const arm_ctrl::TwistVec desired_twist = reference.twist + pose_gain * pose_error;
    const auto weighted_twist = arm_ctrl::detail::weightedError(desired_twist, params.rot_weight);
    auto jacobian = model.toolJacobian(kin);
    jacobian.bottomRows<3>() *= params.rot_weight;  // 角速度行乘以旋转权重以与 weighted_twist 对齐。

    // 2. 用 FixedDLS 求解瞬时关节速度 dq。
    LeftJoints dq;
    if (!arm_ctrl::detail::solveIncrement(jacobian, weighted_twist, arm_ctrl::IKMode::FixedDLS, params, dq)) {
        return q_ref;
    }

    // 3. 同比例缩小整组关节速度以保持末端方向不变，再按真实 URDF 关节区间与单步上限夹持。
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

// 功能：执行一拍位置控制；首拍或切回位置模式时从实测关节角对齐起点，随后积分并下发 14 轴位置指令。
// 输入：
//   arm       - 双臂仿真对象（读取当前关节角与步长，并下发位置指令）；
//   reference - 当前拍左臂末端笛卡尔参考状态；
//   state     - 跨步控制状态（会更新 position_reference 与 position_active）。
// 输出：无返回值（内部调用 arm.stepPosition 推进一个仿真步）。
void stepPositionControl(school::SchoolArm& arm, const CartesianReference& reference, ControlState& state) {
    if (!state.position_active) {
        // 首次进入或从力矩模式切换回来时，从实测关节角无缝接管参考轨迹。
        state.position_reference = arm.q().head<7>();
        state.position_active = true;
    }

    state.position_reference = localPositionStep(reference, state.position_reference, arm.dt());
    auto q_ref = arm.home();  // 右臂（后 7 轴）保持 home 零位。
    q_ref.head<7>() = state.position_reference;
    arm.stepPosition(q_ref);
}

// 功能：执行一拍力矩控制；使用带限位投影与时间预算的 IK 求目标关节角，再以偏置力补偿 + 关节 PD 计算力矩。
// 输入：
//   arm           - 双臂仿真对象（读取 q/dq/bias/torqueLimit 并下发力矩）；
//   target        - 当前拍左臂末端目标位姿；
//   last_solution - 上一拍左臂 IK 解（输入作暖启动；若本拍收敛则就地更新为新解）。
// 输出：无返回值（内部调用 arm.stepTorque 推进一个仿真步）。
void stepTorqueControl(school::SchoolArm& arm, const arm_ctrl::Pose& target, LeftJoints& last_solution) {
    // 1. 配置带限位投影与 2 ms 预算的单初值 IK，防止控制循环超时或走到限位外分支。
    arm_ctrl::IKParamsFor<7> ik_params;
    ik_params.enforce_limits = true;
    ik_params.time_budget_us = 2000.0;
    LeftJoints candidate;
    const auto ik_status = arm_ctrl::inverseKinematics(
        leftModel(), target, last_solution, candidate, arm_ctrl::IKMode::FixedDLS, ik_params);
    if (ik_status == arm_ctrl::IKStatus::Converged) {
        last_solution = candidate;
    }

    // 2. 拼装 14 轴关节目标，利用重力/科氏偏置力 + 关节 PD 计算控制力矩并限幅。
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

// 自碰撞胶囊监控器：与主程序同步运行的监控实例（仅显示与统计，不参与控制）。
school_collision::Monitor g_monitor;

// 功能：渲染叠加回调：绘制胶囊包络与自碰撞状态文本（由 school_collision 模块提供）。
// 输入：arm - 当前双臂姿态；scene - 渲染场景；hud - 状态文字；refresh - 是否刷新暂停姿态的距离。
// 输出：无。
void overlayCapsules(const school::SchoolArm& arm, mjvScene& scene, std::string& hud, bool refresh) {
    if (refresh) {
        g_monitor.update(arm, false);
    }
    g_monitor.overlay(scene, hud);
}

// 功能：Viewer 每个仿真步调用一次的控制回调函数；前 7 轴控制左臂画圆，后 7 轴保持 home 目标。
// 输入：
//   arm  - 双臂 MuJoCo 仿真封装；
//   mode - 当前的位置、力矩或手动控制模式；
//   restart - 界面改变姿态、历史状态或控制模式后，是否重新对齐控制参考。
// 输出：无返回值（推进仿真一步并更新一次自碰撞监控）。
void control(school::SchoolArm& arm, Mode mode, bool restart) {
    const auto& home = leftModel().home();
    static ControlState state{home, home};
    const double time = arm.time();
    if (restart || time == 0.0) {
        // 从界面载入的当前姿态建立控制起点，避免沿用调整前的关节参考。
        state.position_active = false;
        state.last_torque_ik_solution = arm.q().head<7>();
    }

    if (mode == Mode::Manual) {
        // 保留 Control 面板写入的执行器指令，直接推进一个物理步。
        arm.step();
    } else if (mode == Mode::Position) {
        stepPositionControl(arm, circleReference(time), state);
    } else {
        state.position_active = false;
        stepTorqueControl(arm, circleReference(time).pose, state.last_torque_ik_solution);
    }

    // 每拍同步更新胶囊自碰撞监控：首次调用时从模型构建包络，之后只做距离计算。
    g_monitor.update(arm);
}

}  // namespace

// 功能：程序主入口，委托给可视化外框启动仿真与控制循环。
// 输入：argc/argv - 命令行参数，可选指定场景路径和 --info / --preview out.ppm / --simple。
// 输出：进程退出码（0 为正常退出，1 为异常失败）。
int main(int argc, char** argv) {
    return showSchool(argc, argv, control, overlayCapsules);
}
