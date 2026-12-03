// 主控仿真演示程序：加载学校双臂 URDF 与 MuJoCo 场景，
// 控制左臂末端在 YZ 平面沿圆周轨迹运动（支持局部微分位置控制与带限时 IK 力矩控制），右臂保持 home。
// 同时每拍更新胶囊自碰撞监控，并在视图中叠加胶囊包络与最近距离（仅监控显示，不参与物理与控制）。
#include "collision/school_collision.hpp"
#include "support/school_viewer.hpp"
#include "school_arm.hpp"
#include "urdf_arm.hpp"

#include <arm_ctrl/inverse_kinematics.hpp>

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

// 功能：懒加载并返回左臂 URDF 运动学参数与原始关节信息（线程局部静态单例）。
// 输入：无（使用编译期宏 ARM_URDF_PATH 指定的 URDF 文件，链路为 base_link -> left_eef）。
// 输出：左臂 7 轴运动学参数及 URDF 原始关节名、非对称角度上下限的只读引用。
const arm_urdf::KinematicsParams<7>& leftKinematics() {
    static const auto kinematics =
        arm_urdf::loadUrdfKinematics<7>(ARM_URDF_PATH, "base_link", "left_eef");
    return kinematics;
}

// 功能：懒加载并返回左臂 7 轴 ArmControl 运动学模型单例。
// 输入：无（依赖 leftKinematics() 提供的参数）。
// 输出：构造完成的 RobotModelFor<7> 只读引用，用于正运动学、雅可比矩阵与逆运动学计算。
const arm_ctrl::RobotModelFor<7>& leftModel() {
    static const arm_ctrl::RobotModelFor<7> model(leftKinematics().params);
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
    const auto& joints = leftKinematics().joints;
    for (int j = 0; j < next.size(); ++j) {
        const auto& joint = joints[j];
        const double bounded = std::clamp(next[j], joint.lower_rad, joint.upper_rad);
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
// 输入：arm（未使用）、scene - 当前渲染场景、hud - 追加到左上角状态栏的文本。
// 输出：无。
void overlayCapsules(const school::SchoolArm&, mjvScene& scene, std::string& hud) {
    g_monitor.overlay(scene, hud);
}

// 功能：Viewer 每个仿真步调用一次的控制回调函数；前 7 轴控制左臂画圆，后 7 轴保持 home 目标。
// 输入：
//   arm  - 双臂 MuJoCo 仿真封装；
//   mode - 当前在界面中选择的控制模式（Position 或 Torque）。
// 输出：无返回值（推进仿真一步并更新一次自碰撞监控）。
void control(school::SchoolArm& arm, Mode mode) {
    const auto& home = leftModel().home();
    static ControlState state{home, home};
    const double time = arm.time();
    if (time == 0.0) {
        // 仿真复位（按键 R）后重置内部参考与暖启动缓存。
        state.position_active = false;
        state.last_torque_ik_solution = home;
    }

    const auto reference = circleReference(time);
    if (mode == Mode::Position) {
        stepPositionControl(arm, reference, state);
    } else {
        state.position_active = false;
        stepTorqueControl(arm, reference.pose, state.last_torque_ik_solution);
    }

    // 每拍同步更新胶囊自碰撞监控：首次调用时从模型构建包络，之后只做距离计算。
    g_monitor.update(arm);
}

}  // namespace

// 功能：程序主入口，委托给可视化外框启动仿真与控制循环。
// 输入：argc/argv - 命令行参数（可选指定 scene.xml 路径及 --info / --preview out.ppm）。
// 输出：进程退出码（0 为正常退出，1 为异常失败）。
int main(int argc, char** argv) {
    return showSchool(argc, argv, control, overlayCapsules);
}
