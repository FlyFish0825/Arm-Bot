// ArmControl 接口演示，按 main.cpp 的五项顺序组织。
// 原代码使用底座坐标系；这里的模型、工具雅可比和 IK 目标使用世界坐标系。
// 本文件作为独立示例编译。现有 viewer 负责仿真显示和下发指令。
// 第 1～4 项在程序启动时各演示一次。第 5 项由 viewer 每拍调用。

#include "arm_ctrl/inverse_kinematics.hpp"
#include "arm_ctrl/joint_demo.hpp"
#include "arm_ctrl/position_controller.hpp"
#include "arm_ctrl/robot_model.hpp"
#include "support/viewer.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <iomanip>
#include <iostream>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

namespace {

namespace ac = arm_ctrl;  // 下文 ac:: 表示 ArmControl 库的类型和接口。

const ac::RobotModel robot;  // 这份示例使用库内置的 UR5e 六轴参数。
ac::JointVec position_goal = robot.home();  // [rad] 启动时换成第 4 项得到的有效 IK 解。

// 功能：检查一次 IK 的返回状态，再用 FK 复算目标误差。
// 输入：label 是本次求解名称，status 是返回状态，q_solution 是关节解 [rad]。
// target_world 是目标工具点的世界系位姿。
// 输出：打印关节解、位置误差 [m] 和姿态角误差 [rad]。未收敛时抛出异常。
void showIkResult(const char* label, ac::IKStatus status, const ac::JointVec& q_solution,
                  const ac::Pose& target_world) {
    if (status != ac::IKStatus::Converged) {
        throw std::runtime_error(std::string(label) + " failed, IKStatus=" +
                                 std::to_string(static_cast<int>(status)));
    }
    const auto achieved = robot.kinematics(q_solution).T_world_tool;
    // 两个位姿使用同一世界系。相对旋转矩阵的转角就是姿态误差。
    const double position_error = (target_world.translation() - achieved.translation()).norm();
    const double angle_error =
        Eigen::AngleAxisd(target_world.linear() * achieved.linear().transpose()).angle();
    std::cout << label << " q [rad] = " << q_solution.transpose()
              << "\n  tool error [m, rad] = " << position_error << ", " << angle_error << '\n';
}

// 功能：按顺序演示 FK、雅可比、RNEA 与 IK。
// 输入：库内置的 UR5e Home 关节角和下面设置的演示速度、加速度。
// 返回：通过多初值 IK 限位检查的 JointVec，作为位置插补的目标关节角 [rad]。
ac::JointVec showAlgorithmCalls() {
    const ac::JointVec q = robot.home();
    ac::JointVec dq = ac::JointVec::Zero();
    ac::JointVec ddq = ac::JointVec::Zero();
    dq[0] = 0.20;   // J1 速度 [rad/s]，用来演示 J*dq 和科氏/离心项。
    ddq[1] = 0.30;  // J2 加速度 [rad/s²]，用来演示惯量力矩。

    // 1. 正运动学 forwardKinematics -> kinematics(q)
    // 输入 q 是按 J1～J6 排列的关节角 [rad]。
    // 返回的 kin 含六个连杆位姿、工具位姿以及生成该缓存的 q。
    // T_world_tool 左上 3×3 是旋转，最后一列的前三项是工具点位置 [m]。
    const ac::ArmKinematics kin = robot.kinematics(q);
    std::cout << "[1] forwardKinematics -> robot.kinematics(q)\n"
              << "Home q [rad] = " << q.transpose()
              << "\nT_world_tool =\n" << kin.T_world_tool.matrix() << "\n\n";

    // 2. 几何雅可比 computeJacobian -> toolJacobian(kin)
    // 输入第 1 步的缓存，返回 6×6 工具雅可比。
    // J*dq 前三项是世界系线速度 [m/s]，后三项是世界系角速度 [rad/s]。
    const ac::ToolJacobian J = robot.toolJacobian(kin);
    const ac::TwistVec tool_velocity = J * dq;
    std::cout << "[2] computeJacobian -> robot.toolJacobian(kin)\n"
              << "J =\n" << J << "\nJ*dq [m/s; rad/s] = " << tool_velocity.transpose() << "\n\n";

    // 3. 牛顿–欧拉递推 rnea -> inverseDynamics(kin, dq, ddq)
    // kin 提供 q，dq 是关节速度 [rad/s]，ddq 是要代入的关节加速度 [rad/s²]。
    // 返回刚体关节力矩 tau [N·m]。下面再分开取 M、C*dq、G，核对合成结果。
    const ac::JointVec tau = robot.inverseDynamics(kin, dq, ddq);
    const ac::JointMatrix M = robot.massMatrix(kin);
    const ac::JointVec C_dq = robot.velocityBias(kin, dq);
    const ac::JointVec G = robot.gravity(kin);
    const double residual = (tau - (M * ddq + C_dq + G)).norm();
    if (!tau.allFinite() || !std::isfinite(residual) || residual > 1e-10) {
        throw std::runtime_error("Inverse dynamics decomposition disagrees");
    }
    std::cout << "[3] rnea -> robot.inverseDynamics(kin, dq, ddq)\n"
              << "M [kg m^2] =\n" << M << "\nC*dq [N m] = " << C_dq.transpose()
              << "\nG [N m] = " << G.transpose() << "\ntau [N m] = " << tau.transpose()
              << "\n||tau - (M*ddq + C*dq + G)|| [N m] = " << residual << "\n\n";

    // 4. DLS 逆运动学。先用已知关节角生成一个可达的世界系工具目标。
    // 接上层任务时可直接传世界系目标 Pose。这里让 J2 相对 Home 增加 0.35 rad。
    ac::JointVec target_q = q;
    target_q[1] += 0.35;
    const ac::Pose target_world = robot.kinematics(target_q).T_world_tool;
    std::cout << "[4] inverseKinematics / inverseKinematicsMultiStart\n";
    // 同一个目标和初值分别试三种策略。Fixed 使用固定阻尼，Adaptive 用最小奇异值调整
    // 整体阻尼，Selective 则对各奇异方向分别调节阻尼。
    const std::array<std::pair<ac::IKMode, const char*>, 3> modes{{
        {ac::IKMode::FixedDLS, "FixedDLS"},
        {ac::IKMode::AdaptiveDLS, "AdaptiveDLS"},
        {ac::IKMode::SelectiveDLS, "SelectiveDLS"}
    }};
    for (const auto& [mode, name] : modes) {
        // q 是迭代初值，q_solution 是输出引用，status 表示是否达到位姿容差。
        ac::JointVec q_solution;
        const auto status = ac::inverseKinematics(robot, target_world, q, q_solution, mode);
        showIkResult(name, status, q_solution, target_world);
    }

    // 多初值接口先尝试暖启动，再按情况续算或随机重启，成功时检查关节限位。
    // 此处限定初次尝试为一轮。两个 q 分别是暖启动角和用于选解的当前关节角。
    // rng 设固定种子以便复现。q_goal 只有通过状态检查后才传给位置模式。
    ac::IKParams ik_params;
    ik_params.max_iter = 1;
    std::mt19937 rng(42);
    ac::JointVec q_goal;
    const auto status = ac::inverseKinematicsMultiStart(
        robot, target_world, q, q, q_goal, rng, ac::IKMode::FixedDLS, ik_params);
    showIkResult("MultiStart (warm + recover)", status, q_goal, target_world);
    return q_goal;
}

// 将库的六维 Eigen 关节向量转成仿真接口的六元素数组，关节次序和单位保持一致。
Joints toSimulator(const ac::JointVec& values) {
    static_assert(Joints{}.size() == ac::kArmDof);
    Joints output{};
    std::copy_n(values.data(), output.size(), output.begin());
    return output;
}

// 5. 演示用关节位置/力矩控制 control。现有 viewer 每个仿真步调用一次。
// 输入：arm 提供仿真实测状态和下发接口，mode 选择位置或力矩模式。
// 输出：通过 stepPosition 或 stepTorque 送出一拍指令并推进仿真。
void control(Ur5e& arm, Mode mode) {
    const auto sim = arm.state();
    const ac::ArmState state{Eigen::Map<const ac::JointVec>(sim.q.data()),
                             Eigen::Map<const ac::JointVec>(sim.dq.data())};
    // 回调多次调用时复用同一个插补器。仿真时间回退用于识别场景重置。
    static std::optional<ac::PositionController> position;
    static bool reset_position = true;
    static double last_position_time = -1.0;

    if (mode == Mode::Position) {
        if (!position) {
            // 仿真首次进入位置模式时构造一次。速度、加速度、jerk 数值只用于演示。
            ac::JointLimits limits;
            limits.position_min = -robot.angleLimits();
            limits.position_max = robot.angleLimits();
            limits.max_velocity.setConstant(2.0);       // [rad/s]
            limits.max_acceleration.setConstant(20.0);  // [rad/s²]
            limits.max_jerk.setConstant(160.0);          // [rad/s³]
            position.emplace(arm.dt(), limits);
        }

        // 首次、切换模式、重置仿真时重新同步 q/dq/ddq。目标来自第 4 项的 IK。
        if (reset_position || sim.time <= last_position_time) {
            const ac::JointMotionState current{
                state.q, state.dq, Eigen::Map<const ac::JointVec>(sim.ddq.data())};
            reset_position = !position->reset(current) || !position->setTarget(position_goal);
        }
        last_position_time = sim.time;

        ac::JointMotionState ref;
        // update 填入下一拍 q/dq/ddq。位置接口使用其中的 q [rad]。
        const auto status = reset_position ? ac::PositionStepStatus::NotReady : position->update(ref);
        if (status == ac::PositionStepStatus::Working || status == ac::PositionStepStatus::Finished) {
            arm.stepPosition(toSimulator(ref.q));
        } else {
            reset_position = true;
            arm.stepPosition(sim.q);  // 演示里保持当前位置，下一拍再同步。
        }
        return;
    }

    // 力矩模式用当前时间生成 J2 正弦参考，再用实测姿态计算重力项。
    // demoTorque 组合位置误差、速度误差和重力项，返回力矩向量 [N·m]。
    reset_position = true;
    const ac::JointReference ref = ac::demoReference(robot.home(), sim.time);
    const ac::JointVec G = robot.gravity(robot.kinematics(state.q));
    const ac::JointVec tau_cmd = ac::demoTorque(ref, state, G);
    arm.stepTorque(toSimulator(tau_cmd));  // 仿真接口按执行器限位限幅。
}

}  // namespace

// --algorithms-only 只打印前四项。传入场景路径和 --check 可在终端验证两种控制。
// 默认启动 viewer，按 1 切换位置模式，按 2 切换力矩模式。
int main(int argc, char** argv) {
    try {
        std::cout << std::fixed << std::setprecision(6);
        position_goal = showAlgorithmCalls();
        if (argc == 2 && std::string_view(argv[1]) == "--algorithms-only") {
            return 0;
        }
        std::cout << "\n[5] control -> Ruckig position / J2 sine PD + gravity torque\n" << std::flush;
        return showUr5e(argc, argv, control);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
