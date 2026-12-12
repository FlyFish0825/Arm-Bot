// 双臂算法试验台：由 MuJoCo 时钟驱动实际 HAL 与 L2，键盘切换点目标、联合轨迹和用户算法。
// 状态与目标使用电机坐标 [rad、rad/s、N·m]。仅构造内存驱动，单线程运行。
#include "simulation/mujoco_arm.hpp"
#include "simulation/user_control.hpp"
#include "control/runtime/dual_arm_control.hpp"
#include "support/school_viewer.hpp"

#ifndef GLFW_INCLUDE_NONE
#define GLFW_INCLUDE_NONE
#endif
#include <GLFW/glfw3.h>

#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace {

// 双臂 L2 实例，左右各七轴，共用一个仿真时钟。
using Dual = arm_control::DualArmControl<7>;

// 试验台模式；切换后从模型初始姿态重新开始。
enum class Scenario {
    Point,       // 使用现有 L2 跟踪整臂角度目标。
    Trajectory,  // 14 轴联合轨迹，三段共六秒。
    Custom       // 使用用户编辑的控制器。
};

// 将双臂速度与加速度上限传给 L2。输入：dt 为物理步长 [s]。输出：两臂相同的试验配置。
Dual::Config makeConfig(double dt) {
    Dual::Config config;
    config.left.period_s = dt;
    config.left.max_velocity.fill(0.65);      // 参考速度上限 [rad/s]。
    config.left.max_acceleration.fill(1.5);   // 参考加速度上限 [rad/s²]。
    config.right = config.left;
    return config;
}

// 一次试验的全部状态；窗口复位或切换模式时丢弃，禁止跨线程调用。
struct Experiment {
    arm_sim::MujocoArm device;  // 将整组驱动接到同一个物理场景。
    Dual control;               // 点目标与轨迹共享的 L2。
    arm_sim::UserController user;  // 自定义算法的跨拍状态。
    Scenario scenario;          // 当前试验模式。
    std::array<double, 7> left{};   // 左臂点目标，电机坐标 [rad]。
    std::array<double, 7> right{};  // 右臂点目标，电机坐标 [rad]。

    // 功能：初始化一次试验。输入：arm 为已复位场景，choice 为模式。输出：提交失败抛出异常。
    Experiment(school::SchoolArm& arm, Scenario choice)
        : device(arm, choice == Scenario::Custom ? arm_sim::UserController::mode : arm_sim::ControlMode::Position),
          control(makeConfig(arm.dt())), scenario(choice) {
        if (choice == Scenario::Point) {
            for (size_t i = 0; i < 7; ++i) {
                left[i] = arm_sim::direction[i] * arm.home()[i];
                right[i] = arm_sim::direction[i + 7] * arm.home()[i + 7];
            }
            left[3] = -0.60;
            right[3] = 0.60;
            updateTargets();
        } else if (choice == Scenario::Trajectory) {
            std::array<arm_control::JointTrajectoryPoint<14>, 4> points{};
            for (size_t i = 0; i < points.size(); ++i) {
                points[i].time_from_start_ns = i * 2'000'000'000ULL;
                for (size_t axis = 0; axis < points[i].position.size(); ++axis) {
                    points[i].position[axis] = arm_sim::direction[axis] * arm.home()[axis];
                }
            }
            // 从场景起姿屈肘，再移动肩关节，最后回到起姿；各路点速度和加速度均为零。
            points[1].position[3] = -0.8;
            points[1].position[10] = 0.8;
            points[2].position[3] = -0.45;
            points[2].position[10] = 0.45;
            points[2].position[0] = 0.25;
            points[2].position[7] = -0.25;
            if (!control.submitDualArmTrajectory(arm_control::JointTrajectoryView<14>{
                    1, static_cast<uint32_t>(points.size()), points.data()}) ||
                !control.startSynchronized(0)) {
                throw std::runtime_error("Trajectory setup failed");
            }
        }
    }

    // 功能：发布两臂点目标。输入：无。输出：任一目标无效时抛出异常。
    void updateTargets() {
        if (!control.left().setTarget(left) || !control.right().setTarget(right)) {
            throw std::runtime_error("Invalid target");
        }
    }

    // 功能：实机兼容的周期控制入口。输入：context 指向本次试验，states 为 count 轴反馈。
    // 输出：commands 写回指令；时间完全来自物理场景，暂停和加速运行都不跳过轨迹。
    static void callback(void* context, const arm_hal::JointState* states,
                         arm_hal::JointCommand* commands, size_t count) {
        auto& self = *static_cast<Experiment*>(context);
        if (self.scenario == Scenario::Custom) {
            self.user.compute(states, commands, count);
        } else {
            self.control.control(states, commands, states[0].timestamp_ns);
        }
    }
};

// 两个查看器共用的试验上下文，仅由窗口线程持有。
std::unique_ptr<Experiment> experiment;  // 复位后下一拍重新构造。
Scenario selected = Scenario::Point;    // 启动时默认运行点目标。
size_t axis = 3;                        // 选中的电机序号，默认左臂 J4。

// 功能：响应窗口按键。输入：key 为 GLFW 键码。输出：切换场景、选择关节或更新目标。
void onKey(int key) {
    if (key == GLFW_KEY_R || (key >= GLFW_KEY_1 && key <= GLFW_KEY_3)) {
        if (key == GLFW_KEY_1) selected = Scenario::Point;
        if (key == GLFW_KEY_2) selected = Scenario::Trajectory;
        if (key == GLFW_KEY_3) selected = Scenario::Custom;
        experiment.reset();
    }
    if (key == GLFW_KEY_LEFT) axis = (axis + 13) % 14;
    if (key == GLFW_KEY_RIGHT) axis = (axis + 1) % 14;
    if (key == GLFW_KEY_TAB) axis = (axis + 7) % 14;
    if (experiment && selected == Scenario::Point &&
        (key == GLFW_KEY_UP || key == GLFW_KEY_DOWN)) {
        auto& goal = axis < 7 ? experiment->left : experiment->right;
        const double increment = (key == GLFW_KEY_UP ? 5.0 : -5.0) * mjPI / 180.0;
        const auto& limits = experiment->device.limits(axis);
        goal[axis % 7] = std::clamp(goal[axis % 7] + increment,
                                    limits.position_min, limits.position_max);
        experiment->updateTargets();
    }
}

// 功能：按窗口节拍推进。输入：arm 为场景，mode 选择手动或受控，restart 表示刚调整过仿真状态。
// 输出：每次推进一个物理步；历史回看恢复时按当前时间重新采样，保留操作员设置的点目标。
void step(school::SchoolArm& arm, Mode mode, bool restart) {
    if (mode == Mode::Manual) {
        arm.step();
        return;
    }
    if (!experiment || restart) {
        auto next = std::make_unique<Experiment>(arm, selected);
        if (experiment && selected == Scenario::Point) {
            next->left = experiment->left;
            next->right = experiment->right;
            next->updateTargets();
        }
        experiment = std::move(next);
    }
    experiment->device.step(&Experiment::callback, experiment.get());
}

// 功能：显示实际电机角和指令。输入：模型、可视化场景与刷新标志由查看器提供。
// 输出：hud 为选中关节的工程量、点目标或轨迹进度，角度换算为度。
void overlay(const school::SchoolArm& arm, mjvScene&, std::string& hud, bool) {
    if (!experiment) {
        hud = "Ready - press Space if paused";
        return;
    }
    const auto& joint = experiment->device.joint(axis);
    const auto& cmd = joint.target;
    // 直接读取界面编辑后的状态，即使暂停拖动滑块也显示当下姿态。
    const auto state = arm.state();
    const int sign = arm_sim::direction[axis];
    const double degrees = 180.0 / mjPI;
    std::ostringstream text;
    text << std::fixed << std::setprecision(2);
    if (selected == Scenario::Point) {
        const auto& goal = axis < 7 ? experiment->left : experiment->right;
        text << "Point   goal " << goal[axis % 7] * degrees << " deg";
    } else if (selected == Scenario::Trajectory) {
        text << "Trajectory   " << experiment->control.left().executionProgress() * 100 << " %";
    } else {
        text << "User controller";
    }
    text << "    Motor " << (axis < 7 ? "L" : "R") << " J" << axis % 7 + 1;
    if (cmd.mode == arm_hal::ControlMode::Position) {
        text << "    ref " << cmd.position * degrees << " deg";
    } else if (cmd.mode == arm_hal::ControlMode::Velocity) {
        text << "    ref " << cmd.velocity * degrees << " deg/s";
    } else {
        text << "    ref " << cmd.torque << " Nm";
    }
    text << "\nFeedback   " << sign * state.q[axis] * degrees << " deg     "
         << sign * state.dq[axis] * degrees << " deg/s     " << sign * arm.lastTorque()[axis] << " Nm";
    hud = text.str();
}

// 功能：按物理时钟批量运行并可选记录。输入：argv 含模式、仿真秒数及可选的输出路径。
// 输出：成功返回零，参数无效、文件错误或仿真异常向主函数报告。记录中 t 为反馈时刻。
int runBatch(int argc, char** argv) {
    if (argc != 4 && argc != 5) {
        throw std::invalid_argument("Usage: arm_sim --run point|trajectory|user seconds [trace.csv]");
    }
    const std::string name = argv[2];
    if (name == "point") selected = Scenario::Point;
    else if (name == "trajectory") selected = Scenario::Trajectory;
    else if (name == "user") selected = Scenario::Custom;
    else throw std::invalid_argument("Expected point, trajectory or user");

    size_t parsed = 0;
    const double seconds = std::stod(argv[3], &parsed);
    school::SchoolArm arm(ARM_SCENE_PATH);
    if (argv[3][parsed] || !std::isfinite(seconds) || seconds < arm.dt() ||
        seconds / arm.dt() >= 9.22e18) {
        throw std::invalid_argument("Invalid duration in seconds");
    }
    const auto steps = std::llround(seconds / arm.dt());
    Experiment trial(arm, selected);
    std::ofstream file;
    if (argc == 5) {
        file.exceptions(std::ios::badbit | std::ios::failbit);
        file.open(argv[4]);
        file << "time_s,axis,mode,ref_rad,ref_rad_s,ref_Nm,q_rad,dq_rad_s,torque_Nm\n"
             << std::setprecision(12);
    }
    double peak_error = 0.0;  // 位置模式下所有轴的最大跟踪偏差 [rad]。
    double final_error = 0.0; // 最后一拍所有位置轴的最大跟踪偏差 [rad]。
    for (long long tick = 0; tick < steps; ++tick) {
        trial.device.step(&Experiment::callback, &trial);
        final_error = 0.0;
        for (int i = 0; i < school::kDof; ++i) {
            const auto& joint = trial.device.joint(i);
            const auto& cmd = joint.target;
            const auto& state = joint.state;
            if (cmd.mode == arm_hal::ControlMode::Position) {
                final_error = std::max(final_error, std::abs(cmd.position - state.position));
            }
            if (file.is_open()) {
                file << arm.time() << ',' << (i < 7 ? 'L' : 'R') << i % 7 + 1 << ','
                     << static_cast<int>(cmd.mode) << ',' << cmd.position << ',' << cmd.velocity
                     << ',' << cmd.torque << ',' << state.position << ',' << state.velocity
                     << ',' << state.torque << '\n';
            }
        }
        peak_error = std::max(peak_error, final_error);
    }
    if (file.is_open()) file.close();
    std::cout << name << "  steps=" << steps << "  t=" << arm.time() << " s";
    if (trial.device.joint(0).state.mode == arm_hal::ControlMode::Position) {
        std::cout << "  peak_error_deg=" << peak_error * 180 / mjPI
                  << "  final_error_deg=" << final_error * 180 / mjPI;
    }
    std::cout << '\n';
    return 0;
}

}  // namespace

// 功能：启动虚拟双臂。输入：argc、argv 为可选场景路径及查看器参数。输出：成功返回零。
int main(int argc, char** argv) {
    if (argc >= 2 && std::string(argv[1]) == "--run") {
        try {
            return runBatch(argc, argv);
        } catch (const std::exception& error) {
            std::cerr << error.what() << '\n';
            return 1;
        }
    }
    const int result = showSchool(argc, argv, step, overlay, onKey,
        "1 Point   2 Trajectory   3 User   Left/Right Joint   Tab Arm   Up/Down 5 deg   Space Pause   R Reset");
    experiment.reset();
    return result;
}
