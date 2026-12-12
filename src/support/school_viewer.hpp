// 学校双臂仿真可视化外壳接口：定义控制模式、控制回调签名、场景叠加回调与程序入口函数。
#pragma once

#include "school_arm.hpp"

#include <string>

// 仿真运行时的控制模式，由窗口线程选择，在下一仿真步生效。
enum class Mode {
    Position,  // 默认位置控制，由双臂封装执行关节 PD。
    Torque,    // 项目控制器计算并下发关节力矩 [N·m]。
    Manual    // 执行器输入由 MuJoCo Control 面板设置 [N·m]。
};

// 控制步回调：窗口线程每拍传入仿真对象、控制模式，以及是否从界面调整过状态或切到新的模式。
// 回调先按需重建参考缓存，再推进一个模型步长。
using ControlStep = void (*)(school::SchoolArm&, Mode, bool restart);

// 场景叠加回调：在 mjv_updateScene 之后、mjr_render 之前调用。
// 可追加显示几何体与 HUD 文本；refresh 为 true 时先从当前姿态刷新显示缓存，且不累计控制拍数。
using SceneOverlay = void (*)(const school::SchoolArm&, mjvScene&, std::string& hud, bool refresh);

// 功能：解析命令行参数并启动对应的学校双臂运行模式。
// 输入：
//   argc     - 命令行参数个数；
//   argv     - 命令行参数数组：[scene.xml] [--info | --preview out.ppm | --simple]，默认打开交互窗口；
//   control  - 每个仿真步调用一次的控制回调（dt 由模型决定，默认 0.002 s）；
//   overlay  - 可选的渲染叠加回调（为空时不追加任何显示内容）。
// 输出：正常退出返回 0，捕获到异常或参数错误返回 1。
//   keys - 可选的应用按键回调，接收 GLFW 键码，原生窗口映射到对应的功能键。
//   help - 可选的简易窗口快捷键说明，非空时由应用提供模式标题。
int showSchool(int argc, char** argv, ControlStep control, SceneOverlay overlay = nullptr,
               void (*keys)(int) = nullptr, const char* help = nullptr);

// 功能：打印当前仿真时间、关节状态、执行器输入和末端位置。
// 输入：arm - 已刷新前向动力学缓存的双臂对象；输出：向终端打印 SI 单位数值。
void printSchoolState(const school::SchoolArm& arm);

#ifdef ARM_MUJOCO_NATIVE_VIEWER
// 功能：用官方 Simulate 界面运行项目的双臂仿真，直到用户关闭窗口。
// 输入：arm - 双臂仿真对象；scene - 当前场景路径；control - 每步回调；overlay - 可选渲染叠加回调。
// 输出：无；控制回调异常向调用方传播。
void runNativeSchoolViewer(school::SchoolArm& arm, const char* scene,
                           ControlStep control, SceneOverlay overlay, void (*keys)(int));
#endif
