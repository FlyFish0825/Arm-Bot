// 学校双臂仿真可视化外壳接口：定义控制模式、控制回调签名、场景叠加回调与程序入口函数。
#pragma once

#include "school_arm.hpp"

#include <string>

// 仿真运行时的控制模式：Position（框架内置 PD 位置伺服）或 Torque（用户直接下发关节力矩）。
enum class Mode { Position, Torque };

// 控制步回调函数指针类型：每步传入双臂仿真对象引用与当前控制模式。
using ControlStep = void (*)(school::SchoolArm&, Mode);

// 场景叠加回调：在 mjv_updateScene 之后、mjr_render 之前调用。
// 调用方可向 scene 追加仅用于显示的几何体（如碰撞包络），并向 hud 追加左上角状态文本行。
using SceneOverlay = void (*)(const school::SchoolArm&, mjvScene&, std::string& hud);

// 功能：解析命令行参数并启动对应的学校双臂运行模式。
// 输入：
//   argc     - 命令行参数个数；
//   argv     - 命令行参数数组：可选传入 [scene.xml] [--info | --preview out.ppm]，省略模式参数时打开交互窗口；
//   control  - 每个仿真步调用一次的控制回调（dt 由模型决定，默认 0.002 s）；
//   overlay  - 可选的渲染叠加回调（为空时不追加任何显示内容）。
// 输出：正常退出返回 0，捕获到异常或参数错误返回 1。
int showSchool(int argc, char** argv, ControlStep control, SceneOverlay overlay = nullptr);
