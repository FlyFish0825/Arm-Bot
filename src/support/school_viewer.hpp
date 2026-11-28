#pragma once

#include "school_arm.hpp"

enum class Mode { Position, Torque };
using ControlStep = void (*)(school::SchoolArm&, Mode);

// --info 打印模型参数，--check 自检两种模式，--preview 保存一帧到 ppm，无参数打开窗口。
int showSchool(int argc, char** argv, ControlStep control);