// L2 公共控制常量：与具体控制算法、轨迹格式无关的全局约定。
// 所有模块共用；新增控制算法时不应在此处堆叠算法参数。
#pragma once

#include <cstddef>

namespace arm_control {

// 单臂关节数（本项目为 7）。
inline constexpr std::size_t kMaxArmJoints = 7;

// 双臂关节总数（本项目为 14）。
inline constexpr std::size_t kMaxDualArmJoints = 2 * kMaxArmJoints;

}  // namespace arm_control
