// L2 固定轨迹执行的容量与内存预算常量。
// 所有轨迹缓存按这些上限在实时启动前一次性分配，控制周期内不再申请或释放内存。
// 内存估算（单臂 N=7，64 位平台）：
//   - 插值段系数缓存：2047 × (16 + 7×6×8) ≈ 704 KB
//   原始轨迹点只在提交阶段读取，不常驻缓存；双臂合计约 1.4 MB，均在构造期分配。
#pragma once

#include "control/common/control_types.hpp"

#include <cstddef>

namespace arm_control {

// 单条轨迹允许的最大轨迹点数量（含首尾点）。
inline constexpr std::size_t kMaxTrajectoryPoints = 2048;

// 插值段最大数量：每两个相邻轨迹点构成一段。
inline constexpr std::size_t kMaxTrajectorySegments = kMaxTrajectoryPoints - 1;

}  // namespace arm_control
