// L2 固定轨迹执行的数据类型：轨迹点、轨迹视图与关节参考状态。
// 单位约定：位置 [rad]、速度 [rad/s]、加速度 [rad/s²]、时间 [ns]。
// 本文件不依赖 ArmHal、Eigen 或任何第三方库。
#pragma once

#include "control/common/joint_reference.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace arm_control {

// 单个轨迹点：相对轨迹起点的时间 + N 个关节的位置/速度/加速度。
// time_from_start_ns 由上位机完成时间参数化，下位机不重新计算轨迹总时间。
template <std::size_t N>
struct JointTrajectoryPoint {
    uint64_t time_from_start_ns = 0;      // 相对轨迹起点的时间 [ns]。
    std::array<double, N> position{};     // 各关节位置 [rad]。
    std::array<double, N> velocity{};     // 各关节速度 [rad/s]。
    std::array<double, N> acceleration{}; // 各关节加速度 [rad/s²]。
};

// 轨迹视图：调用方持有数据，提交接口内部复制到 L2 固定容量缓存后可释放原数据。
// points 必须指向至少 point_count 个连续轨迹点；单臂用 N=7，双臂联合用 N=14。
template <std::size_t N>
struct JointTrajectoryView {
    uint64_t trajectory_id = 0;                 // 轨迹编号，用于追踪执行的是哪条轨迹。
    uint32_t point_count = 0;                   // 轨迹点数量（含首尾）。
    const JointTrajectoryPoint<N>* points = nullptr;  // 轨迹点数组。
};

}  // namespace arm_control
