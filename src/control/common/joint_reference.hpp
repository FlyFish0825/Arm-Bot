// L2 公共运动参考类型：所有控制算法共用的 q/dq/ddq 参考接口。
// 单位：位置 [rad]、速度 [rad/s]、加速度 [rad/s²]。
// 本文件不依赖 ArmHal、Eigen 或任何第三方库。
#pragma once

#include <array>
#include <cstddef>

namespace arm_control {

// 单拍关节参考状态：由运动参考模块（轨迹播放器/插值器）产生，
// 位置伺服、PD、阻抗等控制算法都消费同一份参考。
template <std::size_t N>
struct JointReference {
    std::array<double, N> position{};     // 参考位置 [rad]。
    std::array<double, N> velocity{};     // 参考速度 [rad/s]。
    std::array<double, N> acceleration{}; // 参考加速度 [rad/s²]。
};

}  // namespace arm_control
