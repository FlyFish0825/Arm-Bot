// 速度参考生成：把世界系工具位置/姿态反馈与前馈旋量合成为单拍速度指令。
// 仅依赖定长数据类型；可供单臂或多臂调用方复用。
#pragma once

#include "arm_ctrl/ctrl_types.hpp"

namespace arm_ctrl {

// 功能：给世界系工具前馈旋量叠加同一时刻的参考跟踪误差；无内部状态。
// 输入：target、reference 为期望及可行工具位姿，均为有效刚体变换；feedforward 为世界系
// [m/s; rad/s]，gain 为各方向非负增益 [1/s]。输出：成功写入 cmd，数据非法时返回 false 并保留 cmd。
inline bool trackingTwist(const Pose& target, const Pose& reference, const TwistVec& feedforward,
                          const Vec6& gain, TwistVec& cmd) {
    if (!target.matrix().allFinite() || !reference.matrix().allFinite() ||
        !feedforward.allFinite() || !gain.allFinite() || (gain.array() < 0).any()) return false;
    const Eigen::AngleAxisd rotation(target.linear() * reference.linear().transpose());
    Vec6 error;
    error.head<3>() = target.translation() - reference.translation();
    error.tail<3>() = rotation.axis() * rotation.angle();
    const TwistVec candidate = feedforward + gain.cwiseProduct(error);
    if (!candidate.allFinite()) return false;
    cmd = candidate;
    return true;
}

}  // namespace arm_ctrl
