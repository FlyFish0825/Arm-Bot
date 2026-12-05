// 逆运动学误差辅助函数实现：计算世界系六维位姿误差及旋转误差加权。
#include "arm_ctrl/kinematics/inverse_kinematics.hpp"

namespace arm_ctrl::detail {

// 功能：计算从当前位姿到目标位姿的六维世界系误差旋量（前 3 维平移差 [m]，后 3 维轴角旋转矢量 [rad]）。
// 输入：target - 目标世界系位姿；current - 当前世界系位姿。
// 输出：世界系下的六维误差旋量 TwistVec。
TwistVec poseError(const Pose& target, const Pose& current) {
    TwistVec error;
    error.head<3>() = target.translation() - current.translation();
    // 相对旋转误差 R_err = R_target * R_current^T，转为世界系下的等效轴角向量 θ * u。
    const Eigen::AngleAxisd rotation(target.linear() * current.linear().transpose());
    error.tail<3>() = rotation.angle() * rotation.axis();
    return error;
}

// 功能：按旋转权重缩放六维误差旋量的角分量，用于统一 DLS 最小二乘代价函数的平移与旋转量纲。
// 输入：error - 原始六维位姿误差或期望旋量；rotation_weight - 旋转误差权重 [m/rad]。
// 输出：角分量已缩放后的六维旋量。
TwistVec weightedError(TwistVec error, double rotation_weight) {
    error.tail<3>() *= rotation_weight;
    return error;
}

}  // namespace arm_ctrl::detail
