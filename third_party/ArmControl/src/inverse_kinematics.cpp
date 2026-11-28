#include "arm_ctrl/inverse_kinematics.hpp"

namespace arm_ctrl::detail {

// 位置误差与旋转向量统一在世界系表达。
TwistVec poseError(const Pose& target, const Pose& current) {
    TwistVec error;
    error.head<3>() = target.translation() - current.translation();
    const Eigen::AngleAxisd rotation(target.linear() * current.linear().transpose());
    error.tail<3>() = rotation.angle() * rotation.axis();
    return error;
}

TwistVec weightedError(TwistVec error, double rotation_weight) {
    error.tail<3>() *= rotation_weight;
    return error;
}

}  // namespace arm_ctrl::detail
