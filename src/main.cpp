#include "support/school_viewer.hpp"
#include "school_arm.hpp"
#include "urdf_arm.hpp"

#include <arm_ctrl/inverse_kinematics.hpp>

#include <cmath>

namespace {

// 左臂 ArmControl 模型：首次调用时从学校 URDF 导入（base_link -> left_eef，7 轴）。
const arm_ctrl::RobotModelFor<7>& leftModel() {
    static const arm_ctrl::RobotModelFor<7> model(
        arm_urdf::loadUrdfKinematics<7>(ARM_URDF_PATH, "base_link", "left_eef").params);
    return model;
}

}  // namespace










// ============================================================================
// 练习入口：viewer 每个仿真步调用一次 control()，dt = arm.dt()（0.002 s）。
// 关节索引 0..6 为左臂 J1..J7，7..13 为右臂 J1..J7。
// 可用接口见 school_arm.hpp：state()/q()/dq()/bias()/massMatrix()/
// leftToolPose()/rightToolPose()/stepPosition()/stepTorque()。
// ============================================================================
void control(school::SchoolArm& arm, Mode mode) {
    using school::Vector;

    const auto state = arm.state();
    auto q_ref = arm.home();
    const auto& model = leftModel();
    static const arm_ctrl::Pose home_pose = model.kinematics(model.home()).T_world_tool;
    static arm_ctrl::JointVecFor<7> last_q_left = model.home();
    constexpr double radius = 0.05;
    constexpr double center_inward = 0.1;
    const double t = arm.time();
    if (t == 0.0) {
        last_q_left = model.home();
    }

    arm_ctrl::Pose target = home_pose;
    target.translation().y() += radius * std::cos(t) - center_inward;
    target.translation().z() -= radius * std::sin(t);
    target.translation().x()  = home_pose.translation().x() ;
   
    arm_ctrl::JointVecFor<7> q_left;
    if (arm_ctrl::inverseKinematics(model, target, last_q_left, q_left) == arm_ctrl::IKStatus::Converged) {
        last_q_left = q_left;
    }
    q_ref.head<7>() = last_q_left;

    if (mode == Mode::Position) {
        // 位置模式：给 14 轴目标角，框架做 PD + 限幅后下发。
        arm.stepPosition(q_ref);
        return;
    }

    // TODO 2：力矩控制律。示例——PD + 偏置力补偿（静止时 bias ≈ 重力项）。
    const Vector q = arm.q();
    const Vector dq = arm.dq();
    const Vector bias = arm.bias();
    Vector tau = bias + 60.0 * (q_ref - q) - 6.0 * dq;
    for (int i = 0; i < school::kDof; ++i) {
        tau[i] = std::min(std::max(tau[i], -arm.torqueLimit()[i]), arm.torqueLimit()[i]);
    }
    arm.stepTorque(tau);
}

int main(int argc, char** argv) {
    return showSchool(argc, argv, control);
}
