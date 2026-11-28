#include "support/school_viewer.hpp"
#include "school_arm.hpp"

#include <cmath>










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
    auto dq_ref = Vector::Zero(school::kDof);
    // TODO 1：参考轨迹。示例——左臂 J2 正弦摆动 0.3 rad。
    const double t = state.time;
    q_ref[1] += 0.3 * std::sin(2.0 * t);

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