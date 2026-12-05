// joint_demo 演示辅助函数单元测试：校验 J2 正弦轨迹解析导数与关节 PD + 重力补偿输出公式。
#include "arm_ctrl/demo/joint_demo.hpp"
#include "test_support.hpp"

#include <cmath>

using namespace arm_ctrl;

// 功能：运行 joint_demo 轨迹微分一致性及 PD 力矩增益回归检查。
// 输入：无。
// 输出：全部断言通过返回 0，失败则终止。
int main() {
    [[maybe_unused]] const NoEigenMalloc guard;
    const JointVec home = JointVec::LinSpaced(-1.0, 1.0);
    // 1. 检查 t=0 时刻位置从 home 出发且 J2 初速度等于 amplitude * omega = 0.35 * 10 = 3.5 rad/s。
    const auto start = demoReference(home, 0.0);
    require(start.q.isApprox(home), "reference must start at home");
    require(std::abs(start.dq[1] - 3.5) < 1e-14, "incorrect initial J2 reference speed");

    // 2. 使用中心有限差分验证参考速度 dq 与位置 q 对时间的导数一致，且除 J2 外其余轴静止。
    constexpr double t = 0.137;
    constexpr double h = 1e-6;
    const auto ref = demoReference(home, t);
    const JointVec v = (demoReference(home, t+h).q - demoReference(home, t-h).q) / (2*h);
    require(v.isApprox(ref.dq, 1e-8), "reference velocity does not match derivative");
    for (int i = 0; i < kArmDof; ++i) {
        if (i != 1) {
            require(ref.q[i] == home[i] && ref.dq[i] == 0.0, "demo moved a joint other than J2");
        }
    }

    // 3. 验证零跟踪误差时输出等于重力补偿项，且存在偏差时符合 kp=2000, kd=500 线性规律。
    const JointVec gravity = JointVec::LinSpaced(-3.0, 4.0);
    const JointVec eq_tau = demoTorque(ref, {ref.q, ref.dq}, gravity);
    require(eq_tau.isApprox(gravity, 1e-13), "zero tracking error must return gravity torque");
    const ArmState displaced{ref.q - 0.01 * JointVec::Unit(2), ref.dq + 0.02 * JointVec::Unit(4)};
    const JointVec tau = demoTorque(ref, displaced, gravity);
    const JointVec expected = gravity + 20.0*JointVec::Unit(2) - 10.0*JointVec::Unit(4);
    require(tau.isApprox(expected, 1e-13), "PD torque does not match the original demo gains");
    return 0;
}
