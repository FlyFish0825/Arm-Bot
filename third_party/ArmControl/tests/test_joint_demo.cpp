#include "arm_ctrl/joint_demo.hpp"
#include "test_support.hpp"

#include <cmath>

using namespace arm_ctrl;

int main() {
    [[maybe_unused]] const NoEigenMalloc guard;
    const JointVec home = JointVec::LinSpaced(-1.0, 1.0);
    const auto start = demoReference(home, 0.0);
    require(start.q.isApprox(home), "reference must start at home");
    require(std::abs(start.dq[1] - 3.5) < 1e-14, "incorrect initial J2 reference speed");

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

    const JointVec gravity = JointVec::LinSpaced(-3.0, 4.0);
    const JointVec eq_tau = demoTorque(ref, {ref.q, ref.dq}, gravity);
    require(eq_tau.isApprox(gravity, 1e-13), "zero tracking error must return gravity torque");
    const ArmState displaced{ref.q - 0.01 * JointVec::Unit(2), ref.dq + 0.02 * JointVec::Unit(4)};
    const JointVec tau = demoTorque(ref, displaced, gravity);
    const JointVec expected = gravity + 20.0*JointVec::Unit(2) - 10.0*JointVec::Unit(4);
    require(tau.isApprox(expected, 1e-13), "PD torque does not match the original demo gains");
}
