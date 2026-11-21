#include "support/viewer.hpp"

#include <cmath>

void control(Ur5e& arm, Mode mode) {
    const auto state = arm.state();
    auto q_ref = arm.home();
    q_ref[1] += 0.35 * std::sin(state.time);  // J2 oscillates +/-0.35 rad.

    if (mode == Mode::Position) {
        arm.stepPosition(q_ref);
        return;
    }

    auto tau = arm.gravity();
    for (std::size_t i = 0; i < tau.size(); ++i) {
        tau[i] += 60.0 * (q_ref[i] - state.q[i]) - 12.0 * state.dq[i];
    }
    arm.stepTorque(tau);
}

int main(int argc, char** argv) {
    return showUr5e(argc, argv, control);
}
