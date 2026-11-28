#include "arm_ctrl/joint_demo.hpp"

namespace arm_ctrl {

JointReference demoReference(const JointVec& home, double time_s) {
    return demoReference<kArmDof>(home, time_s);
}

JointVec demoTorque(const JointReference& ref, const ArmState& state, const JointVec& gravity_nm) {
    return demoTorque<kArmDof>(ref, state, gravity_nm);
}

}  // namespace arm_ctrl
