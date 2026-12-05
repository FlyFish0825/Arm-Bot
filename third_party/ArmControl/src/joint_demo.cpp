// 演示辅助接口非模板重载实现：将默认六轴接口转发至模板版本以兼容既有调用方。
#include "arm_ctrl/demo/joint_demo.hpp"

namespace arm_ctrl {

// 功能：六轴 J2 正弦参考轨迹生成重载（转发至 demoReference<kArmDof>）。
// 输入/输出语义详见 joint_demo.hpp 模板声明。
JointReference demoReference(const JointVec& home, double time_s) {
    return demoReference<kArmDof>(home, time_s);
}

// 功能：六轴关节 PD + 重力补偿控制律计算重载（转发至 demoTorque<kArmDof>）。
// 输入/输出语义详见 joint_demo.hpp 模板声明。
JointVec demoTorque(const JointReference& ref, const ArmState& state, const JointVec& gravity_nm) {
    return demoTorque<kArmDof>(ref, state, gravity_nm);
}

}  // namespace arm_ctrl
