// 第 1 层基础类型维度、零初始化及 UR5e 默认物理参数合法性单元测试。
#include "arm_ctrl/ctrl_types.hpp"
#include "arm_ctrl/model/robot_params.hpp"
#include "test_support.hpp"

#include <cmath>

using namespace arm_ctrl;

// 编译期静态维度断言，确保默认六轴矩阵/向量类型尺寸正确。
static_assert(JointVec::RowsAtCompileTime == kArmDof);
static_assert(JointMatrix::RowsAtCompileTime == kArmDof && JointMatrix::ColsAtCompileTime == kArmDof);
static_assert(TwistVec::RowsAtCompileTime == kCartesianDof && WrenchVec::RowsAtCompileTime == kCartesianDof);
static_assert(ToolJacobian::RowsAtCompileTime == kCartesianDof && ToolJacobian::ColsAtCompileTime == kArmDof);
static_assert(PointJacobian::RowsAtCompileTime == 3 && PointJacobian::ColsAtCompileTime == kArmDof);

// 功能：校验默认状态零初始化、UR5e 周期/重力/惯量参数与各关节转轴归一化及限位合法性。
// 输入：无。
// 输出：全部校验通过返回 0，失败则终止。
int main() {
    [[maybe_unused]] const NoEigenMalloc guard;
    const ArmState state;
    require(state.q.isZero() && state.dq.isZero(), "fresh state must be zero");

    const ArmParams params;
    require(params.timestep_s == 0.002 && params.joint_armature_kg_m2 == 0.1, "UR5e timing or armature changed");
    require(params.gravity_world_m_s2 == ur5e_params::Vec3{0.0, 0.0, -9.81}, "incorrect default gravity");
    for (int i = 0; i < kArmDof; ++i) {
        const auto& joint = params.joints[i];
        const auto& axis = joint.axis_in_link;
        require(joint.name && joint.name[0] != '\0', "empty joint name");
        require(std::abs(axis[0]*axis[0] + axis[1]*axis[1] + axis[2]*axis[2] - 1.0) < 1e-14,
                "joint axis is not a unit vector");
        require(joint.link.mass_kg > 0.0 && joint.torque_limit_nm > 0.0, "invalid mass or torque limit");
        require(std::abs(params.home_rad[i]) < joint.angle_limit_rad, "home violates joint limit");
    }
    require(params.joints[2].angle_limit_rad == 3.1415, "elbow limit changed");
    return 0;
}
