#include "support/viewer.hpp"
#include <Eigen/Dense>
#include <casadi/casadi.hpp>
#include <cmath>
#include <iostream>
#include "ur5e_model.hpp"



using namespace Eigen;
using namespace std;
using namespace ur5e;

// 1. 固定模型：初始化一次，全程 const 只读
const ur5e::UR5eModel robot;
// 2. 动态状态：单独定义，运行过程中随时修改
Eigen::Isometry3d T_0e = Eigen::Isometry3d::Identity();  // 末端在基座系下的位姿


// 存储 6 个连杆相对于基坐标系的位姿
struct FKResult {
    std::array<Eigen::Isometry3d, 6> T_0i;   // 基座到各连杆坐标系的变换
    Eigen::Isometry3d T_0e;                  // 基座到末端工具 (attachment_site) 的变换
    std::array<Eigen::Vector3d, 6> z_axes;   // 各关节转轴在基坐标系下的方向
    std::array<Eigen::Vector3d, 6> p_joints; // 各关节原点在基坐标系下的空间坐标
};



FKResult fk;





// 正运动学函数声明
FKResult forwardKinematics(const Vector6d& q, const ur5e::UR5eModel& model);




void control(Ur5e& arm, Mode mode) {
    const auto state = arm.state();

     // 1. 声明零拷贝映射（把 MuJoCo 的 std::array 映射为 Eigen 向量）
    Eigen::Map<const Vector6d> q_curr(state.q.data());

    fk = forwardKinematics(q_curr, robot);

    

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



FKResult forwardKinematics(const Vector6d& q, const ur5e::UR5eModel& model)
{

    FKResult result;

    // 1. 基座初始变换（若 MJCF 中 base 节点有固定旋转如 quat="0 0 0 -1"，可在此初始化为 model.T_base）
    Eigen::Isometry3d T_current = Eigen::Isometry3d::Identity();


    // 2. 逐连杆递推计算 T_0i、关节原点 p_joints 和关节转轴方向 z_axes
    for (int i = 0; i < 6; ++i) {
        // 构造当前关节绕局部转轴旋转 q[i] 的齐次变换
        Eigen::Isometry3d T_joint = Eigen::Isometry3d::Identity();
        T_joint.linear() = Eigen::AngleAxisd(q[i], model.joints[i].axis_in_link).toRotationMatrix();

        // 递推公式：T_0^i = T_0^{i-1} * T_{i-1, i_fixed} * T_{joint}(q_i)
        T_current = T_current * model.joints[i].T_parent_to_link * T_joint;

        // 保存第 i 个连杆在基坐标系下的位姿
        result.T_0i[i] = T_current;

        // 提取第 i 个关节原点在基坐标系下的位置（子连杆原点即关节旋转中心）
        result.p_joints[i] = T_current.translation();

        // 提取第 i 个关节转轴在基坐标系下的单位方向向量
        // 注：UR5e 在 MuJoCo 中部分关节绕局部 Y 轴 [0,1,0] 旋转，通过旋转矩阵乘以局部轴可通用处理
        result.z_axes[i] = T_current.linear() * model.joints[i].axis_in_link;
    }

    // 3. 计算基座到末端工具坐标系 (attachment_site) 的最终位姿
    result.T_0e = result.T_0i[5] * model.tool_pose_in_flange;

    return result;


}
