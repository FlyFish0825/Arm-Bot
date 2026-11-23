#include "support/viewer.hpp"
#include <Eigen/Dense>
#include <array>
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

Matrix6d J = Matrix6d::Zero(); // 关节空间质量矩阵

// 3. 动力学三大项 (M * ddq + C_dq + G = tau)
Matrix6d M = Matrix6d::Zero();                          // 6x6 质量/惯量矩阵
Vector6d C_dq = Vector6d::Zero();                       // 6x1 科氏力与离心力项
Vector6d G = Vector6d::Zero();                          // 6x1 重力补偿力矩
Vector6d tau = Vector6d::Zero();                        // 6x1 最终输出的关节驱动力矩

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

//利用外积公式数值构造 
Matrix6d computeJacobian(const FKResult& fk);


// 数值 RNEA 算法：O(n) 复杂度直接算出驱动力矩
Vector6d rnea(const Vector6d &q, const Vector6d &dq, const Vector6d &ddq,const ur5e::UR5eModel &model);

// 正向动力学函数：M * ddq + C_dq + G = tau
// M * ddq = tau - C_dq - G  --> 利用 Eigen LDLT 分解数值极快
inline Vector6d forwardDynamics(const Matrix6d& M, const Vector6d& C_dq, const Vector6d& G, const Vector6d& tau) {
    return M.ldlt().solve(tau - C_dq - G);
}

bool inverseKinematics(const Eigen::Isometry3d &T_target,const Vector6d &q_init, Vector6d &q_result,const ur5e::UR5eModel &model);

void control(Ur5e& arm, Mode mode) {
    const auto state = arm.state();

     // 1. 声明零拷贝映射（把 MuJoCo 的 std::array 映射为 Eigen 向量）
    Eigen::Map<const Vector6d> q_curr(state.q.data());
    Eigen::Map<const Vector6d> dq_curr(state.dq.data());

    // 2. 正运动学：计算末端位姿 T_0e、关节原点 p_joints 和关节转轴方向 z_axes
    fk = forwardKinematics(q_curr, robot);

    //RNEA 算法：计算 M、C_dq、G
    Vector6d G  = rnea(q_curr, Vector6d::Zero(), Vector6d::Zero(), robot); // 计算 G

    Vector6d C_dq = rnea(q_curr, dq_curr, Vector6d::Zero(), robot) - G; // 计算 C_dq

   
    // 3. 计算 M 矩阵：利用 RNEA 算法逐列计算
    //这个没有加armature
    Matrix6d M = Matrix6d::Zero();
    for(int i = 0; i < 6; i++) {
        M.col(i) = rnea(q_curr, Vector6d::Zero(), Vector6d::Unit(i), robot) - G; // 计算 M 的第 i 列
    }
    // cout << "G: " << G.transpose() << endl;
    // cout << "C_dq: " << C_dq.transpose() << endl;
    // cout << "M: " << endl << M << endl;

    //加armature
    // M.diagonal().array() += robot.joint_armature_kg_m2;
    // cout <<"M+armature:"<< endl << M << endl;




    auto q_ref = arm.home();
    Joints dq_ref{};    // 全 0
    Joints ddq_ref{};   // 全 0

    const double A = 0.35;
    const double w = 10.0;

    q_ref[1]   += A * std::sin(w * state.time);
    dq_ref[1]   = A * w * std::cos(w * state.time);
    ddq_ref[1]  = -A * w * w * std::sin(w * state.time);



    if (mode == Mode::Position) {
        arm.stepPosition(q_ref);
        return;
    }

    Joints tau_out; 
    for (int i = 0; i < 6; ++i) {
    tau_out[i] = G[i]
               + 2000.0 * (q_ref[i] - q_curr[i])
               + 500.0 * (dq_ref[i] -dq_curr[i]);
    } 

    arm.stepTorque(tau_out);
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


//利用外积公式数值构造 
Matrix6d computeJacobian(const FKResult& fk)
{

    Matrix6d result = Matrix6d::Zero();

    for(int i = 0; i < 6; ++i) {
        // 线速度部分：v_i = z_i-1 x (p_e - p_i-1)
        Eigen::Vector3d v_i = fk.z_axes[i].cross(fk.T_0e.translation() - fk.p_joints[i]);
        result.block<3,1>(0,i) = v_i;

        // 角速度部分：w_i = z_i-1
        result.block<3,1>(3,i) = fk.z_axes[i];
    }



    return result;


}


// 数值 RNEA 算法：O(n) 复杂度直接算出驱动力矩
Vector6d rnea(const Vector6d &q, const Vector6d &dq, const Vector6d &ddq,const ur5e::UR5eModel &model)
{
    Vector6d tau = Vector6d::Zero();
    
    // 1. 基座初始变换（若 MJCF 中 base 节点有固定旋转如 quat="0 0 0 -1"，可在此初始化为 model.T_base）
    Eigen::Isometry3d T_current = Eigen::Isometry3d::Identity();


    Vector3d vel_w = Eigen::Vector3d::Zero();
    Vector3d acc  = -model.gravity_world;
    Vector3d acc_w = Eigen::Vector3d::Zero();
    Eigen::Vector3d p_prev = Eigen::Vector3d::Zero();


    std::array<Vector3d, 6> z_i; // 各关节转轴在基坐标系下的方向
    std::array<Vector3d, 6> p_i; // 各关节原点在基坐标系下的空间坐标
    std::array<Vector3d, 6> pc_i; // 各连杆质心在基坐标系下的空间坐标
    std::array<Vector3d, 6> f_i; // 各连杆在基坐标系下的受力
    std::array<Vector3d, 6> n_i; // 各连杆在基坐标系下的受力矩

    // 2. 逐连杆递推计算 T_0i、关节原点 p_joints 和关节转轴方向 z_axes
    for (int i = 0; i < 6; ++i) {
        // 构造当前关节绕局部转轴旋转 q[i] 的齐次变换
        Eigen::Isometry3d T_joint = Eigen::Isometry3d::Identity();

        T_joint.linear() = Eigen::AngleAxisd(q[i], model.joints[i].axis_in_link).toRotationMatrix();
        T_current = T_current *  model.joints[i].T_parent_to_link * T_joint;
        // 递推公式：T_0^i = T_0^{i-1} * T_{i-1, i_fixed} * T_{joint}(q_i)
        p_i[i] = T_current.translation();
        Eigen::Vector3d r = p_i[i] - p_prev;
        pc_i[i] = T_current.translation() + T_current.linear() * model.joints[i].link.com_m;
        z_i[i] =  T_current.linear() * model.joints[i].axis_in_link;
        

        acc = acc + acc_w.cross(r) + vel_w.cross(vel_w.cross(r));

        vel_w = vel_w + dq[i] * z_i[i];
      

        acc_w = acc_w + ddq[i] * z_i[i] + dq[i] * vel_w.cross(z_i[i]);
        p_prev = p_i[i];

        // 计算关节力矩
        f_i[i] = model.joints[i].link.mass_kg * (acc + acc_w.cross(T_current.linear() * model.joints[i].link.com_m) 
                + vel_w.cross(vel_w.cross(T_current.linear() * model.joints[i].link.com_m)));
        auto I = T_current.linear() * model.joints[i].link.inertia_kg_m2 * T_current.linear().transpose();
        n_i[i] = I * acc_w + vel_w.cross(I * vel_w) ;
    }

    Vector3d f_next = Eigen::Vector3d::Zero();
    Vector3d n_next = Eigen::Vector3d::Zero();
    for(int i = 5; i >= 0; --i) {

      
      if(i!=5){
        n_next = n_i[i] + n_next + ( pc_i[i]- p_i[i] ).cross(f_i[i]) + (p_i[i+1]- p_i[i]).cross(f_next);
      }
      else{
        n_next = n_i[i] + n_next + ( pc_i[i]- p_i[i] ).cross(f_i[i]);
      }
    f_next = f_i[i] + f_next;
    tau[i] = z_i[i].dot(n_next);
    }
    return tau;
}

bool inverseKinematics(const Eigen::Isometry3d &T_target,const Vector6d &q_init, Vector6d &q_result,const ur5e::UR5eModel &model) {
  // 1. 初始化参数
  Vector6d q = q_init;

  const int max_iter = 200;
  const double pos_tol = 1e-4; // 位置误差 0.1 mm
  const double rot_tol = 1e-3; // 姿态误差 0.001 rad
  const double lambda = 0.02;  // 阻尼系数
  const double rot_weight = 0.3; // 姿态误差权重，和回溯代价保持一致
  const double max_step = 0.2; // 每次最大关节变化量 rad

  Matrix6d I = Matrix6d::Identity();

  // 2. 迭代求解
  for (int i = 0; i < max_iter; ++i) {

    // 正运动学
    FKResult fk = forwardKinematics(q, model);
    Eigen::Isometry3d T_current = fk.T_0e;

    // 3. 计算末端位置误差（基座坐标系）
    Vector3d e_pos = T_target.translation() - T_current.translation();

    // 4. 计算末端姿态误差（基座坐标系）
    Matrix3d R_error = T_target.linear() * T_current.linear().transpose();

    Eigen::AngleAxisd aa(R_error);

    Vector3d e_rot = aa.angle() * aa.axis();

    // 5. 判断是否收敛
    if (e_pos.norm() < pos_tol && e_rot.norm() < rot_tol) {
      q_result = q;
      return true;
    }

    // 6. 构造六维位姿误差，姿态项按 rot_weight 加权
    Vector6d error;
    error.head<3>() = e_pos;
    error.tail<3>() = rot_weight * e_rot;

    // 7. 计算雅可比矩阵，并对旋转行施加同样的权重
    Matrix6d J = computeJacobian(fk);
    Matrix6d J_weighted = J;
    J_weighted.bottomRows<3>() = rot_weight * J.bottomRows<3>();

    // 8. 阻尼最小二乘求解关节增量
    // dq = Jw^T * (Jw*Jw^T + lambda^2*I)^-1 * ew
    Matrix6d A = J_weighted * J_weighted.transpose() + lambda * lambda * I;

    Vector6d dq = J_weighted.transpose() * A.ldlt().solve(error);

    // 9. 限制每次迭代的最大关节变化量
    double step = dq.cwiseAbs().maxCoeff();

    if (step > max_step) {
      dq *= max_step / step;
    }

    // 10. 回溯搜索，避免迭代过程中误差增大
    double alpha = 1.0;

    double cost = e_pos.squaredNorm()
                + rot_weight * rot_weight * e_rot.squaredNorm();

    bool accepted = false;

    for (int j = 0; j < 10; ++j) {

      Vector6d q_new = q + alpha * dq;

      FKResult fk_new = forwardKinematics(q_new, model);

      Vector3d pos_err = T_target.translation() - fk_new.T_0e.translation();

      Matrix3d R_err = T_target.linear() * fk_new.T_0e.linear().transpose();

      Eigen::AngleAxisd aa_new(R_err);
      Vector3d rot_err = aa_new.angle() * aa_new.axis();

      double cost_new = pos_err.squaredNorm()
                      + rot_weight * rot_weight * rot_err.squaredNorm();

      if (cost_new < cost) {
        q = q_new;
        accepted = true;
        break;
      }

      alpha *= 0.5;
    }

    if (!accepted) {
      break;
    }
  }

  // 11. 未收敛，返回最后一次迭代结果
  q_result = q;
  return false;
}
