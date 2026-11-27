// ============================================================================
// UR5e 学习工程
//
// 本文件包含：
//   1. 正运动学 forwardKinematics
//   2. 几何雅可比 computeJacobian
//   3. 牛顿-欧拉递推 rnea
//   4. 阻尼最小二乘逆运动学 inverseKinematics
//   5. 演示用关节位置/力矩控制 control
//
// 坐标系约定：
//   - FK、雅可比、RNEA、IK 全部在底座坐标系下计算；
//   - T_0e 表示“底座 -> 工具点 attachment_site”，已包含 tool_pose_in_flange；
//   - 所有位姿变换遵循 params.hpp 中“子坐标系相对父坐标系”的定义。
// ============================================================================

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

// 1. 固定模型：从 ur5e.xml 参数转换而来，初始化一次，全程 const 只读
const ur5e::UR5eModel robot;

// 2. 动态状态：运行过程中可修改
Eigen::Isometry3d T_0e = Eigen::Isometry3d::Identity();  // 工具点在基座系下的位姿
Matrix6d J = Matrix6d::Zero();                            // 全局雅可比缓存（当前控制路径未使用）

// 3. 动力学三大项：M * ddq + C_dq + G = tau
//    说明：control() 内部还会定义同名局部变量，全局变量主要给调试/后续扩展使用。
Matrix6d M = Matrix6d::Zero();       // 6x6 关节空间质量/惯量矩阵
Vector6d C_dq = Vector6d::Zero();    // 6x1 科氏力与离心力项
Vector6d G = Vector6d::Zero();       // 6x1 重力补偿力矩
Vector6d tau = Vector6d::Zero();     // 6x1 最终输出的关节驱动力矩

// 存储 6 个连杆相对于基坐标系的位姿
struct FKResult {
    std::array<Eigen::Isometry3d, 6> T_0i;   // 基座到各连杆坐标系的变换
    Eigen::Isometry3d T_0e;                  // 基座到末端工具 (attachment_site) 的变换
    std::array<Eigen::Vector3d, 6> z_axes;   // 各关节转轴在基坐标系下的方向
    std::array<Eigen::Vector3d, 6> p_joints; // 各关节原点在基坐标系下的空间坐标
};



FKResult fk;






// 正运动学：输入关节角 q，输出各连杆/工具相对底座的位姿、关节轴和关节原点。
FKResult forwardKinematics(const Vector6d& q, const ur5e::UR5eModel& model);

// 几何雅可比：利用叉乘公式构造。上 3 行线速度，下 3 行角速度，均在底座系。
// 末端点使用 T_0e（工具点），保证和 IK 的目标点一致。
Matrix6d computeJacobian(const FKResult& fk);

// RNEA：输入 q、dq、ddq，输出 tau = M(q)ddq + C(q,dq)dq + G(q)。
// 重力通过“基座加速度 = -g”的方式并入前向递推。
// 注意：输出不包含关节 armature；和 MuJoCo 对比时需补 0.1 * ddq。
Vector6d rnea(const Vector6d &q, const Vector6d &dq, const Vector6d &ddq,const ur5e::UR5eModel &model);

// 正向动力学函数：M * ddq + C_dq + G = tau
// M * ddq = tau - C_dq - G  --> 利用 Eigen LDLT 分解数值极快
inline Vector6d forwardDynamics(const Matrix6d& M, const Vector6d& C_dq, const Vector6d& G, const Vector6d& tau) {
    return M.ldlt().solve(tau - C_dq - G);
}

// DLS 逆运动学：
//   T_target : 底座坐标系下的“工具点”目标位姿（不是世界系，也不是法兰系）
//   q_init   : 迭代初值
//   q_result : 输出解
//   返回 true 表示位姿误差进入容差；false 表示未收敛，q_result 是最后一次迭代结果。
bool inverseKinematics(const Eigen::Isometry3d &T_target,const Vector6d &q_init, Vector6d &q_result,const ur5e::UR5eModel &model);

// 演示控制入口：viewer 每个仿真步都会调用一次。
// Position 模式：把关节角目标交给 MuJoCo 的位置执行器；
// Torque   模式：力矩级 PD + 重力补偿。
void control(Ur5e& arm, Mode mode) {
    const auto state = arm.state();

     // 1. 零拷贝映射：直接引用 MuJoCo 的 q/dq，避免每步拷贝
    Eigen::Map<const Vector6d> q_curr(state.q.data());
    Eigen::Map<const Vector6d> dq_curr(state.dq.data());

    // 2. 正运动学：更新工具点位姿、各关节轴和关节原点（均在底座系）
    fk = forwardKinematics(q_curr, robot);

    // 3. 用 RNEA 取动力学各项
    //    G    = RNEA(q, 0, 0)
    //    C*dq = RNEA(q, dq, 0) - G
    //    M 的第 i 列 = RNEA(q, 0, e_i) - G
    //    当前 PD+G 控制只用到 G；M/C_dq 先保留用于验证和后续计算力矩。
    Vector6d G  = rnea(q_curr, Vector6d::Zero(), Vector6d::Zero(), robot);

    Vector6d C_dq = rnea(q_curr, dq_curr, Vector6d::Zero(), robot) - G;

    // 这个 M 是“刚体质量矩阵”，不包含每轴 0.1 的 armature。
    Matrix6d M = Matrix6d::Zero();
    for(int i = 0; i < 6; i++) {
        M.col(i) = rnea(q_curr, Vector6d::Zero(), Vector6d::Unit(i), robot) - G;
    }

    // 如果需要和 MuJoCo 的 mj_fullM 对比，或用于正向动力学，需要补上 armature：
    // M.diagonal().array() += robot.joint_armature_kg_m2;

    // 4. 参考轨迹：home 姿态 + J2 正弦
    //    dq_ref/ddq_ref 是解析导数；PD+G 只用 dq_ref，ddq_ref 留给计算力矩。
    auto q_ref = arm.home();
    Joints dq_ref{};    // 初始化为 0
    Joints ddq_ref{};   // 初始化为 0

    const double A = 0.35;   // J2 摆幅 rad
    const double w = 10.0;   // 角频率 rad/s

    q_ref[1]   += A * std::sin(w * state.time);
    dq_ref[1]   = A * w * std::cos(w * state.time);
    ddq_ref[1]  = -A * w * w * std::sin(w * state.time);

    // 5. 位置模式：直接交给 MuJoCo 的位置伺服
    if (mode == Mode::Position) {
        arm.stepPosition(q_ref);
        return;
    }

    // 6. 力矩模式：tau = G + Kp*(q_d-q) + Kd*(dq_d-dq)
    //    这里的增益是力矩级增益（N·m/rad、N·m·s/rad），
    //    2000/500 已经接近位置伺服的刚度，注意 150/28 N·m 的限幅。
    Joints tau_out;
    for (int i = 0; i < 6; ++i) {
        tau_out[i] = G[i]
                   + 2000.0 * (q_ref[i] - q_curr[i])
                   + 500.0 * (dq_ref[i] - dq_curr[i]);
    }

    arm.stepTorque(tau_out);
}

int main(int argc, char** argv) {
    // viewer 每个仿真步都会调用 control() 回调；这里只负责启动。
    return showUr5e(argc, argv, control);
}



// 正运动学：从底座开始，按“固定安装位姿 -> 关节旋转”的顺序逐级累乘。
// 返回的 T_0i/T_0e 均为“底座 -> 连杆/工具”的变换，不是反向变换。
FKResult forwardKinematics(const Vector6d& q, const ur5e::UR5eModel& model)
{

    FKResult result;

    // 1. 基座初始变换。
    //    当前 FK 以底座为根，所以从单位阵开始；如果以后要输出世界系位姿，
    //    需要在这里先乘上 base_pose_in_world。
    Eigen::Isometry3d T_current = Eigen::Isometry3d::Identity();


    // 2. 逐连杆递推计算 T_0i、关节原点 p_joints 和关节转轴方向 z_axes
    for (int i = 0; i < 6; ++i) {
        // 当前关节绕子连杆局部轴旋转 q[i]。
        // 轴经过子坐标系原点，所以 T_joint 只有旋转、没有平移。
        Eigen::Isometry3d T_joint = Eigen::Isometry3d::Identity();
        T_joint.linear() = Eigen::AngleAxisd(q[i], model.joints[i].axis_in_link).toRotationMatrix();

        // 右乘递推：T_0^i = T_0^{i-1} * T_{i-1,i}^{offset} * T_joint(q_i)
        T_current = T_current * model.joints[i].T_parent_to_link * T_joint;

        // 保存第 i 个连杆相对于底座的位姿
        result.T_0i[i] = T_current;

        // 第 i 个关节原点（= 子连杆坐标系原点）在底座系中的位置
        result.p_joints[i] = T_current.translation();

        // 第 i 个关节轴在底座系中的方向。
        // model 中的 axis_in_link 是子连杆系下的方向，用 R_0i 转到基座系。
        result.z_axes[i] = T_current.linear() * model.joints[i].axis_in_link;
    }

    // 3. 工具点（attachment_site）相对底座的位姿。
    //    tool_pose_in_flange 描述了工具相对法兰（wrist_3_link）的固定偏置和旋转。
    result.T_0e = result.T_0i[5] * model.tool_pose_in_flange;

    return result;
}


// 几何雅可比（底座系，工具点）。
// 对第 i 个转动关节：
//   Jv_i = z_i × (p_e - p_i)
//   Jw_i = z_i
// 其中 p_e 是工具点 T_0e 的位置，p_i 是第 i 个关节原点。
// 返回矩阵上 3 行是线速度，下 3 行是角速度，列顺序对应 J1..J6。
Matrix6d computeJacobian(const FKResult& fk)
{
    Matrix6d result = Matrix6d::Zero();

    // 工具点位置：必须和 IK 的 T_target 使用同一个点
    const Eigen::Vector3d p_e = fk.T_0e.translation();

    for (int i = 0; i < 6; ++i) {

        const Eigen::Vector3d& z = fk.z_axes[i];

        // 线速度雅可比：关节轴 × 从关节指向工具点的向量
        const Eigen::Vector3d v_i =
            z.cross(p_e - fk.p_joints[i]);

        result.block<3,1>(0,i) = v_i;

        // 角速度雅可比：转动关节的角速度方向就是关节轴
        result.block<3,1>(3,i) = z;
    }

    return result;
}

// 牛顿-欧拉递推（Recursive Newton-Euler, RNEA）。
// 输入 q、dq、ddq，输出 tau = M(q)ddq + C(q,dq)dq + G(q)。
// 全部向量都在底座系下计算；重力通过把基座加速度设为 -g 注入。
// 该输出是“刚体部分”，不含关节 armature。
Vector6d rnea(const Vector6d &q, const Vector6d &dq, const Vector6d &ddq,
              const ur5e::UR5eModel &model) {
  constexpr int DOF = 6;

  Vector6d tau = Vector6d::Zero();

  // 1. 逐连杆缓存（全部在底座系）
  std::array<Vector3d, DOF> z_i;     // 关节 i 的转轴方向
  std::array<Vector3d, DOF> r_i;     // 父关节原点到当前关节原点的位移
  std::array<Vector3d, DOF> r_com_i; // 连杆原点到质心的位移
  std::array<Vector3d, DOF> f_i;     // 连杆自身的惯性力 F_i
  std::array<Vector3d, DOF> n_i;     // 连杆自身绕质心的惯性力矩 N_i

  // 2. 基座初始化
  Eigen::Isometry3d T_current = Eigen::Isometry3d::Identity();

  Vector3d omega = Vector3d::Zero(); // 基座角速度
  Vector3d alpha = Vector3d::Zero(); // 基座角加速度
  Vector3d acc = -model.gravity_world; // 基座线加速度取 -g，等效注入重力

  Eigen::Vector3d p_prev = Vector3d::Zero(); // 上一关节原点位置

  // =================================================
  // 3. 正向递推
  // =================================================

  for (int i = 0; i < DOF; ++i) {
    // 获取当前关节和连杆
    const auto &joint = model.joints[i];
    const auto &link = joint.link;

    // 3.1 固定安装变换：父连杆 -> 子连杆零位
    T_current = T_current * joint.T_parent_to_link;

    // 3.2 叠加关节旋转：子连杆零位 -> 子连杆当前位姿
    //     旋转轴在子连杆系中，且经过子系原点。
    const Matrix3d R_pre = T_current.linear();

    const Matrix3d R_joint =
        Eigen::AngleAxisd(q[i], joint.axis_in_link).toRotationMatrix();

    T_current.linear() = R_pre * R_joint;

    // 缓存当前旋转矩阵及其转置，后面在局部系/基座系之间转换用
    const Matrix3d R = T_current.linear();
    const Matrix3d Rt = R.transpose();

    // 3.3 关节位置和相对位移
    //     r_i[i] 是“父关节原点 -> 当前关节原点”的向量，不是绝对坐标。
    const Vector3d p = T_current.translation();

    r_i[i] = p - p_prev;

    p_prev = p;

    // 3.4 当前关节轴方向（基座系）
    z_i[i] = R * joint.axis_in_link;

    // 3.5 连杆原点到质心的位移（基座系）
    r_com_i[i] = R * link.com_m;

    // 3.6 关节原点线加速度递推（使用父连杆的 omega/alpha）：
    //     a_i = a_{i-1} + alpha_{i-1} × r_i
    //                    + omega_{i-1} × (omega_{i-1} × r_i)
    acc += alpha.cross(r_i[i]) + omega.cross(omega.cross(r_i[i]));

    // 3.7 角速度递推：omega_i = omega_{i-1} + dq_i * z_i
    omega += dq[i] * z_i[i];

    // 3.8 角加速度递推：
    //     alpha_i = alpha_{i-1} + ddq_i * z_i
    //               + dq_i * (omega_{i-1} × z_i)
    //     这里用的是更新后的 omega_i；因为新增的 dq_i*z_i 与 z_i 平行，
    //     叉乘结果与用 omega_{i-1} 相同。
    alpha += ddq[i] * z_i[i] + dq[i] * omega.cross(z_i[i]);

    // 3.9 质心线加速度：
    //     a_ci = a_i + alpha_i × r_com + omega_i × (omega_i × r_com)
    const Vector3d acc_com =
        acc + alpha.cross(r_com_i[i]) + omega.cross(omega.cross(r_com_i[i]));

    // 3.10 连杆自身惯性力 F_i = m_i * a_ci
    f_i[i] = link.mass_kg * acc_com;

    // 3.11 惯性力矩 N_i = R * (I_local * alpha_local
    //                          + omega_local × (I_local * omega_local))
    //      先把 omega/alpha 转到连杆局部系，计算完再转回基座系。
    const Matrix3d &I_local = link.inertia_kg_m2;

    const Vector3d omega_local = Rt * omega;

    const Vector3d alpha_local = Rt * alpha;

    const Vector3d Iomega = I_local * omega_local;

    const Vector3d n_local = I_local * alpha_local + omega_local.cross(Iomega);

    // 转换回基座坐标系
    n_i[i] = R * n_local;
  }

  // =================================================
  // 4. 反向递推
  // =================================================

  // f_next / n_next 表示“当前连杆下游所有连杆”传来的总力/总力矩。
  Vector3d f_next = Vector3d::Zero();
  Vector3d n_next = Vector3d::Zero();

  for (int i = DOF - 1; i >= 0; --i) {
    // 当前连杆自身惯性力对关节原点的力矩：
    //   N_i + r_com × F_i
    Vector3d n_total = n_i[i] + r_com_i[i].cross(f_i[i]) + n_next;

    // 下游总力 f_next 作用在下一个关节原点 p_{i+1}，
    // r_i[i+1] = p_{i+1} - p_i，正好是它对当前关节的力臂。
    if (i < DOF - 1) {
      n_total += r_i[i + 1].cross(f_next);
    }

    // 总力递推：f_i = F_i + f_{i+1}
    f_next += f_i[i];

    // 保存当前关节处的总力矩，供上一个关节使用
    n_next = n_total;

    // 关节驱动力矩 = 关节轴方向上的力矩分量
    tau[i] = z_i[i].dot(n_total);
  }

  return tau;
}

// ============================================================================
// 阻尼最小二乘逆运动学（DLS IK）
//
// 输入：
//   T_target : 底座系下的工具点目标位姿（必须是工具点，不是法兰；不是世界系）
//   q_init   : 迭代初值
// 输出：
//   q_result : 求解结果
//   bool     : true = 进入位姿容差；false = 未收敛，q_result 为最后一次迭代值
//
// 每次迭代：
//   e_p = p_target - p_current
//   e_R = Log(R_target * R_current^T)       // 基座系姿态误差
//   e_w = [e_p; w_r * e_R]
//   J_w = [J_v; w_r * J_w]
//   dq  = J_w^T (J_w J_w^T + lambda^2 I)^-1 e_w
//
// 说明：
//   - 目标点和雅可比都使用 T_0e（工具点），保证一致性；
//   - 姿态误差和雅可比旋转行都乘 w_r，和回溯代价保持同一权重；
//   - 当前实现暂未检查关节限位，接入控制前应补充；
//   - 姿态误差接近 π 时轴符号可能不唯一，这是 angle-axis 表示的固有问题。
// ============================================================================
bool inverseKinematics(const Eigen::Isometry3d &T_target,const Vector6d &q_init, Vector6d &q_result,const ur5e::UR5eModel &model) {
  // 1. 初始化参数
  Vector6d q = q_init;

  const int max_iter = 200;    // 最大外层迭代次数
  const double pos_tol = 1e-4; // 位置误差 0.1 mm
  const double rot_tol = 1e-3; // 姿态误差 0.001 rad
  const double lambda = 0.02;  // DLS 阻尼系数，抑制奇异位形附近的大步长
  const double rot_weight = 0.3; // 姿态误差权重，和回溯代价保持一致
  const double max_step = 0.2; // 每次最大关节变化量 rad

  Matrix6d I = Matrix6d::Identity();

  // 2. 迭代求解
  for (int i = 0; i < max_iter; ++i) {

    // 2.1 当前关节角对应的正运动学
    FKResult fk = forwardKinematics(q, model);
    Eigen::Isometry3d T_current = fk.T_0e;

    // 2.2 位置误差（基座系）
    Vector3d e_pos = T_target.translation() - T_current.translation();

    // 2.3 姿态误差（基座系）
    //     R_target * R_current^T 是“把当前姿态转到目标姿态”的旋转；
    //     它的旋转向量正好可以当作基座系下的角速度方向。
    Matrix3d R_error = T_target.linear() * T_current.linear().transpose();

    Eigen::AngleAxisd aa(R_error);

    Vector3d e_rot = aa.angle() * aa.axis();

    // 2.4 收敛判断：位置和姿态分别设容差
    if (e_pos.norm() < pos_tol && e_rot.norm() < rot_tol) {
      q_result = q;
      return true;
    }

    // 2.5 构造加权误差：姿态项乘 rot_weight，使量纲/权重一致
    Vector6d error;
    error.head<3>() = e_pos;
    error.tail<3>() = rot_weight * e_rot;

    // 2.6 几何雅可比，并对旋转行施加同样的权重
    Matrix6d J = computeJacobian(fk);
    Matrix6d J_weighted = J;
    J_weighted.bottomRows<3>() = rot_weight * J.bottomRows<3>();

    // 2.7 DLS 求解关节增量
    //     dq = Jw^T * (Jw*Jw^T + lambda^2*I)^-1 * ew
    //     lambda 用来抑制奇异位形附近的大关节速度。
    Matrix6d A = J_weighted * J_weighted.transpose() + lambda * lambda * I;

    Vector6d dq = J_weighted.transpose() * A.ldlt().solve(error);

    // 2.8 限制单次迭代的最大关节变化量
    double step = dq.cwiseAbs().maxCoeff();

    if (step > max_step) {
      dq *= max_step / step;
    }

    // 2.9 回溯线搜索：如果整步让代价变大，就折半尝试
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

      // 和 DLS 使用同一套权重：位置 1，姿态 rot_weight
      double cost_new = pos_err.squaredNorm()
                      + rot_weight * rot_weight * rot_err.squaredNorm();

      if (cost_new < cost) {
        q = q_new;
        accepted = true;
        break;
      }

      alpha *= 0.5;
    }

    // 所有步长都无法降低代价，认为当前初值陷入局部极小/不可达
    if (!accepted) {
      break;
    }
  }

  // 3. 未收敛：返回最后一次迭代结果，调用方必须检查返回值
  q_result = q;
  return false;
}
