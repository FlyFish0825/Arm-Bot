// ============================================================================
// UR5e 学习工程
//
// 本文件包含：
//   1. 正运动学 forwardKinematics
//   2. 几何雅可比 computeJacobian
//   3. 牛顿-欧拉递推 rnea
//   4. 阻尼最小二乘逆运动学（固定/自适应/逐奇异值三种阻尼模式 + 多初值管理器）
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
#include <limits>
#include <random>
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

// ============================================================================
// 阻尼最小二乘逆运动学（DLS IK），三种阻尼模式共用同一套主循环
//
//   IKMode::FixedDLS     方案一：固定阻尼 + LDLT，计算量最小
//   IKMode::AdaptiveDLS  方案二：最小奇异值决定全局阻尼 + SVD
//   IKMode::SelectiveDLS 方案三：逐奇异值阻尼 + SVD
//
// 输入：
//   T_target : 底座坐标系下的“工具点”目标位姿（不是世界系，也不是法兰系）
//   q_init   : 迭代初值
//   q_result : 输出解（未收敛时为最后一次迭代结果）
//   mode     : 用哪种阻尼模式
//   params   : 迭代参数，默认值即原来写死在函数里的常量
//   返回 IKStatus：Converged 表示进入容差，其余表示具体的失败原因。
// ============================================================================

// 三种阻尼模式
enum class IKMode
{
  FixedDLS,      // 固定阻尼 + LDLT
  AdaptiveDLS,   // 最小奇异值自适应阻尼 + SVD
  SelectiveDLS   // 逐奇异值阻尼 + SVD
};

// 单次求解的退出状态。失败原因供多初值管理器分流：
// MaxIterations 值得续算；LineSearchFailed 已经卡死，续算无意义。
enum class IKStatus
{
  Converged,         // 位姿误差进入容差
  MaxIterations,     // 迭代次数用完
  LineSearchFailed,  // 回溯找不到下降步，卡在局部极小
  NumericalFailure   // LDLT/SVD 求解失败或增量非有限
};

// 三种模式共用的迭代参数
struct IKParams
{
  int max_iter = 200;              // 外层最大迭代次数（暖启动/随机初值共用）
  int max_backtrack = 10;          // 回溯折半次数
  double pos_tol = 1e-4;           // 位置收敛容差 0.1 mm
  double rot_tol = 1e-3;           // 姿态收敛容差 0.001 rad
  double rot_weight = 0.3;         // 姿态误差权重

  double fixed_lambda = 0.02;      // 方案一：固定阻尼系数
  double sigma_threshold = 0.05;   // 方案二/三：奇异值阈值
  double lambda_max = 0.03;        // 方案二/三：最大阻尼
  double max_step = 0.2;           // 单次迭代最大关节变化量 rad

  // 多初值管理器专用
  int warm_recover_iter = 500;     // 暖启动“次数用完”后续算的迭代上限
  int random_seeds = 8;            // 随机初值个数
  Vector6d select_weight = Vector6d::Ones();  // 选解距离权重 w_i
};

IKStatus inverseKinematics(const Eigen::Isometry3d &T_target, const Vector6d &q_init, Vector6d &q_result,
                           const ur5e::UR5eModel &model,
                           IKMode mode = IKMode::FixedDLS, const IKParams &params = IKParams{});

// 多初值 IK 管理器：
//   1. 暖启动（1 个初值）优先；
//   2. 按失败原因分流：MaxIterations 续算到 warm_recover_iter，其余直接进随机池；
//   3. 随机初值池按各关节对称限位采样 random_seeds 个；
//   4. 多个成功解里选离 q_current 最近的一个，避免关节突然大跳变。
// q_warm 为上一次成功的关节解，q_current 为当前关节角（选解基准）。
// rng 由调用方提供并固定种子，保证可复现。
IKStatus inverseKinematicsMultiStart(const Eigen::Isometry3d &T_target, const Vector6d &q_warm,
                                     const Vector6d &q_current, Vector6d &q_result,
                                     const ur5e::UR5eModel &model, std::mt19937 &rng,
                                     IKMode mode = IKMode::FixedDLS, const IKParams &params = IKParams{});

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
// 三种阻尼模式共用同一套误差计算、步长限制和回溯搜索，只有关节增量的求解方式不同：
//   FixedDLS     : 固定 lambda，LDLT 解 dq = J^T (J J^T + lambda^2 I)^-1 e
//   AdaptiveDLS  : 最小奇异值决定全局 lambda，SVD 形式
//   SelectiveDLS : 每个奇异方向独立 lambda，SVD 形式
//
// 说明：
//   - 方案二/三用 SVD 不是因为必须，而是因为要读奇异值；
//     固定 lambda 时 LDLT 最省，三种写法在数学上是同一个阻尼伪逆；
//   - 目标点和雅可比都使用 T_0e（工具点），保证一致性；
//   - 姿态误差和雅可比旋转行都乘 rot_weight，和回溯代价保持同一权重；
//   - 当前实现暂未检查关节限位，接入控制前应补充；
//   - 姿态误差接近 π 时轴符号可能不唯一，这是 angle-axis 表示的固有问题。
// ============================================================================
IKStatus inverseKinematics(const Eigen::Isometry3d &T_target, const Vector6d &q_init, Vector6d &q_result,
                           const ur5e::UR5eModel &model, IKMode mode, const IKParams &params)
{
  Vector6d q = q_init;

  // 0. 默认失败原因：迭代次数用完；break 时再覆盖成具体原因
  IKStatus status = IKStatus::MaxIterations;

  // 1. 初始正运动学（迭代中复用，回溯成功后更新）
  FKResult fk = forwardKinematics(q, model);

  for (int iter = 0; iter < params.max_iter; ++iter) {

    // 2. 位姿误差（基座系）
    //    e_R = Log(R_target * R_current^T)，旋转向量即基座系下的角速度方向
    Vector3d e_pos = T_target.translation() - fk.T_0e.translation();

    Eigen::AngleAxisd aa(T_target.linear() * fk.T_0e.linear().transpose());
    Vector3d e_rot = aa.angle() * aa.axis();

    // 3. 代价（位置 1，姿态 rot_weight）与收敛判断
    const double pos_sq = e_pos.squaredNorm();
    const double rot_sq = e_rot.squaredNorm();
    const double cost = pos_sq + params.rot_weight * params.rot_weight * rot_sq;

    if (pos_sq < params.pos_tol * params.pos_tol &&
        rot_sq < params.rot_tol * params.rot_tol) {
      q_result = q;
      return IKStatus::Converged;
    }

    // 4. 加权误差与加权雅可比，旋转行和姿态误差用同一个权重
    Vector6d error;
    error.head<3>() = e_pos;
    error.tail<3>() = params.rot_weight * e_rot;

    Matrix6d J = computeJacobian(fk);
    J.bottomRows<3>() *= params.rot_weight;

    // 5. 按模式求关节增量
    Vector6d dq = Vector6d::Zero();
    bool solved = false;

    switch (mode) {
    case IKMode::FixedDLS: {
      // dq = J^T (J J^T + lambda^2 I)^-1 e，lambda > 0 保证矩阵正定
      Matrix6d A = J * J.transpose()
                 + params.fixed_lambda * params.fixed_lambda * Matrix6d::Identity();

      Eigen::LDLT<Matrix6d> ldlt(A);

      if (ldlt.info() == Eigen::Success) {
        Vector6d y = ldlt.solve(error);
        dq = J.transpose() * y;
        solved = ldlt.info() == Eigen::Success && dq.allFinite();
      }
      break;
    }

    case IKMode::AdaptiveDLS: {
      // 最小奇异值决定全局阻尼：远离奇异点不阻尼，接近时平滑增大到 lambda_max
      Eigen::JacobiSVD<Matrix6d> svd(J, Eigen::ComputeFullU | Eigen::ComputeFullV);

      const Vector6d &sigma = svd.singularValues();

      double lambda = 0.0;

      if (sigma.minCoeff() < params.sigma_threshold) {
        const double ratio = sigma.minCoeff() / params.sigma_threshold;
        lambda = params.lambda_max * (1.0 - ratio * ratio);
      }

      // 阻尼伪逆增益：sigma_i / (sigma_i^2 + lambda^2)
      Vector6d gain;

      for (int i = 0; i < 6; ++i) {
        const double s = sigma[i];
        gain[i] = s / (s * s + lambda * lambda);
      }

      dq = svd.matrixV() * gain.asDiagonal() * svd.matrixU().transpose() * error;
      solved = dq.allFinite();
      break;
    }

    case IKMode::SelectiveDLS: {
      // 每个奇异方向独立阻尼：只有接近奇异的方向被抑制，正常方向保持普通伪逆
      Eigen::JacobiSVD<Matrix6d> svd(J, Eigen::ComputeFullU | Eigen::ComputeFullV);

      const Vector6d &sigma = svd.singularValues();

      Vector6d gain;

      for (int i = 0; i < 6; ++i) {
        const double s = sigma[i];

        double lambda_i = 0.0;

        if (s < params.sigma_threshold) {
          const double ratio = s / params.sigma_threshold;
          lambda_i = params.lambda_max * (1.0 - ratio * ratio);
        }

        gain[i] = s / (s * s + lambda_i * lambda_i);
      }

      dq = svd.matrixV() * gain.asDiagonal() * svd.matrixU().transpose() * error;
      solved = dq.allFinite();
      break;
    }
    }

    if (!solved) {
      status = IKStatus::NumericalFailure;
      break;
    }

    // 6. 限制单次迭代的最大关节变化量
    const double step = dq.cwiseAbs().maxCoeff();

    if (step > params.max_step) {
      dq *= params.max_step / step;
    }

    // 7. 回溯线搜索：如果整步让代价变大，就折半尝试
    double alpha = 1.0;

    bool accepted = false;

    for (int j = 0; j < params.max_backtrack; ++j) {
      Vector6d q_new = q + alpha * dq;

      FKResult fk_new = forwardKinematics(q_new, model);

      Vector3d pos_err = T_target.translation() - fk_new.T_0e.translation();

      Eigen::AngleAxisd aa_new(T_target.linear() * fk_new.T_0e.linear().transpose());
      Vector3d rot_err = aa_new.angle() * aa_new.axis();

      // 和主循环使用同一套权重：位置 1，姿态 rot_weight
      const double cost_new = pos_err.squaredNorm()
                            + params.rot_weight * params.rot_weight * rot_err.squaredNorm();

      if (cost_new < cost) {
        q = q_new;
        fk = fk_new;  // 缓存 FK，下一轮迭代不再重复计算
        accepted = true;
        break;
      }

      alpha *= 0.5;
    }

    // 所有步长都无法降低代价，认为当前初值陷入局部极小/不可达
    if (!accepted) {
      status = IKStatus::LineSearchFailed;
      break;
    }
  }

  // 8. 返回最后结果；调用方通过返回值判断状态
  q_result = q;

  Vector3d e_pos = T_target.translation() - fk.T_0e.translation();
  Eigen::AngleAxisd aa(T_target.linear() * fk.T_0e.linear().transpose());
  Vector3d e_rot = aa.angle() * aa.axis();

  // 最后一步可能刚好进容差，但循环在开头还没检查到
  const bool converged = e_pos.squaredNorm() < params.pos_tol * params.pos_tol &&
                         e_rot.squaredNorm() < params.rot_tol * params.rot_tol;

  return converged ? IKStatus::Converged : status;
}

// ============================================================================
// 多初值 IK 管理器
//
// 策略（和阻尼模式解耦，三种 IKMode 通用）：
//   1. 暖启动：1 个初值（上一周期解），max_iter = params.max_iter；
//   2. 失败分流：
//        MaxIterations    -> 从上次迭代结果续算，max_iter = warm_recover_iter；
//        LineSearchFailed -> 已卡死，续算无用，直接进随机池；
//        NumericalFailure -> 直接进随机池；
//   3. 随机池：按各关节对称限位 [-limit, +limit] 均匀采样 random_seeds 个初值；
//   4. 多个成功解按 Σ (q_i - q_current_i)^2 选最近的，减少关节突然大跳变。
//
// 说明：
//   - 随机池候选需通过关节限位检查，超限解丢弃；
//   - 暂未做自碰撞检查（项目还没有碰撞模型），接入时在候选筛选处补充；
//   - 全部失败时返回暖启动的最后状态，q_result 为暖启动最后一次迭代结果。
// ============================================================================
IKStatus inverseKinematicsMultiStart(const Eigen::Isometry3d &T_target, const Vector6d &q_warm,
                                     const Vector6d &q_current, Vector6d &q_result,
                                     const ur5e::UR5eModel &model, std::mt19937 &rng,
                                     IKMode mode, const IKParams &params)
{
  // 1. 暖启动
  IKStatus status = inverseKinematics(T_target, q_warm, q_result, model, mode, params);

  if (status == IKStatus::Converged)
    return status;

  // 2. 只有“次数用完”值得续算；q_result 是上次迭代结果，从它继续
  if (status == IKStatus::MaxIterations) {
    IKParams recover = params;
    recover.max_iter = params.warm_recover_iter;

    status = inverseKinematics(T_target, q_result, q_result, model, mode, recover);

    if (status == IKStatus::Converged)
      return status;
  }

  // 3. 随机初值池
  std::uniform_real_distribution<double> unit(0.0, 1.0);

  bool found = false;
  Vector6d best = Vector6d::Zero();
  double best_dist = std::numeric_limits<double>::max();

  for (int k = 0; k < params.random_seeds; ++k) {
    // 按各关节对称限位均匀采样
    Vector6d seed;

    for (int i = 0; i < 6; ++i) {
      const double lim = model.joints[i].angle_limit_rad;
      seed[i] = (2.0 * unit(rng) - 1.0) * lim;
    }

    Vector6d q_try;

    if (inverseKinematics(T_target, seed, q_try, model, mode, params) != IKStatus::Converged)
      continue;

    // 关节限位检查：超限解丢弃
    bool in_limits = true;

    for (int i = 0; i < 6; ++i) {
      if (std::abs(q_try[i]) > model.joints[i].angle_limit_rad) {
        in_limits = false;
        break;
      }
    }

    if (!in_limits)
      continue;

    // 选离当前关节位置最近的解：Σ w_i (q_i - q_current_i)^2
    const double dist =
        (q_try - q_current).cwiseProduct(params.select_weight).squaredNorm();

    if (!found || dist < best_dist) {
      found = true;
      best = q_try;
      best_dist = dist;
    }
  }

  // 4. 随机池也没解出来：保留暖启动最后一次迭代结果
  if (found) {
    q_result = best;
    return IKStatus::Converged;
  }

  return status;
}
