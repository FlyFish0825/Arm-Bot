// ImpedanceControllerFor 单元测试：参数校验、刚度/阻尼映射、弹簧误差钳位、重力/摩擦前馈、
// 平滑摩擦模型与速度来源、力矩限幅、零空间姿态项、非法输入保护、零堆分配与单拍耗时统计。
// 单位：长度 [m]、角度 [rad]、力/力矩 [N]/[N·m]。
// 判定：全部断言通过时返回 0，任一失败打印并返回 1。

#include "arm_ctrl/control/impedance_controller.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                  \
    do {                                                                             \
        if (!(cond)) {                                                               \
            std::printf("  [失败] %s:%d: %s\n", __FILE__, __LINE__, #cond);          \
            ++g_failures;                                                            \
        }                                                                            \
    } while (0)

using arm_ctrl::ImpedanceControllerFor;
using arm_ctrl::ImpedanceInputFor;
using arm_ctrl::ImpedanceParamsFor;
using arm_ctrl::ImpedanceStatus;

constexpr int kN = 6;

// 功能：构造 N=6 的单位雅可比与零位姿输入（世界系恒等），便于手算校验。
ImpedanceInputFor<kN> makeIdentityInput() {
    ImpedanceInputFor<kN> in;
    in.target_pose = arm_ctrl::Pose::Identity();
    in.current_pose = arm_ctrl::Pose::Identity();
    in.J.setIdentity();
    return in;
}

// 功能：参数校验与在线改参语义。
void testValidation() {
    std::printf("[1] 参数校验\n");
    auto make = [] {
        ImpedanceParamsFor<kN> p;
        p.K.setConstant(100.0);
        p.D.setConstant(20.0);
        return p;
    };
    ImpedanceParamsFor<kN> bad = make();
    bad.K[0] = -1.0;
    bool thrown = false;
    try { ImpedanceControllerFor<kN> c(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    bad = make();
    bad.torque_limit[2] = -1.0;
    thrown = false;
    try { ImpedanceControllerFor<kN> c(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    bad = make();
    bad.posture_stiffness = -0.5;
    thrown = false;
    try { ImpedanceControllerFor<kN> c(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    bad = make();
    bad.friction_default_params.coulomb_nm[0] = -0.1;  // 默认摩擦系数非法
    bad.friction_user = &bad.friction_default_params;
    thrown = false;
    try { ImpedanceControllerFor<kN> c(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    ImpedanceControllerFor<kN> c(make());
    ImpedanceParamsFor<kN> bad2 = make();
    bad2.D[3] = -2.0;
    thrown = false;
    try { c.setParams(bad2); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);
    CHECK(std::abs(c.params().D[3] - 20.0) < 1e-12);  // 非法参数不生效
}

// 功能：零误差、零速度、零重力时输出为零。
void testZero() {
    std::printf("[2] 零输入\n");
    ImpedanceParamsFor<kN> p;
    p.K.setConstant(200.0);
    p.D.setConstant(20.0);
    ImpedanceControllerFor<kN> c(p);
    const auto in = makeIdentityInput();
    arm_ctrl::JointVecFor<kN> tau;
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    CHECK(tau.isZero(0.0));
}

// 功能：刚度映射与各向异性：仅 x 向误差 0.01m、Kx=100 时 tau=Fx=1N，其余轴为零。
void testStiffness() {
    std::printf("[3] 刚度映射与各向异性\n");
    ImpedanceParamsFor<kN> p;
    p.K << 100, 100, 600, 20, 20, 20;
    p.D.setZero();
    ImpedanceControllerFor<kN> c(p);
    auto in = makeIdentityInput();
    in.target_pose.translation().x() = 0.01;
    arm_ctrl::JointVecFor<kN> tau;
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    CHECK(std::abs(tau[0] - 1.0) < 1e-12);
    for (int i = 1; i < kN; ++i) CHECK(std::abs(tau[i]) < 1e-12);

    in.target_pose = arm_ctrl::Pose::Identity();
    in.target_pose.translation().z() = 0.01;  // Kz=600 -> 6N
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    CHECK(std::abs(tau[2] - 6.0) < 1e-12);

    // 转动刚度：绕 z 误差 0.01rad，K_rot_z=20 -> 0.2 N·m
    in.target_pose = arm_ctrl::Pose::Identity();
    in.target_pose.linear() = Eigen::AngleAxisd(0.01, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    CHECK(std::abs(tau[5] - 0.2) < 1e-9);
}

// 功能：阻尼映射：当前速度 0.1 m/s（x），Dx=20 -> tau_x=-2。
void testDamping() {
    std::printf("[4] 阻尼映射\n");
    ImpedanceParamsFor<kN> p;
    p.K.setZero();
    p.D << 20, 20, 20, 2, 2, 2;
    ImpedanceControllerFor<kN> c(p);
    auto in = makeIdentityInput();
    in.current_twist[0] = 0.1;
    arm_ctrl::JointVecFor<kN> tau;
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    CHECK(std::abs(tau[0] + 2.0) < 1e-12);
}

// 功能：重力补偿与默认摩擦前馈（库仑+粘滞）叠加正确。
void testGravityFriction() {
    std::printf("[5] 重力与默认摩擦前馈\n");
    ImpedanceParamsFor<kN> p;
    p.K.setZero();
    p.D.setZero();
    p.friction_default_params.coulomb_nm.setConstant(0.5);
    p.friction_default_params.viscous_nms_rad.setConstant(0.2);
    p.friction_user = &p.friction_default_params;
    ImpedanceControllerFor<kN> c(p);
    auto in = makeIdentityInput();
    in.gravity_nm << 1, 2, 3, 4, 5, 6;
    in.dq << 0.5, -0.5, 0.0, 1.0, -1.0, 0.0;
    arm_ctrl::JointVecFor<kN> tau;
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    const double expect[kN] = {1.0 + (0.5 + 0.2 * 0.5), 2.0 - (0.5 + 0.2 * 0.5), 3.0,
                               4.0 + (0.5 + 0.2 * 1.0), 5.0 - (0.5 + 0.2 * 1.0), 6.0};
    for (int i = 0; i < kN; ++i) CHECK(std::abs(tau[i] - expect[i]) < 1e-12);

}

// 自定义摩擦模型：tau_f = -(bias·dq + 0.1)，bias 由 user 传入（模拟用户自定义的辨识模型）。
void customFriction(const arm_ctrl::JointVecFor<kN>& dq, void* user,
                    arm_ctrl::JointVecFor<kN>& out) {
    const double bias = *static_cast<const double*>(user);
    for (int i = 0; i < kN; ++i) {
        out[i] = -bias * dq[i] - 0.1;
    }
}

// 功能：可插拔摩擦模型：自定义函数指针生效；置 nullptr 时完全关闭摩擦前馈。
void testCustomFriction() {
    std::printf("[5b] 自定义/禁用摩擦模型\n");
    ImpedanceParamsFor<kN> p;
    p.K.setZero();
    p.D.setZero();
    double bias = 2.0;
    p.friction_model = &customFriction;
    p.friction_user = &bias;
    ImpedanceControllerFor<kN> c(p);
    auto in = makeIdentityInput();
    in.dq.setConstant(0.25);
    arm_ctrl::JointVecFor<kN> tau;
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    for (int i = 0; i < kN; ++i) {
        CHECK(std::abs(tau[i] + (2.0 * 0.25 + 0.1)) < 1e-12);
    }

    p.friction_model = nullptr;  // 关闭摩擦前馈
    ImpedanceControllerFor<kN> c_off(p);
    CHECK(c_off.update(in, tau) == ImpedanceStatus::Ok);
    CHECK(tau.isZero(0.0));

    // 即使系数表已有值，空上下文对所有模型均关闭补偿，仍保留重力项。
    p.friction_user = nullptr;
    p.friction_default_params.coulomb_nm.setConstant(0.5);
    in.gravity_nm.setConstant(1.0);
    for (auto model : {&arm_ctrl::defaultFrictionModel<kN>, &arm_ctrl::stribeckFrictionModel<kN>,
                       &customFriction}) {
        p.friction_model = model;
        c.setParams(p);
        CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
        CHECK(tau == in.gravity_nm);
    }
}

// 功能：内置 Stribeck 摩擦模型：与解析公式逐点核对，并验证钩状形态（低速峰值 > 中速谷底、高速线性回升）。
void testStribeck() {
    std::printf("[5c] Stribeck 摩擦模型\n");
    arm_ctrl::StribeckParamsFor<kN> sp;
    sp.coulomb_nm.setConstant(0.5);       // Fc
    sp.static_nm.setConstant(1.0);        // Fs
    sp.stribeck_vel_rad_s.setConstant(0.1);  // vs
    sp.viscous_nms_rad.setConstant(0.2);  // b
    sp.shape_delta = 2.0;                 // δ（高斯型）

    ImpedanceParamsFor<kN> p;
    p.K.setZero();
    p.D.setZero();
    p.friction_model = &arm_ctrl::stribeckFrictionModel<kN>;
    p.friction_user = &sp;
    ImpedanceControllerFor<kN> c(p);

    auto in = makeIdentityInput();
    arm_ctrl::JointVecFor<kN> tau;
    auto expectAt = [](double v) {
        const double magnitude = 0.5 + (1.0 - 0.5) * std::exp(-std::pow(std::abs(v) / 0.1, 2.0));
        const double sign = v > 0 ? 1.0 : (v < 0 ? -1.0 : 0.0);
        return magnitude * sign + 0.2 * v;
    };
    const double samples[] = {0.0, 0.02, 0.05, 0.1, 0.5, 1.0, -0.05, -1.0};
    for (double v : samples) {
        in.dq.setConstant(v);
        CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
        CHECK(std::abs(tau[0] - expectAt(v)) < 1e-9);
    }

    // 钩状形态：低速峰值 > 中速谷底，高速随粘滞项线性回升
    const double peak = expectAt(0.005);
    const double valley = expectAt(0.5);
    const double high = expectAt(1.5);
    CHECK(peak > valley + 0.2);
    CHECK(high > valley);

    // 在独立参数表上构造非法特征速度，改参失败后仍使用原有效上下文。
    auto invalid = sp;
    invalid.stribeck_vel_rad_s[0] = 0.0;
    p.friction_user = &invalid;
    bool rejected = false;
    try { c.setParams(p); } catch (const std::invalid_argument&) { rejected = true; }
    CHECK(rejected);
    CHECK(c.params().friction_user == &sp);
}

// 功能：内置平滑摩擦模型：tanh 形状、补偿比例 β、粘滞项开关、各轴补偿上限、
// 前馈/观测两套平滑宽度，以及摩擦前馈的速度来源（实测或参考）。
void testSmoothFriction() {
    std::printf("[5d] 平滑摩擦模型与速度来源\n");
    arm_ctrl::SmoothFrictionParamsFor<kN> sp;
    sp.coulomb_nm.setConstant(0.5);
    sp.viscous_nms_rad.setConstant(0.2);
    sp.compensation = 0.7;
    sp.smooth_width_rad_s = 0.02;
    sp.observer_smooth_width_rad_s = 0.20;
    sp.compensate_viscous = false;

    ImpedanceParamsFor<kN> p;
    p.K.setZero();
    p.D.setZero();
    p.friction_model = &arm_ctrl::smoothFrictionModel<kN>;
    p.friction_user = &sp;
    ImpedanceControllerFor<kN> c(p);

    auto in = makeIdentityInput();
    arm_ctrl::JointVecFor<kN> tau;
    auto expectAt = [](double v) { return 0.7 * 0.5 * std::tanh(v / 0.02); };
    const double samples[] = {0.0, 0.005, 0.02, 0.1, 1.0, -0.05, -1.0};
    for (double v : samples) {
        in.dq.setConstant(v);
        CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
        CHECK(std::abs(tau[0] - expectAt(v)) < 1e-12);
    }
    CHECK(std::abs(expectAt(1e-4)) < 0.01);  // 零速附近平滑过渡，没有 sign 的满幅跳变

    // 观测模型使用更宽的平滑宽度。
    p.friction_model = &arm_ctrl::smoothObserverFrictionModel<kN>;
    c.setParams(p);
    in.dq.setConstant(0.02);
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    CHECK(std::abs(tau[0] - 0.7 * 0.5 * std::tanh(0.02 / 0.20)) < 1e-12);

    // 粘滞项默认不补偿；打开后叠加 b·v 并同样乘 β。
    sp.compensate_viscous = true;
    p.friction_model = &arm_ctrl::smoothFrictionModel<kN>;
    c.setParams(p);
    in.dq.setConstant(1.0);
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    CHECK(std::abs(tau[0] - 0.7 * (0.5 * std::tanh(1.0 / 0.02) + 0.2 * 1.0)) < 1e-12);
    sp.compensate_viscous = false;

    // 各轴补偿上限（0 表示该轴不限幅）。
    sp.max_compensation_nm.setConstant(0.1);
    c.setParams(p);
    in.dq.setConstant(1.0);
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    for (int i = 0; i < kN; ++i) CHECK(std::abs(tau[i] - 0.1) < 1e-12);

    // 速度来源：Reference 时前馈取 dq_reference，Measured 时取 dq。
    sp.max_compensation_nm.setZero();
    p.friction_velocity_source = arm_ctrl::FrictionVelocitySource::Reference;
    c.setParams(p);
    in.dq.setConstant(0.0);
    in.dq_reference.setConstant(1.0);
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    CHECK(std::abs(tau[0] - 0.7 * 0.5 * std::tanh(1.0 / 0.02)) < 1e-12);
    p.friction_velocity_source = arm_ctrl::FrictionVelocitySource::Measured;
    c.setParams(p);
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    CHECK(tau.isZero(0.0));  // 实测速度为零 -> 无补偿

    // 非法平滑参数被拒绝，且原上下文保持生效。
    auto invalid = sp;
    invalid.smooth_width_rad_s = 0.0;
    p.friction_user = &invalid;
    bool rejected = false;
    try { c.setParams(p); } catch (const std::invalid_argument&) { rejected = true; }
    CHECK(rejected);
    CHECK(c.params().friction_user == &sp);
}

// 功能：弹簧误差钳位：大位姿误差被逐分量限制后再乘刚度，上限置 0 表示关闭。
void testSpringErrorClamp() {
    std::printf("[3b] 弹簧误差钳位\n");
    ImpedanceParamsFor<kN> p;
    p.K.setConstant(100.0);
    p.D.setZero();
    ImpedanceControllerFor<kN> c(p);  // 默认上限：平移 0.1 m、转动 0.5 rad
    auto in = makeIdentityInput();
    arm_ctrl::JointVecFor<kN> tau;

    in.target_pose.translation().x() = 1.0;  // 远超 0.1 m
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    CHECK(std::abs(tau[0] - 10.0) < 1e-12);  // 100 N/m × 0.1 m

    in.target_pose.translation().x() = -1.0;  // 反向同样钳位
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    CHECK(std::abs(tau[0] + 10.0) < 1e-12);

    in.target_pose = arm_ctrl::Pose::Identity();
    in.target_pose.linear() = Eigen::AngleAxisd(2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    CHECK(std::abs(tau[5] - 100.0 * 0.5) < 1e-9);  // 转动误差钳到 0.5 rad

    in.target_pose = arm_ctrl::Pose::Identity();
    in.target_pose.translation().y() = 0.05;  // 误差在上限内时不受影响
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    CHECK(std::abs(tau[1] - 5.0) < 1e-12);

    p.max_position_error = 0.0;  // 0 表示关闭钳位
    p.max_rotation_error = 0.0;
    c.setParams(p);
    in.target_pose.translation().x() = 1.0;
    in.target_pose.translation().y() = 0.0;
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    CHECK(std::abs(tau[0] - 100.0) < 1e-12);

    auto bad = p;
    bad.max_position_error = -0.1;
    bool thrown = false;
    try { c.setParams(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);
}

// 功能：轴上力矩限幅：大误差下输出被裁剪到上限。
void testTorqueLimit() {
    std::printf("[6] 力矩限幅\n");
    ImpedanceParamsFor<kN> p;
    p.K.setConstant(100.0);
    p.torque_limit.setConstant(10.0);
    ImpedanceControllerFor<kN> c(p);
    auto in = makeIdentityInput();
    in.target_pose.translation().x() = 1.0;  // 100N
    arm_ctrl::JointVecFor<kN> tau;
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    CHECK(std::abs(tau[0] - 10.0) < 1e-12);
    CHECK(std::abs(tau[1]) < 1e-12);
}

// 功能：零空间姿态项：7 轴下 J·δτ ≈ 0（不干扰笛卡尔任务）。
void testNullSpace() {
    std::printf("[7] 零空间姿态项（N=7）\n");
    using C7 = ImpedanceControllerFor<7>;
    using In7 = ImpedanceInputFor<7>;
    ImpedanceParamsFor<7> p;
    p.K.setZero();
    p.D.setZero();
    ImpedanceControllerFor<7> c0(p);  // 无姿态项基线
    p.posture_stiffness = 5.0;
    p.posture_target << 0.1, -0.1, 0.2, -0.2, 0.1, -0.1, 0.1;
    ImpedanceControllerFor<7> c1(p);

    In7 in;
    in.target_pose = arm_ctrl::Pose::Identity();
    in.current_pose = arm_ctrl::Pose::Identity();
    // 构造满行秩的 6x7 雅可比（对角 + 尾列耦合）
    in.J.setZero();
    for (int i = 0; i < 6; ++i) {
        in.J(i, i) = 0.6 + 0.1 * i;
        in.J(i, 6) = 0.05 * (i + 1);
    }
    arm_ctrl::JointVecFor<7> t0, t1;
    CHECK(c0.update(in, t0) == ImpedanceStatus::Ok);
    CHECK(c1.update(in, t1) == ImpedanceStatus::Ok);
    const arm_ctrl::JointVecFor<7> delta = t1 - t0;
    CHECK(delta.norm() > 1e-6);                       // 姿态项确实生效
    const Eigen::Matrix<double, 6, 1> jd = in.J * delta;
    CHECK(jd.norm() < 5e-3 * delta.norm());           // 近似零空间
}

// 功能：非法输入时返回 InvalidInput 且不写 tau。
void testInvalidInput() {
    std::printf("[8] 非法输入保护\n");
    ImpedanceParamsFor<kN> p;
    p.K.setConstant(100.0);
    ImpedanceControllerFor<kN> c(p);
    auto in = makeIdentityInput();
    in.target_pose.translation().x() = std::numeric_limits<double>::quiet_NaN();
    arm_ctrl::JointVecFor<kN> tau;
    tau.setConstant(7.0);
    CHECK(c.update(in, tau) == ImpedanceStatus::InvalidInput);
    CHECK((tau.array() == 7.0).all());
}

// 功能：验证单轴合成力矩异常时整组输出保持原值，下一拍可正常计算并限幅。
// 输入：无；通过自定义摩擦回调指定末轴力矩 [N·m]，其余轴均为零。
// 输出：无；CHECK 记录返回状态或关节力矩与期望不符的情况。
void testNonFiniteTorque() {
    ImpedanceParamsFor<kN> p;
    p.torque_limit.setConstant(5.0);
    double friction_nm = 0.0;  // 由回调读取的末轴摩擦补偿 [N·m]。
    p.friction_user = &friction_nm;
    // 功能：注入末轴测试力矩；输入为未使用的关节速度及指向力矩值的上下文，输出为各轴摩擦力矩 [N·m]。
    p.friction_model = [](const arm_ctrl::JointVecFor<kN>&, void* user, arm_ctrl::JointVecFor<kN>& out) {
        out.setZero();
        out[kN - 1] = *static_cast<const double*>(user);
    };
    ImpedanceControllerFor<kN> c(p);
    auto in = makeIdentityInput();
    const arm_ctrl::JointVecFor<kN> previous = arm_ctrl::JointVecFor<kN>::LinSpaced(-3.0, 2.0);
    const double inf = std::numeric_limits<double>::infinity();
    for (double invalid : {std::numeric_limits<double>::quiet_NaN(), inf, -inf}) {
        friction_nm = invalid;
        auto tau = previous;
        CHECK(c.update(in, tau) == ImpedanceStatus::InvalidInput);
        CHECK(tau == previous);
    }

    // 两个有限的末轴力矩相加溢出时，也须在限幅前识别。
    friction_nm = std::numeric_limits<double>::max();
    in.gravity_nm[kN - 1] = friction_nm;
    auto tau = previous;
    CHECK(c.update(in, tau) == ImpedanceStatus::InvalidInput);
    CHECK(tau == previous);

    in.gravity_nm.setZero();
    friction_nm = -8.0;
    CHECK(c.update(in, tau) == ImpedanceStatus::Ok);
    CHECK(tau.head<kN - 1>().isZero(0.0));
    CHECK(tau[kN - 1] == -5.0);
}

// 功能：热路径零堆分配（需 -DEIGEN_RUNTIME_NO_MALLOC；含零空间 LDLT 路径）。
void testNoHeap() {
#ifdef EIGEN_RUNTIME_NO_MALLOC
    std::printf("[9] 零堆分配\n");
    ImpedanceParamsFor<7> p;
    p.K.setConstant(100.0);
    p.D.setConstant(20.0);
    p.posture_stiffness = 2.0;
    ImpedanceControllerFor<7> c(p);
    ImpedanceInputFor<7> in;
    in.target_pose = arm_ctrl::Pose::Identity();
    in.current_pose = arm_ctrl::Pose::Identity();
    for (int i = 0; i < 6; ++i) {
        in.J(i, i) = 1.0;
        in.J(i, 6) = 0.1;
    }
    arm_ctrl::JointVecFor<7> tau;
    Eigen::internal::set_is_malloc_allowed(false);
    for (int i = 0; i < 1000; ++i) {
        (void)c.update(in, tau);
    }
    Eigen::internal::set_is_malloc_allowed(true);
#else
    std::printf("[9] 零堆分配（跳过：未定义 EIGEN_RUNTIME_NO_MALLOC）\n");
#endif
}

// 功能：单拍 update 耗时统计（N=7，含零空间项）。
void testPerformance() {
    std::printf("[10] 单拍耗时\n");
    ImpedanceParamsFor<7> p;
    p.K.setConstant(200.0);
    p.D.setConstant(30.0);
    p.posture_stiffness = 2.0;
    ImpedanceControllerFor<7> c(p);
    ImpedanceInputFor<7> in;
    in.target_pose = arm_ctrl::Pose::Identity();
    in.current_pose = arm_ctrl::Pose::Identity();
    for (int i = 0; i < 6; ++i) {
        in.J(i, i) = 0.6 + 0.1 * i;
        in.J(i, 6) = 0.05 * (i + 1);
    }
    arm_ctrl::JointVecFor<7> tau;
    const int n = 200000;
    std::vector<double> us;
    us.reserve(static_cast<std::size_t>(n));
    for (int i = 0; i < 1000; ++i) (void)c.update(in, tau);
    for (int i = 0; i < n; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        (void)c.update(in, tau);
        const auto t1 = std::chrono::steady_clock::now();
        us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    std::sort(us.begin(), us.end());
    auto q = [&](double f) { return us[static_cast<std::size_t>(f * (us.size() - 1))]; };
    double sum = 0.0;
    for (double x : us) sum += x;
    std::printf("    update: mean=%.3f p50=%.3f p99=%.3f p99.9=%.3f max=%.3f us (n=%d)\n",
                sum / us.size(), q(0.5), q(0.99), q(0.999), us.back(), n);
}

}  // namespace

int main() {
    testValidation();
    testZero();
    testStiffness();
    testSpringErrorClamp();
    testDamping();
    testGravityFriction();
    testCustomFriction();
    testStribeck();
    testSmoothFriction();
    testTorqueLimit();
    testNullSpace();
    testInvalidInput();
    testNonFiniteTorque();
    testNoHeap();
    testPerformance();

    if (g_failures == 0) {
        std::printf("impedance controller tests: ALL PASSED\n");
        return 0;
    }
    std::printf("impedance controller tests: %d failure(s)\n", g_failures);
    return 1;
}
