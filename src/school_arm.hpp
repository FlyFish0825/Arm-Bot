#pragma once

// 学校双臂机器人的最小 MuJoCo 仿真封装。
// 关节顺序固定为：左臂 joint1..7，右臂 joint1..7，共 14 轴。
// 位置模式：框架内置偏置力补偿 + 关节 PD + 限幅后经电机执行器下发；力矩模式：直接下发 N·m。

#include <mujoco/mujoco.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <memory>
#include <stdexcept>
#include <string>

namespace school {

// 双臂总自由度（左臂 7 轴 + 右臂 7 轴）。
inline constexpr int kDof = 14;

// 14 轴关节空间列向量与方阵类型别名。
using Vector = Eigen::Matrix<double, kDof, 1>;
using Matrix = Eigen::Matrix<double, kDof, kDof>;

// 与索引 0..13 一一对应的 MuJoCo 关节名。
inline constexpr std::array<const char*, kDof> kJointNames{
    "left_arm_joint1",  "left_arm_joint2",  "left_arm_joint3",  "left_arm_joint4",
    "left_arm_joint5",  "left_arm_joint6",  "left_arm_joint7",  "right_arm_joint1",
    "right_arm_joint2", "right_arm_joint3", "right_arm_joint4", "right_arm_joint5",
    "right_arm_joint6", "right_arm_joint7"};

// 与索引 0..13 一一对应的 MuJoCo 电机执行器名。
inline constexpr std::array<const char*, kDof> kMotorNames{
    "motor_left_arm_joint1",  "motor_left_arm_joint2",  "motor_left_arm_joint3",
    "motor_left_arm_joint4",  "motor_left_arm_joint5",  "motor_left_arm_joint6",
    "motor_left_arm_joint7",  "motor_right_arm_joint1", "motor_right_arm_joint2",
    "motor_right_arm_joint3", "motor_right_arm_joint4", "motor_right_arm_joint5",
    "motor_right_arm_joint6", "motor_right_arm_joint7"};

// 双臂关节运动学瞬时状态快照。
struct State {
    std::array<double, kDof> q{};    // 各关节当前位置 [rad]。
    std::array<double, kDof> dq{};   // 各关节当前角速度 [rad/s]。
    std::array<double, kDof> ddq{};  // 各关节当前角加速度 [rad/s^2]。
    double time = 0.0;               // 当前仿真时间戳 [s]。
};

// 学校双臂 MuJoCo 模型与仿真状态管理类（不可拷贝，独占 mjModel 与 mjData 生命周期）。
class SchoolArm {
public:
    // 功能：从指定 MuJoCo 场景 XML 加载模型并初始化关节、执行器、末端索引与仿真数据。
    // 输入：
    //   scene_xml - MuJoCo 场景文件路径（包含双臂关节与执行器定义）。
    // 输出：构造完成且已复位到 home 姿态的 SchoolArm 对象；文件加载或节点查找失败时抛出 std::runtime_error。
    explicit SchoolArm(const char* scene_xml) {
        char error[1024] = {0};
        model_.reset(mj_loadXML(scene_xml, nullptr, error, sizeof(error)));
        if (!model_) {
            throw std::runtime_error(error);
        }
        data_.reset(mj_makeData(model_.get()));
        if (!data_) {
            throw std::runtime_error("mj_makeData failed");
        }

        // 缓存 14 轴的关节 ID、执行器 ID、状态数组偏移地址以及执行器力矩上限。
        for (int i = 0; i < kDof; ++i) {
            joint_[i] = mj_name2id(model_.get(), mjOBJ_JOINT, kJointNames[i]);
            actuator_[i] = mj_name2id(model_.get(), mjOBJ_ACTUATOR, kMotorNames[i]);
            if (joint_[i] < 0 || actuator_[i] < 0) {
                throw std::runtime_error(std::string("missing joint or actuator: ") + kJointNames[i]);
            }
            qpos_adr_[i] = model_->jnt_qposadr[joint_[i]];
            dof_adr_[i] = model_->jnt_dofadr[joint_[i]];
            torque_limit_[i] = model_->actuator_ctrlrange[2 * actuator_[i] + 1];
        }
        // 整机模型保留工具坐标系；合并固定关节的学校模型以第七连杆为末端。
        left_end_body_ = mj_name2id(model_.get(), mjOBJ_BODY, "left_eef");
        right_end_body_ = mj_name2id(model_.get(), mjOBJ_BODY, "right_eef");
        if (left_end_body_ < 0 || right_end_body_ < 0) {
            left_end_body_ = mj_name2id(model_.get(), mjOBJ_BODY, "left_arm_link7");
            right_end_body_ = mj_name2id(model_.get(), mjOBJ_BODY, "right_arm_link7");
        }
        if (left_end_body_ < 0 || right_end_body_ < 0) {
            throw std::runtime_error("missing end link body (left_arm_link7 / right_arm_link7)");
        }
        // 由场景提供可保持的起姿 [rad]；无该关键帧时沿用默认零位。
        const int home_id = mj_name2id(model_.get(), mjOBJ_KEY, "arm_home");
        if (home_id >= 0) {
            for (int i = 0; i < kDof; ++i) {
                home_[i] = model_->key_qpos[home_id * model_->nq + qpos_adr_[i]];
            }
        }
        reset();
    }

    SchoolArm(const SchoolArm&) = delete;
    SchoolArm& operator=(const SchoolArm&) = delete;

    // 功能：将仿真状态重置到场景起姿，清零速度并刷新运动学/动力学缓存。
    // 输入：无。
    // 输出：无。
    void reset() {
        mj_resetData(model_.get(), data_.get());
        last_torque_.setZero();  // 复位后的首帧反馈不能带入上次试验的驱动力矩。
        for (int i = 0; i < kDof; ++i) {
            data_->qpos[qpos_adr_[i]] = home_[i];
        }
        mj_forward(model_.get(), data_.get());
    }

    // 功能：推进一个固定仿真步长（dt = model->opt.timestep）并同步前向动力学缓存。
    // 输入：无（使用当前 data_->ctrl 控制输入）。
    // 输出：无。
    void step() {
        mj_step(model_.get(), data_.get());
        mj_forward(model_.get(), data_.get());
    }

    // ---- 状态读取 ----

    // 功能：读取当前仿真时间及 14 轴位置、速度、加速度完整快照。
    // 输入：无。
    // 输出：包含 time、q、dq、ddq 的 State 结构体。
    State state() const {
        State result;
        result.time = data_->time;
        for (int i = 0; i < kDof; ++i) {
            result.q[i] = data_->qpos[qpos_adr_[i]];
            result.dq[i] = data_->qvel[dof_adr_[i]];
            result.ddq[i] = data_->qacc[dof_adr_[i]];
        }
        return result;
    }

    // 功能：读取当前 14 轴关节位置向量。
    // 输入：无。
    // 输出：14 维关节角向量 [rad]。
    Vector q() const {
        Vector result;
        for (int i = 0; i < kDof; ++i) {
            result[i] = data_->qpos[qpos_adr_[i]];
        }
        return result;
    }

    // 功能：读取当前 14 轴关节速度向量。
    // 输入：无。
    // 输出：14 维关节角速度向量 [rad/s]。
    Vector dq() const {
        Vector result;
        for (int i = 0; i < kDof; ++i) {
            result[i] = data_->qvel[dof_adr_[i]];
        }
        return result;
    }

    // 功能：读取当前广义偏置力项 C(q, dq) + G(q)，来自 mj_forward 之后的 qfrc_bias。
    // 输入：无。
    // 输出：14 维关节偏置力矩向量 [N·m]，可用于重力与科氏力补偿。
    Vector bias() const {
        Vector result;
        for (int i = 0; i < kDof; ++i) {
            result[i] = data_->qfrc_bias[dof_adr_[i]];
        }
        return result;
    }

    // 功能：计算当前构型下的 14x14 关节空间质量（惯性）矩阵。
    // 输入：无。
    // 输出：14x14 对称正定质量矩阵 [kg·m^2]。
    Matrix massMatrix() const {
        Matrix result;
        mj_fullM(model_.get(), data_.get(), result.data());
        return result;
    }

    // 功能：读取左臂工具系在 MuJoCo 世界系的位姿，缺少工具系时取第七连杆。
    // 输入：无。
    // 输出：Eigen::Isometry3d 刚体位姿（平移单位 [m]）。
    Eigen::Isometry3d leftToolPose() const { return bodyPose(left_end_body_); }

    // 功能：读取右臂工具系在 MuJoCo 世界系的位姿，缺少工具系时取第七连杆。
    // 输入：无。
    // 输出：Eigen::Isometry3d 刚体位姿（平移单位 [m]）。
    Eigen::Isometry3d rightToolPose() const { return bodyPose(right_end_body_); }

    // 功能：读取最近一次实际下发给执行器的关节力矩指令。
    // 输入：无。
    // 输出：14 维力矩向量常引用 [N·m]（位置模式下为 PD+补偿输出）。
    const Vector& lastTorque() const { return last_torque_; }

    // ---- 指令下发 ----

    // 功能：位置模式控制步进；计算偏置力补偿 + 关节 PD 力矩，按执行器范围限幅后推进一步。
    // 输入：
    //   q_ref - 目标 14 轴关节位置向量 [rad]。
    // 输出：无（内部调用 stepTorque 完成指令下发与仿真步进）。
    void stepPosition(const Vector& q_ref) {
        const Vector q_now = q();
        const Vector dq_now = dq();
        Vector tau = bias() + kp_ * (q_ref - q_now) - kd_ * dq_now;
        for (int i = 0; i < kDof; ++i) {
            tau[i] = std::clamp(tau[i], -torque_limit_[i], torque_limit_[i]);
        }
        stepTorque(tau);
    }

    // 功能：力矩模式控制步进；将 14 轴目标力矩写入电机执行器并推进一步仿真。
    // 输入：
    //   tau - 14 轴关节力矩指令 [N·m]（超出执行器范围时由调用方提前限幅或在底层受控）。
    // 输出：无（更新 last_torque_ 并调用 step()）。
    void stepTorque(const Vector& tau) {
        std::fill(data_->ctrl, data_->ctrl + model_->nu, 0.0);
        for (int i = 0; i < kDof; ++i) {
            data_->ctrl[actuator_[i]] = tau[i];
        }
        last_torque_ = tau;
        step();
    }

    // ---- 参数与底层访问 ----

    // 功能：获取当前 MuJoCo 仿真步长 dt [s]。
    double dt() const { return model_->opt.timestep; }
    // 功能：获取当前仿真累计时间 [s]。
    double time() const { return data_->time; }
    // 功能：获取双臂默认起姿关节角向量 [rad]。
    const Vector& home() const { return home_; }
    // 功能：获取各轴执行器的最大力矩幅值向量 [N·m]。
    const Vector& torqueLimit() const { return torque_limit_; }
    // 功能：设置位置模式下内置关节 PD 控制器的比例与微分增益。
    // 输入：
    //   kp - 位置比例增益 [N·m/rad]；
    //   kd - 速度阻尼增益 [N·m·s/rad]。
    // 输出：无。
    void setPositionGains(double kp, double kd) {
        kp_ = kp;
        kd_ = kd;
    }

    // 功能：获取底层 MuJoCo 模型指针（用于渲染或底层查询）。
    mjModel* model() { return model_.get(); }
    const mjModel* model() const { return model_.get(); }
    // 功能：获取底层 MuJoCo 运行数据指针（用于渲染或底层查询）。
    mjData* data() { return data_.get(); }
    const mjData* data() const { return data_.get(); }

private:
    // 功能：将 MuJoCo 内部连杆的旋转矩阵（xmat）和世界坐标（xpos）封装为 Eigen::Isometry3d。
    // 输入：
    //   body - MuJoCo 连杆对象索引（mjOBJ_BODY）。
    // 输出：对应连杆相对世界坐标系的刚体位姿 [m]。
    Eigen::Isometry3d bodyPose(int body) const {
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
        const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> rotation(
            data_->xmat + 9 * body);
        pose.linear() = rotation;
        const auto* position = data_->xpos + 3 * body;
        pose.translation() << position[0], position[1], position[2];
        return pose;
    }

    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};  // MuJoCo 静态模型句柄。
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};      // MuJoCo 动态状态数据句柄。
    std::array<int, kDof> joint_{};          // 14 个关节在 MuJoCo 中的 ID。
    std::array<int, kDof> actuator_{};       // 14 个电机执行器在 MuJoCo 中的 ID。
    std::array<int, kDof> qpos_adr_{};       // 各关节在 data_->qpos 中的起始下标。
    std::array<int, kDof> dof_adr_{};        // 各关节在 data_->qvel / qfrc_bias 中的起始下标。
    int left_end_body_ = -1;                 // 左臂末端连杆（left_arm_link7）的 body ID。
    int right_end_body_ = -1;                // 右臂末端连杆（right_arm_link7）的 body ID。
    Vector home_ = Vector::Zero();           // 复位关节角 [rad]，无场景起姿时为全零。
    Vector torque_limit_ = Vector::Constant(5.0);  // 各轴力矩上限缓存 [N·m]，构造时从执行器 ctrlrange 读取。
    Vector last_torque_ = Vector::Zero();    // 最近一次下发的力矩向量 [N·m]。
    double kp_ = 150.0;                      // 位置模式内置 PD 比例增益 [N·m/rad]，可用 setPositionGains 调整。
    double kd_ = 15.0;                       // 位置模式内置 PD 微分增益 [N·m·s/rad]。
};

}  // namespace school
