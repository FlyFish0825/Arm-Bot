#pragma once

// 学校双臂机器人的最小 MuJoCo 封装。
// 关节顺序固定为：左臂 joint1..7，右臂 joint1..7，共 14 轴。
// 位置模式：框架内置关节 PD，经电机执行器下发；力矩模式：直接下发 N·m。

#include <mujoco/mujoco.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <memory>
#include <stdexcept>
#include <string>

namespace school {

inline constexpr int kDof = 14;

using Vector = Eigen::Matrix<double, kDof, 1>;
using Matrix = Eigen::Matrix<double, kDof, kDof>;

// 与索引 0..13 一一对应的关节名。
inline constexpr std::array<const char*, kDof> kJointNames{
    "left_arm_joint1",  "left_arm_joint2",  "left_arm_joint3",  "left_arm_joint4",
    "left_arm_joint5",  "left_arm_joint6",  "left_arm_joint7",  "right_arm_joint1",
    "right_arm_joint2", "right_arm_joint3", "right_arm_joint4", "right_arm_joint5",
    "right_arm_joint6", "right_arm_joint7"};

inline constexpr std::array<const char*, kDof> kMotorNames{
    "motor_left_arm_joint1",  "motor_left_arm_joint2",  "motor_left_arm_joint3",
    "motor_left_arm_joint4",  "motor_left_arm_joint5",  "motor_left_arm_joint6",
    "motor_left_arm_joint7",  "motor_right_arm_joint1", "motor_right_arm_joint2",
    "motor_right_arm_joint3", "motor_right_arm_joint4", "motor_right_arm_joint5",
    "motor_right_arm_joint6", "motor_right_arm_joint7"};

struct State {
    std::array<double, kDof> q{};    // [rad]
    std::array<double, kDof> dq{};   // [rad/s]
    std::array<double, kDof> ddq{};  // [rad/s^2]
    double time = 0.0;               // [s]
};

class SchoolArm {
public:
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
        // URDF 转换器合并了固定关节，末端参考取第 7 臂连杆。
        left_end_body_ = mj_name2id(model_.get(), mjOBJ_BODY, "left_arm_link7");
        right_end_body_ = mj_name2id(model_.get(), mjOBJ_BODY, "right_arm_link7");
        if (left_end_body_ < 0 || right_end_body_ < 0) {
            throw std::runtime_error("missing end link body (left_arm_link7 / right_arm_link7)");
        }
        reset();
    }

    SchoolArm(const SchoolArm&) = delete;
    SchoolArm& operator=(const SchoolArm&) = delete;

    // 回到 home（零位）并清零速度。
    void reset() {
        mj_resetData(model_.get(), data_.get());
        for (int i = 0; i < kDof; ++i) {
            data_->qpos[qpos_adr_[i]] = home_[i];
        }
        mj_forward(model_.get(), data_.get());
    }

    // 推进一个仿真步（dt = model->opt.timestep）。
    void step() {
        mj_step(model_.get(), data_.get());
        mj_forward(model_.get(), data_.get());
    }

    // ---- 状态读取 ----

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

    Vector q() const {
        Vector result;
        for (int i = 0; i < kDof; ++i) {
            result[i] = data_->qpos[qpos_adr_[i]];
        }
        return result;
    }

    Vector dq() const {
        Vector result;
        for (int i = 0; i < kDof; ++i) {
            result[i] = data_->qvel[dof_adr_[i]];
        }
        return result;
    }

    // 广义偏置力 C(q,dq) + G(q) [N·m]，来自 mj_forward 之后的 qfrc_bias。
    Vector bias() const {
        Vector result;
        for (int i = 0; i < kDof; ++i) {
            result[i] = data_->qfrc_bias[dof_adr_[i]];
        }
        return result;
    }

    // 质量矩阵 [kg·m^2]。
    Matrix massMatrix() const {
        Matrix result;
        mj_fullM(model_.get(), data_.get(), result.data());
        return result;
    }

    Eigen::Isometry3d leftToolPose() const { return bodyPose(left_end_body_); }
    Eigen::Isometry3d rightToolPose() const { return bodyPose(right_end_body_); }

    // 上一次下发的力矩（位置模式为 PD 输出）[N·m]。
    const Vector& lastTorque() const { return last_torque_; }

    // ---- 指令下发 ----

    // 位置模式：偏置力(重力/科氏)补偿 + 关节 PD + 力矩限幅，然后推进一步。
    void stepPosition(const Vector& q_ref) {
        const Vector q_now = q();
        const Vector dq_now = dq();
        Vector tau = bias() + kp_ * (q_ref - q_now) - kd_ * dq_now;
        for (int i = 0; i < kDof; ++i) {
            tau[i] = std::clamp(tau[i], -torque_limit_[i], torque_limit_[i]);
        }
        stepTorque(tau);
    }

    // 力矩模式：直接经电机执行器下发并推进一步。
    void stepTorque(const Vector& tau) {
        std::fill(data_->ctrl, data_->ctrl + model_->nu, 0.0);
        for (int i = 0; i < kDof; ++i) {
            data_->ctrl[actuator_[i]] = tau[i];
        }
        last_torque_ = tau;
        step();
    }

    // ---- 参数与底层访问 ----

    double dt() const { return model_->opt.timestep; }
    double time() const { return data_->time; }
    const Vector& home() const { return home_; }
    const Vector& torqueLimit() const { return torque_limit_; }
    void setPositionGains(double kp, double kd) {
        kp_ = kp;
        kd_ = kd;
    }

    mjModel* model() { return model_.get(); }
    const mjModel* model() const { return model_.get(); }
    mjData* data() { return data_.get(); }
    const mjData* data() const { return data_.get(); }

private:
    Eigen::Isometry3d bodyPose(int body) const {
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
        const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> rotation(
            data_->xmat + 9 * body);
        pose.linear() = rotation;
        const auto* position = data_->xpos + 3 * body;
        pose.translation() << position[0], position[1], position[2];
        return pose;
    }

    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
    std::array<int, kDof> joint_{};
    std::array<int, kDof> actuator_{};
    std::array<int, kDof> qpos_adr_{};
    std::array<int, kDof> dof_adr_{};
    int left_end_body_ = -1;
    int right_end_body_ = -1;
    Vector home_ = Vector::Zero();
    Vector torque_limit_ = Vector::Constant(5.0);
    Vector last_torque_ = Vector::Zero();
    double kp_ = 150.0;  // 位置模式 PD 增益，可在 main 里用 setPositionGains 调
    double kd_ = 15.0;
};

}  // namespace school