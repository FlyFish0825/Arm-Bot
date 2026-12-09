// 低速关节外力矩观测：模型力矩减去电流折算的驱动力矩，经过低通、零偏补偿和速度相关软死区。
// 关节正方向与模型一致。估计值包含未建模动力学；学习只在上层确认无外载时进行。
#pragma once
#include "arm_ctrl/ctrl_types.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace arm_ctrl {
// N 轴观测器配置，电流符号、减速比与力矩系数由调用方统一到关节侧。
template<int N>
struct TorqueObserverParamsFor {
    JointVecFor<N> nm_per_amp = JointVecFor<N>::Ones(); // 含方向的关节侧力矩系数 [N·m/A]，各轴非零。
    JointVecFor<N> static_zone = JointVecFor<N>::Zero(); // 静止时残差死区 [N·m]，不小于运动死区。
    JointVecFor<N> moving_zone = JointVecFor<N>::Zero(); // 运动时最小死区 [N·m]，非负。
    double speed_scale = 0.1;        // 死区随 |dq| 衰减的特征速度 [rad/s]，正值。
    double filter_time = 0.02;       // 残差低通时间常数 [s]，零表示直通。
    double bias_time = 0.0;          // 零偏学习时间常数 [s]；零关闭学习。
    double stationary_speed = 0.01;  // 允许学习的最大各轴速度幅值 [rad/s]，非负。
};

// 每臂独立的定长观测器；滤波和零偏状态由调用线程独占。
template<int N>
class ExternalTorqueObserverFor {
public:
    // 功能：配置固定周期 [s]、传感器标定及滤波参数；非法时抛出 invalid_argument。
    ExternalTorqueObserverFor(double dt, const TorqueObserverParamsFor<N>& p) : params_(p) {
        if (!std::isfinite(dt) || dt <= 0 || !p.nm_per_amp.allFinite() || (p.nm_per_amp.array() == 0).any() ||
            !p.static_zone.allFinite() || !p.moving_zone.allFinite() || (p.moving_zone.array() < 0).any() ||
            (p.static_zone.array() < p.moving_zone.array()).any() || !std::isfinite(p.speed_scale) || p.speed_scale <= 0 ||
            !std::isfinite(p.filter_time) || p.filter_time < 0 || !std::isfinite(p.bias_time) || p.bias_time < 0 ||
            !std::isfinite(p.stationary_speed) || p.stationary_speed < 0) throw std::invalid_argument("Invalid torque observer");
        alpha_ = p.filter_time == 0 ? 1.0 : -std::expm1(-dt / p.filter_time);
        bias_alpha_ = p.bias_time == 0 ? 0.0 : -std::expm1(-dt / p.bias_time);
    }
    // 功能：载入关节侧零偏 [N·m] 并将滤波值初始化到该零偏；输入非法返回 false 并保留状态。
    bool reset(const JointVecFor<N>& bias = JointVecFor<N>::Zero()) {
        if (!bias.allFinite()) return false;
        filtered_ = bias_ = bias;
        return true;
    }
    // 功能：估计与关节正向同号的外力矩。model_nm 为同步的无外载模型力矩（如重力＋摩擦），
    // current_a 为带符号的力矩电流 [A]，dq 为关节速度 [rad/s]；unloaded 仅在确定空载时为 true。
    // 输出：estimate 为去偏并过软死区后的力矩 [N·m]；非有限输入或中间值整拍回滚。
    bool update(const JointVecFor<N>& model_nm, const JointVecFor<N>& current_a, const JointVecFor<N>& dq,
                JointVecFor<N>& estimate, bool unloaded = false) {
        if (!model_nm.allFinite() || !current_a.allFinite() || !dq.allFinite()) return false;
        const JointVecFor<N> raw = model_nm - params_.nm_per_amp.cwiseProduct(current_a);
        if (!raw.allFinite()) return false;
        const JointVecFor<N> filtered = (1.0 - alpha_) * filtered_ + alpha_ * raw;
        JointVecFor<N> bias = bias_;
        if (unloaded && bias_alpha_ > 0 && dq.cwiseAbs().maxCoeff() <= params_.stationary_speed) {
            bias = (1.0 - bias_alpha_) * bias_ + bias_alpha_ * filtered;
        }
        JointVecFor<N> result = filtered - bias;
        if (!result.allFinite() || !bias.allFinite() || !filtered.allFinite()) return false;
        for (int j = 0; j < N; ++j) {
            const double zone = params_.moving_zone[j] + (params_.static_zone[j] - params_.moving_zone[j]) *
                                std::exp(-std::abs(dq[j]) / params_.speed_scale);
            result[j] = std::copysign(std::max(0.0, std::abs(result[j]) - zone), result[j]);
        }
        filtered_ = filtered;
        bias_ = bias;
        estimate = result;
        return true;
    }
    // 功能：读取当前学习或载入的零偏；无输入，返回各关节力矩偏置 [N·m] 的只读引用。
    const JointVecFor<N>& bias() const { return bias_; }
private:
    TorqueObserverParamsFor<N> params_;  // 按关节顺序保存的标定、死区与静止门限。
    double alpha_, bias_alpha_;           // 两个滤波器的单拍更新权重 [0,1]。
    JointVecFor<N> filtered_ = JointVecFor<N>::Zero(); // 原始残差低通值 [N·m]。
    JointVecFor<N> bias_ = JointVecFor<N>::Zero();     // 当前零偏 [N·m]。
};
}  // namespace arm_ctrl
