// L2 实时控制层的最小单臂位置参考生成器。
// 职责：把上层目标位置转换为受速度、加速度约束的逐拍位置参考，并输出关节位置指令；
//       不负责逆解、轨迹规划（时间最优）、碰撞检测与安全策略。
// 实时性：control() 在 L1 实时线程内调用，不分配堆内存、不加锁、不阻塞。
// 依赖：仅标准库与 L1 的关节数据类型、无锁三缓冲（arm_hal）。
// 说明：本实现是分段二次位置轨迹（梯形速度包络），不是 Ruckig 的时间最优解；
//       如需 jerk 约束或时间最优，可在 PC 侧生成轨迹后流式下发，或后续替换本文件内部实现。
#pragma once

#include "hal/hal_types.hpp"
#include "hal/triple_buffer.hpp"

#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace arm_control {

// 单臂位置参考生成器：JointCount 个关节各自独立限速、限加速度，目标由外部线程更新。
// 线程约定：setTarget() 只允许单一外部线程调用；control() 只由 L1 实时线程调用；
//           jointFinished()/allFinished() 可在任意线程读取（原子标志）。
template <size_t JointCount>
class ArmController {
    static_assert(JointCount > 0, "JointCount must be positive");

public:
    // 控制器配置（构造时校验并固定，运行期不再修改）。
    struct Config {
        double period_s = 0.002;                       // 控制周期 [s]，须与 L1 一致且 > 0。
        std::array<double, JointCount> max_velocity{}; // 各关节参考最大速度 [rad/s]，须 > 0。
        std::array<double, JointCount> max_acceleration{};  // 各关节参考最大加速度 [rad/s²]，须 > 0。
        double resync_error_rad = 0.10;   // 实测与参考偏差超过该值时重对齐参考 [rad]。
        double position_epsilon_rad = 1.0e-4;      // 到达判定位置阈值 [rad]。
        double velocity_epsilon_rad_s = 1.0e-3;    // 到达判定速度阈值 [rad/s]。
    };

    // 功能：构造单臂控制器并校验配置。
    // 输入：config - 控制周期、各关节速度/加速度上限与到达阈值。
    // 输出：未跟踪目标的控制器；任何参数非法（非有限、<=0、上限非正）时抛出
    //       std::invalid_argument（构造发生在实时启动前，允许异常）。
    explicit ArmController(const Config& config) : config_(config) {
        if (!std::isfinite(config_.period_s) || config_.period_s <= 0.0) {
            throw std::invalid_argument("ArmController: period_s must be positive and finite");
        }
        if (!std::isfinite(config_.resync_error_rad) || config_.resync_error_rad < 0.0 ||
            !std::isfinite(config_.position_epsilon_rad) || config_.position_epsilon_rad < 0.0 ||
            !std::isfinite(config_.velocity_epsilon_rad_s) ||
            config_.velocity_epsilon_rad_s < 0.0) {
            throw std::invalid_argument("ArmController: thresholds must be finite and non-negative");
        }
        for (size_t i = 0; i < JointCount; ++i) {
            if (!std::isfinite(config_.max_velocity[i]) || config_.max_velocity[i] <= 0.0 ||
                !std::isfinite(config_.max_acceleration[i]) ||
                config_.max_acceleration[i] <= 0.0) {
                throw std::invalid_argument(
                    "ArmController: max_velocity/max_acceleration must be positive and finite");
            }
            finished_[i].store(false, std::memory_order_relaxed);
        }
    }

    // 功能：更新整臂目标位置（最新值优先，允许运行中随时调用）。
    // 输入：target - 各关节目标位置 [rad]。
    // 输出：写入成功返回 true；存在非有限数值时拒绝并返回 false（保持原目标）。
    // 说明：只允许单一外部线程调用；写入为无锁三缓冲，实时线程下一拍生效。
    bool setTarget(const std::array<double, JointCount>& target) {
        for (size_t i = 0; i < JointCount; ++i) {
            if (!std::isfinite(target[i])) {
                return false;
            }
        }
        TargetSnapshot& snapshot = targets_.write();
        snapshot.q = target;
        snapshot.valid = true;
        targets_.publish();
        return true;
    }

    // 功能：执行一拍控制：更新参考位置并填写本臂关节位置指令。
    // 输入：states - 本臂 JointCount 个关节的最新状态（来自 L1，已含时间戳与漏帧计数）；
    //       commands - 输出数组，长度至少 JointCount。
    // 输出：无；commands[i] 写入 mode=Position、position=参考位置，
    //       valid = 本关节本拍有新鲜反馈且参考已初始化。
    // 实时性：不得分配堆内存、不得阻塞。
    void control(const arm_hal::JointState* states, arm_hal::JointCommand* commands) {
        TargetSnapshot targets;
        targets_.read(targets);  // 无锁读取最新目标；无目标时保持当前位置。
        for (size_t i = 0; i < JointCount; ++i) {
            const arm_hal::JointState& state = states[i];
            arm_hal::JointCommand& command = commands[i];
            const bool fresh = state.valid && state.missed_cycles == 0;
            command.mode = arm_hal::ControlMode::Position;
            command.velocity = 0.0;
            command.torque = 0.0;
            command.valid = false;

            // 首拍用实测位置初始化参考，避免上电时从零位跳向目标。
            if (!initialized_[i]) {
                if (!fresh) {
                    finished_[i].store(false, std::memory_order_relaxed);
                    continue;
                }
                reference_q_[i] = state.position;
                reference_v_[i] = 0.0;
                initialized_[i] = true;
            } else if (fresh && std::abs(state.position - reference_q_[i]) > config_.resync_error_rad) {
                // 反馈中断或外部拖动后参考已明显偏离实测：重对齐，避免突然加速追赶。
                reference_q_[i] = state.position;
                reference_v_[i] = 0.0;
            }

            if (fresh && targets.valid) {
                stepJoint(i, targets.q[i]);
            } else {
                // 无新反馈或无目标时冻结参考；本拍指令无效，由 L1 发只读查询。
                finished_[i].store(false, std::memory_order_relaxed);
            }
            command.position = reference_q_[i];
            command.valid = fresh;
        }
    }

    // 功能：查询指定关节是否已到达目标并停止（参考速度为零）。
    // 输入：index - 关节序号。输出：已到达返回 true；越界返回 false。
    bool jointFinished(size_t index) const {
        return index < JointCount && finished_[index].load(std::memory_order_relaxed);
    }

    // 功能：查询全部关节是否都已到达目标。
    // 输入：无。输出：全部到达返回 true。
    bool allFinished() const {
        for (size_t i = 0; i < JointCount; ++i) {
            if (!finished_[i].load(std::memory_order_relaxed)) {
                return false;
            }
        }
        return true;
    }

private:
    // 目标快照：单写者（外部线程）发布，实时线程按拍读取最新值。
    struct TargetSnapshot {
        std::array<double, JointCount> q{};  // 各关节目标位置 [rad]。
        bool valid = false;                  // 是否已收到过目标。
    };

    // 功能：推进单个关节的参考位置一拍。
    // 输入：index - 关节序号；target - 目标位置 [rad]。
    // 输出：无；更新 reference_q_/reference_v_ 与 finished_ 标志。
    // 算法：朝目标方向的允许速度不超过 max_velocity，且不超过按 max_acceleration
    //       从当前速度制动到目标所需的包络 sqrt(2·a·|误差|)；速度每拍变化不超过 a·dt。
    void stepJoint(size_t index, double target) {
        const double dt = config_.period_s;
        const double q = reference_q_[index];
        const double v = reference_v_[index];
        const double error = target - q;
        const double abs_error = std::abs(error);
        const double a = config_.max_acceleration[index];
        const double v_max = config_.max_velocity[index];

        // 已进入到达阈值：直接贴住目标并清零速度。
        if (abs_error <= config_.position_epsilon_rad &&
            std::abs(v) <= config_.velocity_epsilon_rad_s) {
            reference_q_[index] = target;
            reference_v_[index] = 0.0;
            finished_[index].store(true, std::memory_order_relaxed);
            return;
        }
        finished_[index].store(false, std::memory_order_relaxed);

        // 制动距离包络：从当前误差出发能停住的最大速度。
        double v_allow = std::sqrt(2.0 * a * abs_error);
        if (v_allow > v_max) {
            v_allow = v_max;
        }
        const double direction = error >= 0.0 ? 1.0 : -1.0;
        const double desired_v = direction * v_allow;

        // 速度每拍最多变化 a·dt，兼顾反向制动与正向加速。
        double dv = desired_v - v;
        const double dv_max = a * dt;
        if (dv > dv_max) {
            dv = dv_max;
        } else if (dv < -dv_max) {
            dv = -dv_max;
        }
        double next_v = v + dv;
        if (next_v > v_max) {
            next_v = v_max;
        } else if (next_v < -v_max) {
            next_v = -v_max;
        }

        const double next_q = q + next_v * dt;
        // 不得越过目标：跨过即吸附到目标并清零速度（离散化残差通常小于几微弧度）。
        if ((direction > 0.0 && next_q >= target) || (direction < 0.0 && next_q <= target)) {
            reference_q_[index] = target;
            reference_v_[index] = 0.0;
            finished_[index].store(true, std::memory_order_relaxed);
            return;
        }
        reference_q_[index] = next_q;
        reference_v_[index] = next_v;
    }

    Config config_;                                      // 构造时固定的配置。
    std::array<double, JointCount> reference_q_{};       // 各关节参考位置 [rad]。
    std::array<double, JointCount> reference_v_{};       // 各关节参考速度 [rad/s]。
    std::array<bool, JointCount> initialized_{};         // 各关节参考是否已初始化。
    std::array<std::atomic<bool>, JointCount> finished_{};  // 各关节是否已到达目标。
    arm_hal::TripleBuffer<TargetSnapshot> targets_;      // 外部目标快照（无锁三缓冲）。
};

}  // namespace arm_control
