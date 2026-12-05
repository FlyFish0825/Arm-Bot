// 关节空间位置插补后端实现（基于 Ruckig）：
// 负责参数合法性校验、状态重置、目标下发、单步更新及整段位置极值防越界复核。
#include "arm_ctrl/control/position_controller.hpp"

#include <ruckig/ruckig.hpp>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace arm_ctrl::detail {
namespace {

// 功能：将 Eigen 列向量内容零分配拷贝到已定尺寸的 std::vector<double> 中。
// 输入：values - 目标 std::vector（长度须等于 vector.size()）；vector - 源 Eigen 向量视图。
// 输出：无（就地覆写 values 内容）。
void copyToArray(std::vector<double>& values, Eigen::Ref<const Eigen::VectorXd> vector) {
    Eigen::Map<Eigen::VectorXd> mapped(values.data(), vector.size());
    mapped = vector;
}

}  // namespace

// PositionBackend 私有实现结构体：持有 Ruckig 实例及全部定尺寸输入/输出与极值校验缓冲。
struct PositionBackend::Impl {
    ruckig::Ruckig<ruckig::DynamicDOFs> otg;                  // Ruckig 在线轨迹生成器实例。
    ruckig::InputParameter<ruckig::DynamicDOFs> input;        // Ruckig 输入参数（含当前/目标状态与运动限制）。
    ruckig::OutputParameter<ruckig::DynamicDOFs> output;      // Ruckig 输出参数（含下一步状态与整段轨迹）。
    std::vector<ruckig::Bound> extrema;                       // 预分配的各轴轨迹极值缓冲（用于位置不越界复核）。
    Eigen::VectorXd position_min;                             // 各轴允许位置下限 [rad]。
    Eigen::VectorXd position_max;                             // 各轴允许位置上限 [rad]。
    bool ready = false;                                       // 初始化就绪标志（仅当 reset 成功后置 true）。

    // 功能：校验控制周期及各轴约束，完成 Ruckig 实例与缓冲区的构造初始化。
    Impl(double dt, Eigen::Ref<const Eigen::VectorXd> q_min, Eigen::Ref<const Eigen::VectorXd> q_max,
         Eigen::Ref<const Eigen::VectorXd> max_velocity, Eigen::Ref<const Eigen::VectorXd> max_acceleration,
         Eigen::Ref<const Eigen::VectorXd> max_jerk)
        : otg(q_min.size(), dt), input(q_min.size()), output(q_min.size()), extrema(q_min.size()),
          position_min(q_min), position_max(q_max) {
        if (!std::isfinite(dt) || dt <= 0.0 ||
            !q_min.allFinite() || !q_max.allFinite() ||
            !max_velocity.allFinite() || !max_acceleration.allFinite() || !max_jerk.allFinite() ||
            (q_min.array() >= q_max.array()).any() ||
            (max_velocity.array() <= 0.0).any() ||
            (max_acceleration.array() <= 0.0).any() ||
            (max_jerk.array() <= 0.0).any()) {
            throw std::invalid_argument("Invalid position-controller period or joint limits");
        }
        copyToArray(input.max_velocity, max_velocity);
        copyToArray(input.max_acceleration, max_acceleration);
        copyToArray(input.max_jerk, max_jerk);
    }

    // 功能：校验关节位置向量 q 是否全部落在 [position_min, position_max] 合法区间内。
    // 输入：q - 待检关节位置向量 [rad]。
    // 输出：全部在闭区间内且有限返回 true，否则返回 false。
    bool positionAllowed(Eigen::Ref<const Eigen::VectorXd> q) const {
        return (q.array() >= position_min.array()).all() &&
               (q.array() <= position_max.array()).all();
    }

    // 功能：检查最新规划出的整段 Ruckig 轨迹是否存在超出位置限位的过冲（极值复核）。
    // 输入：无（直接读取 output.trajectory）。
    // 输出：全段轨迹极值均在 [position_min - 1e-9, position_max + 1e-9] 内返回 true，否则返回 false。
    bool trajectoryAllowed() {
        // 开源版 Ruckig 不直接约束位置上下限，因此由封装在每次新规划后检查整段位置极值。
        constexpr double tolerance = 1e-9;
        output.trajectory.get_position_extrema(extrema);
        for (Eigen::Index i = 0; i < position_min.size(); ++i) {
            if (extrema[i].min < position_min[i] - tolerance ||
                extrema[i].max > position_max[i] + tolerance) {
                return false;
            }
        }
        return true;
    }
};

// 功能：构造函数实现（创建 Impl 并初始化 Ruckig 缓冲）。
PositionBackend::PositionBackend(double dt_s, Eigen::Ref<const Eigen::VectorXd> q_min,
                                 Eigen::Ref<const Eigen::VectorXd> q_max,
                                 Eigen::Ref<const Eigen::VectorXd> max_velocity,
                                 Eigen::Ref<const Eigen::VectorXd> max_acceleration,
                                 Eigen::Ref<const Eigen::VectorXd> max_jerk)
    : impl_(std::make_unique<Impl>(dt_s, q_min, q_max, max_velocity, max_acceleration, max_jerk)) {}

PositionBackend::~PositionBackend() = default;

// 功能：重置插补初始运动状态与目标位置（初始目标设为当前 q），并调用 Ruckig 输入校验。
// 输入/输出参数语义见 PositionBackend::reset 声明。
bool PositionBackend::reset(Eigen::Ref<const Eigen::VectorXd> q, Eigen::Ref<const Eigen::VectorXd> dq,
                            Eigen::Ref<const Eigen::VectorXd> ddq) {
    auto& w = *impl_;
    w.ready = false;
    if (!w.positionAllowed(q) || !dq.allFinite() || !ddq.allFinite()) {
        return false;
    }
    copyToArray(w.input.current_position, q);
    copyToArray(w.input.current_velocity, dq);
    copyToArray(w.input.current_acceleration, ddq);
    copyToArray(w.input.target_position, q);
    w.otg.reset();
    w.ready = w.otg.validate_input(w.input, true, true);
    return w.ready;
}

// 功能：校验并更新目标关节位置，详见 PositionBackend::setTarget 声明。
bool PositionBackend::setTarget(Eigen::Ref<const Eigen::VectorXd> q_target) {
    auto& w = *impl_;
    if (!w.ready || !w.positionAllowed(q_target)) {
        return false;
    }
    copyToArray(w.input.target_position, q_target);
    return true;
}

// 功能：执行一拍 Ruckig 在线插补更新并做位置极值保护，详见 PositionBackend::update 声明。
PositionStepStatus PositionBackend::update(Eigen::Ref<Eigen::VectorXd> q,
                                           Eigen::Ref<Eigen::VectorXd> dq,
                                           Eigen::Ref<Eigen::VectorXd> ddq) {
    auto& w = *impl_;
    if (!w.ready) {
        return PositionStepStatus::NotReady;
    }
    // 1. 计算下一控制步插补输出。
    const auto result = w.otg.update(w.input, w.output);
    if (result != ruckig::Working && result != ruckig::Finished) {
        w.otg.reset();
        return PositionStepStatus::SolverFailure;
    }
    // 2. 若本拍触发了重规划，则校验整段轨迹位置极值是否发生过冲超限。
    if (w.output.new_calculation && !w.trajectoryAllowed()) {
        w.otg.reset();
        return PositionStepStatus::PositionLimit;
    }

    // 3. 写回参考状态并推进 Ruckig 内部状态至下一拍。
    q = Eigen::Map<const Eigen::VectorXd>(w.output.new_position.data(), q.size());
    dq = Eigen::Map<const Eigen::VectorXd>(w.output.new_velocity.data(), dq.size());
    ddq = Eigen::Map<const Eigen::VectorXd>(w.output.new_acceleration.data(), ddq.size());
    w.output.pass_to_input(w.input);
    return result == ruckig::Finished ? PositionStepStatus::Finished : PositionStepStatus::Working;
}

}  // namespace arm_ctrl::detail
