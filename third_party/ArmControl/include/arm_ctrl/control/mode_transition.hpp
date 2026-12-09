// 无扰模式切换（指令混合器）公共接口：
// 在两种控制模式交接时，对"最终下发力矩"做 smoothstep 混合 τ_cmd = (1−α)·τ_old + α·τ_new，
// 使切换瞬间的输出连续，避免位置/阻抗/导纳/自由拖动之间切换时机械臂窜动。
// 设计约束：只做指令混合，不感知具体控制器；混合对象是最终力矩而不是增益与参考，
//           因此不受"增益与参考同时变化"交叉项的影响；运行期零堆分配。
// 约定：进入柔顺模式用较长过渡（默认 1 s），退出柔顺模式回到位置保持用较短过渡（默认 0.5 s）；
//       过渡期间上层应暂停导纳虚拟状态积分（用 active() 判断），安全事件可用 abort() 立即打断。
// 坐标系与单位：混合量为调用方给定的定长指令向量（通常为关节力矩 [N·m]）。
#pragma once

#include "arm_ctrl/ctrl_types.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace arm_ctrl {

// 过渡方向枚举：决定使用哪一档过渡时长。
enum class TransitionDirection {
    EnterCompliance,  // 进入柔顺模式（导纳/阻抗/自由拖动）：使用 enter_duration_s。
    ExitCompliance    // 退出柔顺模式回到位置保持：使用 exit_duration_s。
};

// 指令混合单拍返回状态枚举。
enum class TransitionStatus {
    Inactive,      // 未处于过渡：输出等于新指令。
    Blending,      // 过渡中：输出为锚定旧指令与新指令的混合。
    Completed,     // 本拍完成过渡：输出等于新指令。
    InvalidInput   // 新指令或锚定值含非有限值：本拍不混合、不推进进度、不写输出。
};

// 模式切换混合器参数。
template <int Dim>
struct ModeTransitionParamsFor {
    double dt_s = 0.002;            // 控制周期 [s]；须 > 0。
    double enter_duration_s = 1.0;  // 进入柔顺模式的过渡时长 [s]；须 >= 0（0 表示立即切换）。
    double exit_duration_s = 0.5;   // 退出柔顺模式的过渡时长 [s]；须 >= 0。
};

// 无扰模式切换混合器（按指令维度 Dim 模板化）。
// 状态只有"锚定旧指令 + 过渡进度"，不持有任何控制器；begin() 把最近一次输出锚定为旧指令。
template <int Dim>
class ModeTransitionFor {
    static_assert(Dim > 0, "Dim must be positive");

public:
    using Vector = Eigen::Matrix<double, Dim, 1>;  // 被混合的指令向量类型。

    // 功能：构造并校验参数。
    // 输入：params - 控制周期与进入/退出过渡时长。
    // 输出：未处于过渡的混合器；参数非法时抛出 std::invalid_argument。
    explicit ModeTransitionFor(const ModeTransitionParamsFor<Dim>& params) : params_(params) {
        validate(params_);
    }

    // 功能：在线替换参数（校验规则同构造）；正在进行中的过渡不受影响，仍按开始时的时长推进。
    // 输入：params - 新参数。
    // 输出：无；非法时抛出 std::invalid_argument（原参数不变）。
    void setParams(const ModeTransitionParamsFor<Dim>& params) {
        validate(params);
        params_ = params;
    }

    // 功能：开始一次过渡，把最近一次输出锚定为旧指令（保证切换瞬间输出连续）。
    // 输入：direction - 过渡方向（进入或退出柔顺模式）。
    // 输出：无；对应时长为 0 时不进入过渡（下一拍直接输出新指令）。
    void begin(TransitionDirection direction) {
        begin(direction == TransitionDirection::EnterCompliance ? params_.enter_duration_s
                                                                : params_.exit_duration_s);
    }

    // 功能：以指定时长开始一次过渡（时长为 0 表示立即切换）。
    // 输入：duration_s - 过渡时长 [s]；须 >= 0 且有限。
    // 输出：无；非法时长时抛出 std::invalid_argument。
    void begin(double duration_s) {
        if (!std::isfinite(duration_s) || duration_s < 0.0) {
            throw std::invalid_argument("Invalid mode transition duration");
        }
        anchor_ = last_output_;
        alpha_ = 0.0;
        if (duration_s <= 0.0) {
            active_ = false;
            alpha_ = 1.0;
            return;
        }
        progress_ = 0.0;
        duration_s_ = duration_s;
        active_ = true;
    }

    // 功能：立即结束过渡（安全保护优先于力矩连续性）：下一拍直接输出新指令。
    // 输出：无。
    void abort() {
        active_ = false;
        alpha_ = 1.0;
    }

    // 功能：推进一个控制周期，输出混合后的指令。
    // 输入：tau_new - 新模式本拍计算出的指令（通常为关节力矩 [N·m]）。
    // 输出：
    //   tau_out - 混合后的指令；InvalidInput 时不写入。
    //   返回值  - TransitionStatus（Inactive / Blending / Completed / InvalidInput）。
    TransitionStatus update(const Vector& tau_new, Vector& tau_out) {
        if (!tau_new.allFinite() || !anchor_.allFinite() || !last_output_.allFinite()) {
            return TransitionStatus::InvalidInput;  // 状态与输出保持上一拍
        }
        if (!active_) {
            alpha_ = 1.0;
            last_output_ = tau_new;
            tau_out = tau_new;
            return TransitionStatus::Inactive;
        }

        // 进度按"剩余时长"推进：s += dt / duration；到达 1 时本拍直接输出新指令并结束过渡。
        progress_ += params_.dt_s / duration_s_;
        if (progress_ >= 1.0) {
            active_ = false;
            alpha_ = 1.0;
            last_output_ = tau_new;
            tau_out = tau_new;
            return TransitionStatus::Completed;
        }

        // smoothstep：α = 3s² − 2s³，两端斜率为零，切换起止都不产生力矩突变。
        const double s = progress_;
        alpha_ = s * s * (3.0 - 2.0 * s);
        last_output_ = (1.0 - alpha_) * anchor_ + alpha_ * tau_new;
        if (!last_output_.allFinite()) {
            return TransitionStatus::InvalidInput;  // 混合溢出：状态与输出保持上一拍
        }
        tau_out = last_output_;
        return TransitionStatus::Blending;
    }

    // 功能：查询是否处于过渡中（上层据此暂停导纳虚拟状态积分等次级积分器）。
    bool active() const { return active_; }

    // 功能：返回当前混合系数 α ∈ [0, 1]（未过渡时为 1）。
    double alpha() const { return alpha_; }

    // 功能：返回过渡进度 s ∈ [0, 1]（未过渡时为 1）。
    double progress() const { return active_ ? progress_ : 1.0; }

    // 功能：返回锚定的旧指令（最近一次 begin() 时的输出），只读。
    const Vector& anchor() const { return anchor_; }

    // 功能：返回当前参数（只读）。
    const ModeTransitionParamsFor<Dim>& params() const { return params_; }

private:
    // 功能：参数合法性校验，非法时抛出 std::invalid_argument。
    // 输入：params - 待校验参数。
    // 输出：无。
    static void validate(const ModeTransitionParamsFor<Dim>& params) {
        if (!std::isfinite(params.dt_s) || params.dt_s <= 0.0 ||
            !std::isfinite(params.enter_duration_s) || params.enter_duration_s < 0.0 ||
            !std::isfinite(params.exit_duration_s) || params.exit_duration_s < 0.0) {
            throw std::invalid_argument("Invalid mode transition period or durations");
        }
    }

    ModeTransitionParamsFor<Dim> params_;  // 当前生效参数。
    Vector anchor_ = Vector::Zero();        // 过渡起点锚定的旧指令。
    Vector last_output_ = Vector::Zero();   // 最近一次输出的指令（begin() 用作锚定值）。
    double progress_ = 1.0;                 // 过渡进度 s ∈ [0, 1]。
    double duration_s_ = 0.0;               // 本次过渡总时长 [s]。
    double alpha_ = 1.0;                    // 当前混合系数 α。
    bool active_ = false;                   // 是否处于过渡中。
};

// 默认六轴关节力矩的模式切换混合器类型别名。
using ModeTransition = ModeTransitionFor<kArmDof>;

}  // namespace arm_ctrl
