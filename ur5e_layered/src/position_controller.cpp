#include "arm_ctrl/position_controller.hpp"

#include <ruckig/ruckig.hpp>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace arm_ctrl::detail {
namespace {

void copyToArray(std::vector<double>& values, Eigen::Ref<const Eigen::VectorXd> vector) {
    Eigen::Map<Eigen::VectorXd> mapped(values.data(), vector.size());
    mapped = vector;
}

}  // namespace

struct PositionBackend::Impl {
    ruckig::Ruckig<ruckig::DynamicDOFs> otg;
    ruckig::InputParameter<ruckig::DynamicDOFs> input;
    ruckig::OutputParameter<ruckig::DynamicDOFs> output;
    std::vector<ruckig::Bound> extrema;
    Eigen::VectorXd position_min;
    Eigen::VectorXd position_max;
    bool ready = false;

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

    bool positionAllowed(Eigen::Ref<const Eigen::VectorXd> q) const {
        return (q.array() >= position_min.array()).all() &&
               (q.array() <= position_max.array()).all();
    }

    bool trajectoryAllowed() {
        // Ruckig 本地版的整段位置极值由封装校验，极值缓冲区构造时定尺寸。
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

PositionBackend::PositionBackend(double dt_s, Eigen::Ref<const Eigen::VectorXd> q_min,
                                 Eigen::Ref<const Eigen::VectorXd> q_max,
                                 Eigen::Ref<const Eigen::VectorXd> max_velocity,
                                 Eigen::Ref<const Eigen::VectorXd> max_acceleration,
                                 Eigen::Ref<const Eigen::VectorXd> max_jerk)
    : impl_(std::make_unique<Impl>(dt_s, q_min, q_max, max_velocity, max_acceleration, max_jerk)) {}

PositionBackend::~PositionBackend() = default;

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

bool PositionBackend::setTarget(Eigen::Ref<const Eigen::VectorXd> q_target) {
    auto& w = *impl_;
    if (!w.ready || !w.positionAllowed(q_target)) {
        return false;
    }
    copyToArray(w.input.target_position, q_target);
    return true;
}

PositionStepStatus PositionBackend::update(Eigen::Ref<Eigen::VectorXd> q,
                                           Eigen::Ref<Eigen::VectorXd> dq,
                                           Eigen::Ref<Eigen::VectorXd> ddq) {
    auto& w = *impl_;
    if (!w.ready) {
        return PositionStepStatus::NotReady;
    }
    const auto result = w.otg.update(w.input, w.output);
    if (result != ruckig::Working && result != ruckig::Finished) {
        w.otg.reset();
        return PositionStepStatus::SolverFailure;
    }
    if (w.output.new_calculation && !w.trajectoryAllowed()) {
        w.otg.reset();
        return PositionStepStatus::PositionLimit;
    }

    q = Eigen::Map<const Eigen::VectorXd>(w.output.new_position.data(), q.size());
    dq = Eigen::Map<const Eigen::VectorXd>(w.output.new_velocity.data(), dq.size());
    ddq = Eigen::Map<const Eigen::VectorXd>(w.output.new_acceleration.data(), ddq.size());
    w.output.pass_to_input(w.input);
    return result == ruckig::Finished ? PositionStepStatus::Finished : PositionStepStatus::Working;
}

}  // namespace arm_ctrl::detail
