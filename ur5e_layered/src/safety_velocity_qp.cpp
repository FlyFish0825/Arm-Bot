#include "arm_ctrl/safety_velocity_qp.hpp"

#include <daqp/api.h>
#include <daqp/utils.h>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace arm_ctrl::detail {

static_assert(std::is_same_v<c_float, double>, "This module uses the double-precision DAQP build");

struct DaqpWorkspace::Impl {
    DAQPProblem problem{};
    DAQPWorkspace workspace{};
    bool initialized = false;

    ~Impl() {
        if (initialized) {
            free_daqp_workspace(&workspace);
        }
    }
};

DaqpWorkspace::DaqpWorkspace() = default;
DaqpWorkspace::~DaqpWorkspace() = default;

double DaqpWorkspace::infinity() {
    return DAQP_INF;
}

int DaqpWorkspace::softMask() {
    return DAQP_SOFT;
}

void DaqpWorkspace::initialize(const DaqpProblemBuffers& buffers) {
    auto impl = std::make_unique<Impl>();
    auto& problem = impl->problem;
    problem.n = buffers.variables;
    problem.m = buffers.variables + buffers.rows;
    problem.ms = buffers.variables;
    problem.H = buffers.H;
    problem.f = buffers.f;
    problem.A = buffers.A;
    problem.blower = buffers.lower;
    problem.bupper = buffers.upper;
    problem.sense = buffers.sense;

    if (setup_daqp(&problem, &impl->workspace, nullptr) < 0) {
        throw std::runtime_error("DAQP workspace setup failed");
    }
    impl->initialized = true;
    impl_ = std::move(impl);
}

VelocityQPStatus DaqpWorkspace::solve(double* dq, int& solver_code) {
    constexpr int update = DAQP_UPDATE_Rinv | DAQP_UPDATE_M | DAQP_UPDATE_v |
                           DAQP_UPDATE_d | DAQP_UPDATE_sense;
    solver_code = daqp_update_ldp(update, &impl_->workspace, &impl_->problem);
    if (solver_code >= 0) {
        DAQPResult result{};
        result.x = dq;
        daqp_solve(&result, &impl_->workspace);
        solver_code = result.exitflag;
    }
    switch (solver_code) {
    case DAQP_EXIT_OPTIMAL:
    case DAQP_EXIT_SOFT_OPTIMAL:
        return VelocityQPStatus::Solved;
    case DAQP_EXIT_INFEASIBLE:
        return VelocityQPStatus::Infeasible;
    default:
        return VelocityQPStatus::SolverFailure;
    }
}

}  // namespace arm_ctrl::detail
