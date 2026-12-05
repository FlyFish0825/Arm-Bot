// DAQP 底层工作区封装实现：
// 负责绑定问题矩阵/边界指针、初始化和释放 DAQP C 工作区，并在每拍以零堆分配方式更新求解。
#include "arm_ctrl/control/safety_velocity_qp.hpp"

#include <daqp/api.h>
#include <daqp/utils.h>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace arm_ctrl::detail {

static_assert(std::is_same_v<c_float, double>, "This module uses the double-precision DAQP build");

// DaqpWorkspace 私有实现结构体：持有 DAQP 问题描述符、工作区并在析构时安全释放。
struct DaqpWorkspace::Impl {
    DAQPProblem problem{};       // DAQP 问题结构（记录维度与外部缓冲区指针）。
    DAQPWorkspace workspace{};   // DAQP 内部活动集迭代工作区。
    bool initialized = false;    // 是否已成功调用 setup_daqp（决定析构时是否需要释放）。

    // 功能：析构函数，若工作区已初始化则释放 DAQP 内部动态内存。
    ~Impl() {
        if (initialized) {
            free_daqp_workspace(&workspace);
        }
    }
};

DaqpWorkspace::DaqpWorkspace() = default;
DaqpWorkspace::~DaqpWorkspace() = default;

// 功能：返回 DAQP 内部使用的无穷大边界阈值常量（DAQP_INF）。
double DaqpWorkspace::infinity() {
    return DAQP_INF;
}

// 功能：返回 DAQP 软约束标识位掩码（DAQP_SOFT）。
int DaqpWorkspace::softMask() {
    return DAQP_SOFT;
}

// 功能：绑定宿主缓冲区并一次性初始化 DAQP 工作区，详见 DaqpWorkspace::initialize 声明。
void DaqpWorkspace::initialize(const DaqpProblemBuffers& buffers) {
    auto impl = std::make_unique<Impl>();
    auto& problem = impl->problem;
    problem.n = buffers.variables;                 // 优化变量维数。
    problem.m = buffers.variables + buffers.rows;  // 总约束数（变量简单上下界 + 一般线性不等式行）。
    problem.ms = buffers.variables;                // 简单边界约束个数（前 variables 行）。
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

// 功能：增量刷新 Hessian、线性项、约束矩阵与边界，并调用 DAQP 求解，详见 DaqpWorkspace::solve 声明。
VelocityQPStatus DaqpWorkspace::solve(double* dq, int& solver_code) {
    // 1. 通知 DAQP 刷新因式分解与线性数据（Rinv/M/v/d/sense），无堆内存分配。
    constexpr int update = DAQP_UPDATE_Rinv | DAQP_UPDATE_M | DAQP_UPDATE_v |
                           DAQP_UPDATE_d | DAQP_UPDATE_sense;
    solver_code = daqp_update_ldp(update, &impl_->workspace, &impl_->problem);
    if (solver_code >= 0) {
        // 2. 执行对偶活动集求解并将结果写入 dq。
        DAQPResult result{};
        result.x = dq;
        daqp_solve(&result, &impl_->workspace);
        solver_code = result.exitflag;
    }
    // 3. 将 DAQP 原始退出码映射为统一的 VelocityQPStatus。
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
