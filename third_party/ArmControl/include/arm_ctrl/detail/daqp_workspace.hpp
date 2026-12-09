// DAQP 底层工作区共享封装（供各 QP 类模块复用）：
// 通过 PIMPL 隔离 DAQP C 头文件，绑定调用方持有的定长问题缓冲区，初始化后运行期无堆内存分配。
// 设计约束：绑定的是外部缓冲区指针，宿主对象必须让缓冲区活得比工作区久；非线程安全、不可拷贝。
#pragma once

#include <memory>

namespace arm_ctrl::detail {

// 传递给 DAQP 后端初始化工作区的原始问题缓冲区指针集（不持有内存所有权）。
struct DaqpProblemBuffers {
    int variables;   // 优化变量总数 n。
    int rows;        // 附加一般线性不等式行数（只用变量上下界时为 0）。
    double* H;       // 目标函数二次型海森矩阵指针（n x n 行主序）。
    double* f;       // 目标函数一次项向量指针（长度为 n）。
    double* A;       // 一般线性约束矩阵指针（rows x n 行主序；rows 为 0 时 DAQP 不读取，仅要求指针有效）。
    double* lower;   // 变量与约束的统一下界数组指针（长度为 variables + rows）。
    double* upper;   // 变量与约束的统一上界数组指针（长度为 variables + rows）。
    int* sense;      // 约束类型标志数组指针（如软约束掩码，长度为 variables + rows）。
};

// QP 单次求解的底层状态枚举（与具体业务模块解耦）。
enum class DaqpSolveStatus {
    Optimal,     // 求得最优解（含软约束最优）。
    Infeasible,  // 约束冲突不可行。
    Failure      // 求解器异常退出（迭代上限、循环、数值失败等）。
};

// DAQP 工作区生命周期与更新求解封装。
class DaqpWorkspace {
public:
    DaqpWorkspace();
    ~DaqpWorkspace();
    DaqpWorkspace(const DaqpWorkspace&) = delete;
    DaqpWorkspace& operator=(const DaqpWorkspace&) = delete;

    // 功能：返回 DAQP 定义的无穷大常量，用于标记无界约束。
    static double infinity();
    // 功能：返回 DAQP 软约束标志掩码（DAQP_SOFT）。
    static int softMask();

    // 功能：根据调用方持有的问题缓冲区内存创建并配置 DAQP 求解工作区。
    // 输入：buffers - 指向宿主对象内部定长缓冲区的指针集合（须在工作区生命周期内保持有效）。
    // 输出：无返回值；DAQP setup 失败时抛出 std::runtime_error。
    void initialize(const DaqpProblemBuffers& buffers);

    // 功能：刷新海森矩阵/一次项/约束数据并运行一次 DAQP 求解。
    // 输入：无（从 initialize 绑定的宿主缓冲区读取最新数值）。
    // 输出：
    //   x           - 长度为 variables 的双精度数组指针，写入求得的解；
    //   solver_code - 写入 DAQP 原始退出码（用于故障诊断）；
    //   返回值      - 映射后的 DaqpSolveStatus。
    DaqpSolveStatus solve(double* x, int& solver_code);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;  // 隐藏 DAQPProblem 与 DAQPWorkspace C 结构体。
};

}  // namespace arm_ctrl::detail
