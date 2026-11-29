// ArmControl 单元测试通用断言与零堆分配检测辅助工具头文件。
#pragma once

#include <Eigen/Core>
#include <cstdlib>
#include <iostream>

// 功能：校验测试条件是否成立；若不成立则打印错误提示并立即以非零状态终止测试进程。
// 输入：condition - 待验证布尔条件；message - 失败提示字符串。
// 输出：无。
inline void require(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
        std::exit(EXIT_FAILURE);
    }
}

// RAII 作用域守卫：在作用域存活期间禁止 Eigen 进行任何动态堆内存分配（需配合 EIGEN_RUNTIME_NO_MALLOC）。
class NoEigenMalloc {
public:
    // 功能：保存当前 Eigen malloc 允许状态并关闭堆分配权限。
    NoEigenMalloc() : previous_(Eigen::internal::is_malloc_allowed()) {
        Eigen::internal::set_is_malloc_allowed(false);
    }

    // 功能：析构时恢复进入作用域前的 Eigen malloc 允许状态。
    ~NoEigenMalloc() { Eigen::internal::set_is_malloc_allowed(previous_); }

    NoEigenMalloc(const NoEigenMalloc&) = delete;
    NoEigenMalloc& operator=(const NoEigenMalloc&) = delete;

private:
    bool previous_;  // 进入作用域前保存的原始 malloc 允许标志。
};
