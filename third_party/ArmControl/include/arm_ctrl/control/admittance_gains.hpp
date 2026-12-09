// 半隐式欧拉导纳的通用增益校验；适用于逐轴解耦的关节或笛卡尔虚拟系统。
#pragma once
#include "arm_ctrl/ctrl_types.hpp"
#include <cmath>

namespace arm_ctrl {
// 功能：校验各轴质量、阻尼、刚度以及离散周期；适合配置或渐变中间值的验证。
// 输入：m/d/k 为共轭于同一坐标的增益，dt 为周期 [s]。输出：全部轴合法且在步长边界内返回 true。
template<int N>
bool validAdmittanceGains(const JointVecFor<N>& m, const JointVecFor<N>& d,
                          const JointVecFor<N>& k, double dt) {
    if (!std::isfinite(dt) || dt <= 0 || !m.allFinite() || !d.allFinite() || !k.allFinite()) return false;
    const long double h = dt;
    for (int j = 0; j < N; ++j) {
        if (m[j] <= 0 || d[j] < 0 || k[j] < 0 || h * (k[j] * h + 2.0L * d[j]) / m[j] >= 4.0L) return false;
    }
    return true;
}
}  // namespace arm_ctrl
