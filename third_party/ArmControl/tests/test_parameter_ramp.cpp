// ParameterRamp / ParameterRampFor 单元测试：参数校验、requested/applied 双值语义、
// 每拍按最大变化率逼近、范围夹持、snap 跳过斜坡、非法输入保护与零堆分配。
// 单位：参数单位由调用方决定，变化率单位为"参数单位/秒"，周期 [s]。
// 判定：全部断言通过时返回 0，任一失败打印并返回 1。

#include "arm_ctrl/control/parameter_ramp.hpp"

#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                  \
    do {                                                                             \
        if (!(cond)) {                                                               \
            std::printf("  [失败] %s:%d: %s\n", __FILE__, __LINE__, #cond);          \
            ++g_failures;                                                            \
        }                                                                            \
    } while (0)

using arm_ctrl::ParameterRamp;
using arm_ctrl::ParameterRampFor;
using arm_ctrl::ParameterRampParams;
using arm_ctrl::ParameterRampParamsFor;

constexpr int kDim = 6;
using Vector = ParameterRampFor<kDim>::Vector;

// 功能：标量斜坡的参数校验与非法输入保护。
void testScalarValidation() {
    std::printf("[1] 标量参数校验\n");
    ParameterRampParams p;
    p.initial = 0.0;
    p.max_rate = 2.0;
    bool thrown = false;
    try { ParameterRamp r(p); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(!thrown);

    auto bad = p;
    bad.max_rate = 0.0;
    thrown = false;
    try { ParameterRamp r(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    bad = p;
    bad.use_bounds = true;  // 上下限相等非法
    bad.min_value = 1.0;
    bad.max_value = 1.0;
    thrown = false;
    try { ParameterRamp r(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    ParameterRamp ramp(p);
    CHECK(!ramp.setRequested(std::numeric_limits<double>::quiet_NaN()));  // 非有限值被拒绝
    CHECK(!ramp.snap(std::numeric_limits<double>::infinity()));
    CHECK(ramp.requested() == 0.0 && ramp.applied() == 0.0);
}

// 功能：requested 立即登记、applied 按 max_rate·dt 逐拍逼近，且不过冲。
void testScalarRamp() {
    std::printf("[2] 标量斜坡推进\n");
    ParameterRampParams p;
    p.initial = 0.0;
    p.max_rate = 10.0;  // 10 单位/s
    ParameterRamp ramp(p);

    CHECK(ramp.setRequested(1.0));
    CHECK(ramp.requested() == 1.0);
    CHECK(ramp.applied() == 0.0);  // 请求不改变实际值
    CHECK(!ramp.atTarget());

    CHECK(std::abs(ramp.update(0.002) - 0.02) < 1e-12);  // 每拍最多 0.02
    CHECK(std::abs(ramp.update(0.002) - 0.04) < 1e-12);
    for (int i = 0; i < 47; ++i) (void)ramp.update(0.002);
    CHECK(std::abs(ramp.applied() - 0.98) < 1e-9);
    CHECK(!ramp.atTarget());
    (void)ramp.update(0.002);  // 剩余 0.02 恰好走完
    CHECK(std::abs(ramp.applied() - 1.0) < 1e-12);  // 不超过请求值
    CHECK(ramp.atTarget());

    // 反向同样受限，且不会越过请求值。
    CHECK(ramp.setRequested(-1.0));
    (void)ramp.update(0.002);
    CHECK(std::abs(ramp.applied() - 0.98) < 1e-12);

    // 非法周期不推进。
    const double before = ramp.applied();
    CHECK(ramp.update(0.0) == before);
    CHECK(ramp.update(std::numeric_limits<double>::quiet_NaN()) == before);
}

// 功能：范围限制只作用于请求值与 snap 值；snap 跳过斜坡直接对齐。
void testScalarBoundsAndSnap() {
    std::printf("[3] 范围夹持与 snap\n");
    ParameterRampParams p;
    p.initial = 5.0;
    p.max_rate = 1.0;
    p.use_bounds = true;
    p.min_value = 0.0;
    p.max_value = 10.0;
    ParameterRamp ramp(p);
    CHECK(ramp.applied() == 5.0 && ramp.requested() == 5.0);

    CHECK(ramp.setRequested(50.0));  // 请求被夹持到上限
    CHECK(ramp.requested() == 10.0);
    CHECK(ramp.applied() == 5.0);

    CHECK(ramp.snap(-3.0));  // snap 跳过斜坡并夹持
    CHECK(ramp.applied() == 0.0 && ramp.requested() == 0.0);
    CHECK(ramp.atTarget());
}

// 功能：向量斜坡逐分量独立限变化率与夹持。
void testVectorRamp() {
    std::printf("[4] 向量斜坡\n");
    ParameterRampParamsFor<kDim> p;
    p.initial.setZero();
    p.max_rate.setConstant(2.0);
    p.max_rate[0] = 100.0;  // 首分量变化更快
    p.use_bounds = true;
    p.min_value.setConstant(-1.0);
    p.max_value.setConstant(1.0);
    ParameterRampFor<kDim> ramp(p);

    Vector request;
    request << 0.5, 0.5, -0.5, 2.0, -2.0, 0.0;  // 末两分量超出范围
    CHECK(ramp.setRequested(request));
    CHECK(ramp.requested()[3] == 1.0 && ramp.requested()[4] == -1.0);  // 逐分量夹持
    CHECK(ramp.applied().isZero(0.0));

    const Vector& applied = ramp.update(0.01);
    CHECK(std::abs(applied[0] - 0.5) < 1e-12);   // 100·0.01 = 1 > 0.5，首分量直接到位
    CHECK(std::abs(applied[1] - 0.02) < 1e-12);  // 2·0.01 = 0.02
    CHECK(std::abs(applied[2] + 0.02) < 1e-12);
    CHECK(std::abs(applied[5]) < 1e-12);
    CHECK(!ramp.atTarget());

    for (int i = 0; i < 100; ++i) (void)ramp.update(0.01);
    CHECK(ramp.atTarget());
    CHECK((ramp.applied() - ramp.requested()).norm() < 1e-9);

    Vector snap_value = Vector::Constant(0.25);
    CHECK(ramp.snap(snap_value));
    CHECK(ramp.applied() == snap_value && ramp.requested() == snap_value);
    CHECK(ramp.atTarget());
}

// 功能：向量斜坡的参数校验与非有限输入保护。
void testVectorValidation() {
    std::printf("[5] 向量参数校验\n");
    ParameterRampParamsFor<kDim> p;
    bool thrown = false;
    auto bad = p;
    bad.max_rate[3] = 0.0;
    try { ParameterRampFor<kDim> r(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    bad = p;
    bad.use_bounds = true;
    bad.min_value.setConstant(1.0);
    bad.max_value.setConstant(0.0);
    thrown = false;
    try { ParameterRampFor<kDim> r(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    ParameterRampFor<kDim> ramp(p);
    Vector invalid = Vector::Zero();
    invalid[1] = std::numeric_limits<double>::quiet_NaN();
    CHECK(!ramp.setRequested(invalid));
    CHECK(!ramp.snap(invalid));
    CHECK(ramp.applied().isZero(0.0) && ramp.requested().isZero(0.0));
}

// 功能：热路径零堆分配（需 -DEIGEN_RUNTIME_NO_MALLOC）。
void testNoHeap() {
#ifdef EIGEN_RUNTIME_NO_MALLOC
    std::printf("[6] 零堆分配\n");
    ParameterRampParamsFor<kDim> p;
    p.max_rate.setConstant(5.0);
    ParameterRampFor<kDim> ramp(p);
    Vector request = Vector::Constant(1.0);
    Eigen::internal::set_is_malloc_allowed(false);
    for (int i = 0; i < 1000; ++i) {
        (void)ramp.setRequested(request);
        (void)ramp.update(0.002);
    }
    Eigen::internal::set_is_malloc_allowed(true);
#else
    std::printf("[6] 零堆分配（跳过：未定义 EIGEN_RUNTIME_NO_MALLOC）\n");
#endif
}

}  // namespace

int main() {
    testScalarValidation();
    testScalarRamp();
    testScalarBoundsAndSnap();
    testVectorRamp();
    testVectorValidation();
    testNoHeap();

    if (g_failures == 0) {
        std::printf("parameter ramp tests: ALL PASSED\n");
        return 0;
    }
    std::printf("parameter ramp tests: %d failure(s)\n", g_failures);
    return 1;
}
