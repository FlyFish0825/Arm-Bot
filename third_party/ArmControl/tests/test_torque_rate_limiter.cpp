// TorqueRateLimiterFor 单元测试：参数校验、首拍直通、逐轴限变化率、0 表示不限制、
// reset 跳过斜坡、非法输入保护与零堆分配。
// 单位：力矩 [N·m]，变化率 [N·m/s]，周期 [s]。
// 判定：全部断言通过时返回 0，任一失败打印并返回 1。

#include "arm_ctrl/control/torque_rate_limiter.hpp"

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

using arm_ctrl::TorqueRateLimitParamsFor;
using arm_ctrl::TorqueRateLimiterFor;

constexpr int kN = 6;
using Vector = TorqueRateLimiterFor<kN>::Vector;

// 功能：参数校验与在线改参语义。
void testValidation() {
    std::printf("[1] 参数校验\n");
    TorqueRateLimitParamsFor<kN> bad;
    bad.max_rate[1] = -1.0;
    bool thrown = false;
    try { TorqueRateLimiterFor<kN> l(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    TorqueRateLimitParamsFor<kN> p;
    p.max_rate.setConstant(100.0);
    TorqueRateLimiterFor<kN> limiter(p);
    bad.max_rate[0] = std::numeric_limits<double>::quiet_NaN();
    thrown = false;
    try { limiter.setParams(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);
    CHECK(std::abs(limiter.params().max_rate[1] - 100.0) < 1e-12);  // 非法参数不生效
}

// 功能：首拍直接以目标力矩作为输出（无历史可参考），之后按 rate·dt 逐拍逼近且不过冲。
void testRamp() {
    std::printf("[2] 首拍直通与限变化率\n");
    TorqueRateLimitParamsFor<kN> p;
    p.max_rate.setConstant(10.0);  // 10 N·m/s
    TorqueRateLimiterFor<kN> limiter(p);
    CHECK(!limiter.ready());

    const Vector target = Vector::Constant(1.0);
    Vector out = Vector::Zero();
    CHECK(limiter.update(target, 0.002, out));
    CHECK(limiter.ready());
    CHECK(out == target);  // 首拍直通
    CHECK(limiter.last() == target);

    const Vector negative = Vector::Constant(-1.0);
    CHECK(limiter.update(negative, 0.002, out));
    CHECK(std::abs(out[0] - (1.0 - 0.02)) < 1e-12);  // 每拍最多变化 0.02 N·m
    for (int i = 0; i < 98; ++i) CHECK(limiter.update(negative, 0.002, out));
    CHECK(std::abs(out[0] + 0.98) < 1e-9);
    CHECK(limiter.update(negative, 0.002, out));
    CHECK(std::abs(out[0] + 1.0) < 1e-12);  // 到达目标后不再过冲
}

// 功能：变化率为 0 的轴不限制，直接跟随目标；其余轴仍受限。
void testUnlimitedAxis() {
    std::printf("[3] 逐轴独立限制\n");
    TorqueRateLimitParamsFor<kN> p;
    p.max_rate.setConstant(5.0);
    p.max_rate[2] = 0.0;  // 该轴不限制
    TorqueRateLimiterFor<kN> limiter(p);
    const Vector start = Vector::Zero();
    Vector out = Vector::Zero();
    CHECK(limiter.reset(start));
    CHECK(limiter.ready());

    const Vector target = Vector::Constant(2.0);
    CHECK(limiter.update(target, 0.01, out));
    CHECK(std::abs(out[0] - 0.05) < 1e-12);
    CHECK(std::abs(out[2] - 2.0) < 1e-12);  // 不限制的轴一步到位
    CHECK(limiter.last() == out);
}

// 功能：reset 把起点对齐到当前实际下发力矩（切模式/恢复时跳过限变化率）。
void testReset() {
    std::printf("[4] reset 对齐起点\n");
    TorqueRateLimitParamsFor<kN> p;
    p.max_rate.setConstant(1.0);
    TorqueRateLimiterFor<kN> limiter(p);
    const Vector current = Vector::LinSpaced(-1.0, 1.0);
    CHECK(limiter.reset(current));
    CHECK(limiter.last() == current);

    Vector out = Vector::Zero();
    CHECK(limiter.update(Vector::Zero(), 0.002, out));
    CHECK(std::abs(out[0] - (current[0] + 0.002)) < 1e-12);  // 从对齐点开始限速

    CHECK(!limiter.reset(Vector::Constant(std::numeric_limits<double>::quiet_NaN())));
    CHECK(limiter.last() == out);  // 非法 reset 不改变状态
}

// 功能：目标含非有限值或周期非法时不写输出、内部状态保持上一拍。
void testInvalidInput() {
    std::printf("[5] 非法输入保护\n");
    TorqueRateLimitParamsFor<kN> p;
    p.max_rate.setConstant(10.0);
    TorqueRateLimiterFor<kN> limiter(p);
    Vector out = Vector::Zero();
    CHECK(limiter.reset(Vector::Zero()));

    const Vector keep = Vector::Constant(7.0);
    out = keep;
    Vector invalid = Vector::Zero();
    invalid[0] = std::numeric_limits<double>::quiet_NaN();
    CHECK(!limiter.update(invalid, 0.002, out));
    CHECK(out == keep);
    CHECK(limiter.last().isZero(0.0));

    CHECK(!limiter.update(Vector::Constant(1.0), 0.0, out));
    CHECK(!limiter.update(Vector::Constant(1.0), -0.002, out));
    CHECK(!limiter.update(Vector::Constant(1.0), std::numeric_limits<double>::quiet_NaN(), out));
    CHECK(out == keep);
    CHECK(limiter.last().isZero(0.0));
}

// 功能：热路径零堆分配（需 -DEIGEN_RUNTIME_NO_MALLOC）。
void testNoHeap() {
#ifdef EIGEN_RUNTIME_NO_MALLOC
    std::printf("[6] 零堆分配\n");
    TorqueRateLimitParamsFor<kN> p;
    p.max_rate.setConstant(50.0);
    TorqueRateLimiterFor<kN> limiter(p);
    Vector out = Vector::Zero();
    Eigen::internal::set_is_malloc_allowed(false);
    for (int i = 0; i < 1000; ++i) {
        (void)limiter.update(Vector::Constant(1.0), 0.002, out);
    }
    Eigen::internal::set_is_malloc_allowed(true);
#else
    std::printf("[6] 零堆分配（跳过：未定义 EIGEN_RUNTIME_NO_MALLOC）\n");
#endif
}

}  // namespace

int main() {
    testValidation();
    testRamp();
    testUnlimitedAxis();
    testReset();
    testInvalidInput();
    testNoHeap();

    if (g_failures == 0) {
        std::printf("torque rate limiter tests: ALL PASSED\n");
        return 0;
    }
    std::printf("torque rate limiter tests: %d failure(s)\n", g_failures);
    return 1;
}
