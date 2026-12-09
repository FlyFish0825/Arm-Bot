// ModeTransitionFor 单元测试：参数校验、未过渡直通、切换瞬间输出连续、smoothstep 混合曲线、
// 进入/退出时长、过渡完成、安全打断（abort）、零时长立即切换与非法输入保护。
// 单位：时间 [s]、指令向量按调用方约定（本测试取关节力矩 [N·m]）。
// 判定：全部断言通过时返回 0，任一失败打印并返回 1。

#include "arm_ctrl/control/mode_transition.hpp"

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

using arm_ctrl::ModeTransitionFor;
using arm_ctrl::ModeTransitionParamsFor;
using arm_ctrl::TransitionDirection;
using arm_ctrl::TransitionStatus;

constexpr int kDim = 6;
using Vector = ModeTransitionFor<kDim>::Vector;

// 功能：构造默认参数（周期 2 ms，进入 1 s、退出 0.5 s）。
ModeTransitionParamsFor<kDim> makeParams() {
    ModeTransitionParamsFor<kDim> p;
    p.dt_s = 0.002;
    p.enter_duration_s = 1.0;
    p.exit_duration_s = 0.5;
    return p;
}

// 功能：参数校验与非法过渡时长。
void testValidation() {
    std::printf("[1] 参数校验\n");
    auto bad = makeParams();
    bad.dt_s = 0.0;
    bool thrown = false;
    try { ModeTransitionFor<kDim> t(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    bad = makeParams();
    bad.exit_duration_s = -0.1;
    thrown = false;
    try { ModeTransitionFor<kDim> t(bad); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);

    ModeTransitionFor<kDim> t(makeParams());
    thrown = false;
    try { t.begin(-1.0); } catch (const std::invalid_argument&) { thrown = true; }
    CHECK(thrown);
    CHECK(!t.active());
}

// 功能：未处于过渡时输出直通新指令，且不改变混合状态。
void testPassthrough() {
    std::printf("[2] 未过渡直通\n");
    ModeTransitionFor<kDim> t(makeParams());
    const Vector tau_new = Vector::LinSpaced(-2.0, 3.0);
    Vector tau_out = Vector::Zero();
    CHECK(t.update(tau_new, tau_out) == TransitionStatus::Inactive);
    CHECK(tau_out == tau_new);
    CHECK(!t.active());
    CHECK(t.alpha() == 1.0);
    CHECK(t.progress() == 1.0);
}

// 功能：切换瞬间输出连续（首拍贴近旧指令），混合系数符合 smoothstep，并在过渡末完成。
void testBlendCurve() {
    std::printf("[3] smoothstep 混合与完成\n");
    ModeTransitionFor<kDim> t(makeParams());
    const Vector tau_old = Vector::Constant(1.0);
    const Vector tau_new = Vector::Constant(-1.0);
    Vector tau_out = Vector::Zero();

    CHECK(t.update(tau_old, tau_out) == TransitionStatus::Inactive);  // 旧模式先跑一拍
    t.begin(TransitionDirection::EnterCompliance);
    CHECK(t.active());
    CHECK(t.anchor() == tau_old);  // 锚定值取最近一次输出

    const int steps = 500;  // 1 s / 2 ms
    double previous_alpha = -1.0;
    double max_first_step = 0.0;
    int blended = 0;
    bool completed = false;
    for (int i = 0; i < steps + 5; ++i) {
        const auto status = t.update(tau_new, tau_out);
        if (status == TransitionStatus::Blending) {
            ++blended;
            if (i == 0) {
                max_first_step = (tau_out - tau_old).cwiseAbs().maxCoeff();  // 首拍跳变幅度
            }
            const double s = t.progress();
            CHECK(std::abs(t.alpha() - s * s * (3.0 - 2.0 * s)) < 1e-12);
            CHECK(t.alpha() >= previous_alpha);  // 单调递增
            previous_alpha = t.alpha();
            CHECK((tau_out - ((1.0 - t.alpha()) * tau_old + t.alpha() * tau_new)).norm() < 1e-12);
        } else if (status == TransitionStatus::Completed) {
            completed = true;
            CHECK(tau_out == tau_new);
            CHECK(!t.active());
            CHECK(t.alpha() == 1.0);
            break;
        }
    }
    CHECK(completed);
    CHECK(blended >= steps - 1 && blended <= steps + 1);  // 过渡拍数与时长一致
    CHECK(max_first_step < 1e-4);                        // 首拍几乎等于旧指令，无突变
}

// 功能：进入柔顺用 1 s、退出柔顺用 0.5 s（过渡拍数按各自时长）。
void testDurations() {
    std::printf("[4] 进入/退出时长\n");
    ModeTransitionFor<kDim> t(makeParams());
    Vector tau_out = Vector::Zero();
    const Vector tau = Vector::Constant(0.5);

    auto countSteps = [&](TransitionDirection direction) {
        t.update(tau, tau_out);
        t.begin(direction);
        int blended = 0;
        for (int i = 0; i < 2000; ++i) {
            if (t.update(tau, tau_out) != TransitionStatus::Blending) break;
            ++blended;
        }
        return blended;
    };
    const int enter = countSteps(TransitionDirection::EnterCompliance);
    const int exit = countSteps(TransitionDirection::ExitCompliance);
    CHECK(enter >= 499 && enter <= 501);
    CHECK(exit >= 249 && exit <= 251);
}

// 功能：安全事件可用 abort() 立即打断过渡，下一拍直接输出新指令。
void testAbort() {
    std::printf("[5] 安全打断\n");
    ModeTransitionFor<kDim> t(makeParams());
    Vector tau_out = Vector::Zero();
    const Vector tau_old = Vector::Constant(2.0);
    const Vector tau_new = Vector::Constant(-2.0);
    CHECK(t.update(tau_old, tau_out) == TransitionStatus::Inactive);
    t.begin(TransitionDirection::EnterCompliance);
    for (int i = 0; i < 100; ++i) {
        CHECK(t.update(tau_new, tau_out) == TransitionStatus::Blending);
    }
    CHECK(t.active());
    t.abort();
    CHECK(!t.active());
    CHECK(t.update(tau_new, tau_out) == TransitionStatus::Inactive);
    CHECK(tau_out == tau_new);
}

// 功能：零时长过渡等同立即切换；过渡期间重设参数按比例继续。
void testZeroDurationAndSetParams() {
    std::printf("[6] 零时长与在线改参\n");
    ModeTransitionFor<kDim> t(makeParams());
    Vector tau_out = Vector::Zero();
    const Vector tau_old = Vector::Constant(1.0);
    const Vector tau_new = Vector::Constant(3.0);
    CHECK(t.update(tau_old, tau_out) == TransitionStatus::Inactive);
    t.begin(0.0);
    CHECK(!t.active());
    CHECK(t.update(tau_new, tau_out) == TransitionStatus::Inactive);
    CHECK(tau_out == tau_new);

    t.begin(TransitionDirection::EnterCompliance);
    for (int i = 0; i < 250; ++i) (void)t.update(tau_new, tau_out);  // 推进到约一半进度
    const double before = t.progress();
    auto longer = makeParams();
    longer.enter_duration_s = 2.0;
    t.setParams(longer);
    CHECK(t.progress() == before);  // 进行中的过渡不受改参影响
    CHECK(t.active());
}

// 功能：新指令含非有限值时不混合、不推进进度、不写输出。
void testInvalidInput() {
    std::printf("[7] 非法输入保护\n");
    ModeTransitionFor<kDim> t(makeParams());
    Vector tau_out = Vector::Zero();
    const Vector tau_old = Vector::Constant(1.0);
    CHECK(t.update(tau_old, tau_out) == TransitionStatus::Inactive);
    t.begin(TransitionDirection::EnterCompliance);
    CHECK(t.update(tau_old, tau_out) == TransitionStatus::Blending);
    const double progress = t.progress();

    Vector invalid = tau_old;
    invalid[0] = std::numeric_limits<double>::quiet_NaN();
    Vector keep = tau_out;
    CHECK(t.update(invalid, tau_out) == TransitionStatus::InvalidInput);
    CHECK(tau_out == keep);
    CHECK(t.progress() == progress);  // 进度未推进
    CHECK(t.active());
}

}  // namespace

int main() {
    testValidation();
    testPassthrough();
    testBlendCurve();
    testDurations();
    testAbort();
    testZeroDurationAndSetParams();
    testInvalidInput();

    if (g_failures == 0) {
        std::printf("mode transition tests: ALL PASSED\n");
        return 0;
    }
    std::printf("mode transition tests: %d failure(s)\n", g_failures);
    return 1;
}
