// 固定周期实时调度器实现：周期等待、抖动统计与线程优先级提升。
#include "hal/realtime_loop.hpp"

#include "hal/hal_time.hpp"

#include <algorithm>
#include <cmath>

#if defined(_WIN32)
#include <windows.h>
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif
#elif defined(__linux__)
#include <pthread.h>
#include <sched.h>
#endif

namespace arm_hal {

namespace {

// 允许的最小控制周期 [ns]：100 us（10 kHz），防止误设成过小周期把 CPU 打满。
constexpr uint64_t kMinPeriodNs = 100000ULL;

// 功能：无锁更新原子最大值。
// 输入：target - 原子变量；value - 本次观测值。输出：无。
void updateMax(std::atomic<uint64_t>& target, uint64_t value) {
    uint64_t current = target.load(std::memory_order_relaxed);
    while (value > current &&
           !target.compare_exchange_weak(current, value, std::memory_order_relaxed)) {
    }
}

// 功能：无锁更新原子最小值。
// 输入：target - 原子变量；value - 本次观测值。输出：无。
void updateMin(std::atomic<uint64_t>& target, uint64_t value) {
    uint64_t current = target.load(std::memory_order_relaxed);
    while (value < current &&
           !target.compare_exchange_weak(current, value, std::memory_order_relaxed)) {
    }
}

}  // namespace

// 功能：构造调度器并把周期换算成纳秒；非法周期回退到 1 ms。
// 输入：config - 循环配置。输出：未运行的调度器实例。
RealtimeLoop::RealtimeLoop(const Config& config) : config_(config) {
    double period_s = config.period_s;
    if (!std::isfinite(period_s) || period_s <= 0.0) {
        period_s = 0.001;
    }
    uint64_t ns = static_cast<uint64_t>(period_s * 1.0e9);
    if (ns < kMinPeriodNs) {
        ns = kMinPeriodNs;
    }
    period_ns_.store(ns, std::memory_order_release);
    min_period_ns_.store(UINT64_MAX, std::memory_order_relaxed);
}

// 功能：析构调度器；若仍在运行则先停止并等待线程退出。
// 输入：无。输出：无。
RealtimeLoop::~RealtimeLoop() {
    stop();
}

// 功能：启动实时线程，按固定周期反复调用 step(user)。
// 输入：step - 单拍回调；user - 回调上下文指针。
// 输出：成功返回 true；回调为空、已在运行或线程创建失败返回 false。
bool RealtimeLoop::start(Step step, void* user) {
    if (step == nullptr || running_.load(std::memory_order_acquire)) {
        return false;
    }
    step_ = step;
    user_ = user;
    stop_requested_.store(false, std::memory_order_release);
    running_.store(true, std::memory_order_release);
    try {
        thread_ = std::thread(&RealtimeLoop::run, this);
    } catch (...) {
        // 线程创建失败（例如系统资源不足）时恢复未运行状态，由调用方决定是否重试。
        running_.store(false, std::memory_order_release);
        return false;
    }
    return true;
}

// 功能：请求停止并等待实时线程退出；可在非实时线程重复调用。
// 输入：无。输出：无。
void RealtimeLoop::stop() {
    stop_requested_.store(true, std::memory_order_release);
    if (thread_.joinable() && thread_.get_id() != std::this_thread::get_id()) {
        thread_.join();
    }
    running_.store(false, std::memory_order_release);
}

// 功能：查询循环是否正在运行。
// 输入：无。输出：运行中返回 true。
bool RealtimeLoop::running() const {
    return running_.load(std::memory_order_acquire);
}

// 功能：运行时修改控制周期，下一拍生效。
// 输入：period_s - 新周期 [s]，须为有限正数；小于 100 us 时按 100 us 处理。
// 输出：设置成功返回 true；参数非法（非有限或 <= 0）返回 false 并保持原周期。
bool RealtimeLoop::setPeriod(double period_s) {
    if (!std::isfinite(period_s) || period_s <= 0.0) {
        return false;
    }
    uint64_t ns = static_cast<uint64_t>(period_s * 1.0e9);
    if (ns < kMinPeriodNs) {
        ns = kMinPeriodNs;
    }
    period_ns_.store(ns, std::memory_order_release);
    return true;
}

// 功能：查询当前控制周期。
// 输入：无。输出：周期 [s]。
double RealtimeLoop::period() const {
    return static_cast<double>(period_ns_.load(std::memory_order_acquire)) * 1.0e-9;
}

// 功能：读取当前统计快照（无锁，可在任意线程随时调用）。
// 输入：无。输出：统计快照副本；尚无周期数据时最小周期为 0。
RealtimeLoop::Stats RealtimeLoop::stats() const {
    Stats snapshot;
    snapshot.cycle_count = cycle_count_.load(std::memory_order_relaxed);
    snapshot.overrun_count = overrun_count_.load(std::memory_order_relaxed);
    snapshot.max_period_ns = max_period_ns_.load(std::memory_order_relaxed);
    const uint64_t min_period = min_period_ns_.load(std::memory_order_relaxed);
    snapshot.min_period_ns = (min_period == UINT64_MAX) ? 0 : min_period;
    snapshot.max_exec_ns = max_exec_ns_.load(std::memory_order_relaxed);
    snapshot.total_exec_ns = total_exec_ns_.load(std::memory_order_relaxed);
    return snapshot;
}

// 功能：清零全部统计量，便于分阶段评估实时性。
// 输入：无。输出：无。
void RealtimeLoop::resetStats() {
    cycle_count_.store(0, std::memory_order_relaxed);
    overrun_count_.store(0, std::memory_order_relaxed);
    max_period_ns_.store(0, std::memory_order_relaxed);
    min_period_ns_.store(UINT64_MAX, std::memory_order_relaxed);
    max_exec_ns_.store(0, std::memory_order_relaxed);
    total_exec_ns_.store(0, std::memory_order_relaxed);
}

// 功能：实时线程主循环：等待周期起点、调用回调、统计并推进下一拍。
// 输入：无。输出：无。
void RealtimeLoop::run() {
    applyThreadPriority();

#if defined(_WIN32)
    // 默认定时器粒度约 15.6 ms，会把 1 kHz 周期拖成十几毫秒；高精度可等待定时器可降到亚毫秒。
    // 句柄在进入循环前创建一次，循环内不再分配任何资源。
    wait_timer_ = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
                                         TIMER_ALL_ACCESS);
#endif

    uint64_t current_period = period_ns_.load(std::memory_order_acquire);  // 本拍使用的周期 [ns]。
    uint64_t next_deadline = steadyNowNs() + current_period;  // 下一拍的计划起点 [ns]。
    uint64_t last_start = 0;                              // 上一拍实际起点 [ns]。
    bool has_last_start = false;                          // 是否已有上一拍起点可做差。

    while (!stop_requested_.load(std::memory_order_relaxed)) {
        // 先睡眠到截止前的自旋余量，再自旋到周期起点，压缩系统唤醒带来的抖动。
        const uint64_t spin_start =
            next_deadline > config_.spin_margin_ns ? next_deadline - config_.spin_margin_ns : 0;
        sleepUntilNs(spin_start);
        while (steadyNowNs() < next_deadline) {
            // 自旋等待剩余的几十微秒；此处不主动让出时间片，避免被低优先级任务抢占。
        }

        const uint64_t start = steadyNowNs();
        step_(user_);
        const uint64_t end = steadyNowNs();

        // 相邻两拍起点的间隔反映周期抖动；执行耗时反映单拍计算与通信开销。
        if (has_last_start) {
            const uint64_t period = start - last_start;
            updateMax(max_period_ns_, period);
            updateMin(min_period_ns_, period);
        } else {
            has_last_start = true;
        }
        last_start = start;

        const uint64_t exec_ns = end - start;
        updateMax(max_exec_ns_, exec_ns);
        total_exec_ns_.fetch_add(exec_ns, std::memory_order_relaxed);
        cycle_count_.fetch_add(1, std::memory_order_relaxed);

        // 周期可能在运行中被修改：新周期从本拍起点重新对齐，避免追赶突发。
        const uint64_t new_period = period_ns_.load(std::memory_order_acquire);
        if (new_period != current_period) {
            current_period = new_period;
            next_deadline = start + current_period;
            continue;
        }

        // 下一拍按绝对时间栅格推进；一旦超时则从本拍结束时刻重新对齐。
        next_deadline += current_period;
        if (end > next_deadline) {
            // 本拍结束时刻已经晚于下一拍计划起点：记一次超时。
            overrun_count_.fetch_add(1, std::memory_order_relaxed);
            // 任何超时都不补拍：丢弃已经错过的时隙，从当前时刻重新建立节拍，
            // 避免连续补拍把 CPU 拖满（追拍风暴会饿死 SSH 等系统线程）。
            next_deadline = end + current_period;
        }
    }

#if defined(_WIN32)
    if (wait_timer_ != nullptr) {
        CloseHandle(static_cast<HANDLE>(wait_timer_));
        wait_timer_ = nullptr;
    }
#endif
}

// 功能：按配置提升当前线程（必要时含进程）的调度优先级。
// 输入：无。输出：无；系统拒绝提权时静默保持默认优先级。
void RealtimeLoop::applyThreadPriority() {
#if defined(_WIN32)
    if (config_.elevate_process_priority) {
        SetPriorityClass(GetCurrentProcess(), HIGH_PRIORITY_CLASS);
    }
    if (config_.thread_priority > 0) {
        SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
    }
#elif defined(__linux__)
    if (config_.thread_priority > 0) {
        sched_param param{};
        param.sched_priority = config_.thread_priority;  // SCHED_FIFO 优先级，取值 1~99。
        pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
    }
    // 绑核：实时控制线程独占一个核，避免与上位机通信线程争抢。
    if (config_.cpu_affinity >= 0) {
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(config_.cpu_affinity, &set);
        pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
    }
#else
    // 其他平台暂不提权，仅按普通线程运行。
#endif
}

// 功能：睡眠到指定时刻；Windows 下优先使用高精度可等待定时器，其他平台用 sleep_until。
// 输入：target_ns - 目标时刻 [ns]（单调时钟）。输出：无；提前返回时由调用方自旋补齐。
void RealtimeLoop::sleepUntilNs(uint64_t target_ns) {
    const uint64_t now = steadyNowNs();
    if (target_ns <= now) {
        return;
    }
#if defined(_WIN32)
    if (wait_timer_ != nullptr) {
        // 相对定时，单位 100 ns；负值表示从当前时刻起算的相对等待时间。
        LARGE_INTEGER due;
        due.QuadPart = -static_cast<LONGLONG>((target_ns - now) / 100ULL);
        if (due.QuadPart == 0) {
            due.QuadPart = -1;
        }
        if (SetWaitableTimer(static_cast<HANDLE>(wait_timer_), &due, 0, nullptr, nullptr, FALSE)) {
            WaitForSingleObject(static_cast<HANDLE>(wait_timer_), INFINITE);
            return;
        }
    }
#endif
    std::this_thread::sleep_until(steadyTimePoint(target_ns));
}

}  // namespace arm_hal
