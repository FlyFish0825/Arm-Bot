// 固定周期实时调度器：把一个无状态回调按固定周期反复执行，并统计抖动与超时。
// 实时性约定：调度线程在启动后不再分配堆内存、不加锁；回调函数同样不得分配堆内存或阻塞。
// 时间基准统一为单调时钟（steady clock），不受系统时间调整影响。
#pragma once

#include <atomic>
#include <cstdint>
#include <thread>

namespace arm_hal {

// 固定周期实时循环：每拍调用一次用户回调，并记录周期抖动与执行耗时。
class RealtimeLoop {
public:
    // 实时循环配置参数。
    struct Config {
        double period_s = 0.001;         // 控制周期 [s]，须 > 0（1 kHz 对应 0.001）。
        int thread_priority = 0;         // 实时线程优先级；<= 0 表示不调整（Windows 下 > 0 即提到 TIME_CRITICAL）。
        bool elevate_process_priority = false;  // Windows 下是否把进程优先级类提升到 HIGH。
        uint64_t spin_margin_ns = 50000; // 距离周期起点不足该余量时改为自旋等待 [ns]，用于压缩睡眠唤醒抖动。
        int cpu_affinity = -1;           // Linux：绑定的 CPU 核编号；-1 表示不绑定。
    };

    // 运行统计快照：由非实时线程读取，用于实时性评估与在线监测。
    struct Stats {
        uint64_t cycle_count = 0;    // 已执行的控制周期数。
        uint64_t overrun_count = 0;  // 回调执行超出周期预算的次数。
        uint64_t max_period_ns = 0;  // 相邻两拍起点间隔的最大值 [ns]。
        uint64_t min_period_ns = 0;  // 相邻两拍起点间隔的最小值 [ns]。
        uint64_t max_exec_ns = 0;    // 单拍回调执行耗时的最大值 [ns]。
        uint64_t total_exec_ns = 0;  // 单拍回调执行耗时累计值 [ns]，用于求平均。
    };

    // 单拍回调签名：user 为 start() 传入的上下文指针，回调内不得分配堆内存、不得阻塞。
    using Step = void (*)(void* user);

    // 功能：构造调度器并校验周期参数；线程在 start() 时才创建。
    // 输入：config - 周期、优先级与自旋余量配置。
    // 输出：未运行的调度器实例；周期 <= 0 或非有限时周期被钳制为 1 ms。
    explicit RealtimeLoop(const Config& config);

    // 功能：析构调度器；若仍在运行则先停止并等待线程退出。
    // 输入：无。输出：无。
    ~RealtimeLoop();

    // 功能：启动实时线程，按固定周期反复调用 step(user)。
    // 输入：step - 单拍回调（不得为空）；user - 回调上下文指针（可为空）。
    // 输出：成功启动返回 true；回调为空或已在运行时返回 false。
    bool start(Step step, void* user);

    // 功能：请求停止并等待实时线程退出；可从非实时线程重复调用。
    // 输入：无。输出：无。
    void stop();

    // 功能：查询循环是否正在运行。
    // 输入：无。输出：运行中返回 true。
    bool running() const;

    // 功能：运行时修改控制周期，下一拍生效。
    // 输入：period_s - 新周期 [s]，须为有限正数且不小于 100 us。
    // 输出：设置成功返回 true；参数非法返回 false（保持原周期）。
    // 说明：可从任意线程调用；新周期从当前拍起点重新对齐，不产生追赶突发。
    bool setPeriod(double period_s);

    // 功能：查询当前控制周期。
    // 输入：无。输出：周期 [s]。
    double period() const;

    // 功能：读取当前统计快照（无锁，可在任意线程随时调用）。
    // 输入：无。输出：统计快照副本。
    Stats stats() const;

    // 功能：清零全部统计量，便于分阶段评估实时性。
    // 输入：无。输出：无。
    void resetStats();

private:
    // 功能：实时线程主循环：等待周期起点、调用回调、统计并推进下一拍。
    // 输入：无。输出：无。
    void run();

    // 功能：按配置提升当前线程（必要时含进程）的调度优先级。
    // 输入：无。输出：无；失败时静默保持默认优先级。
    void applyThreadPriority();

    // 功能：睡眠到指定时刻；Windows 下优先使用高精度可等待定时器，其他平台用 sleep_until。
    // 输入：target_ns - 目标时刻 [ns]（单调时钟）。输出：无；提前返回时由调用方自旋补齐。
    void sleepUntilNs(uint64_t target_ns);

    Config config_;                          // 循环配置（构造后不再修改）。
    std::atomic<uint64_t> period_ns_{1000000};  // 控制周期 [ns]；运行时可改，实时线程每拍读取。
    Step step_ = nullptr;                    // 单拍回调。
    void* user_ = nullptr;                   // 回调上下文。
    std::thread thread_;                     // 实时线程句柄。
    void* wait_timer_ = nullptr;             // Windows 高精度可等待定时器句柄（仅实时线程使用）。
    std::atomic<bool> running_{false};       // 线程是否正在运行。
    std::atomic<bool> stop_requested_{false};  // 停止请求标志。

    // 统计量全部用原子变量，实时线程只做无锁更新。
    std::atomic<uint64_t> cycle_count_{0};
    std::atomic<uint64_t> overrun_count_{0};
    std::atomic<uint64_t> max_period_ns_{0};
    std::atomic<uint64_t> min_period_ns_{UINT64_MAX};  // 尚无周期数据时保持最大值，读取时换算为 0。
    std::atomic<uint64_t> max_exec_ns_{0};
    std::atomic<uint64_t> total_exec_ns_{0};
};

}  // namespace arm_hal
