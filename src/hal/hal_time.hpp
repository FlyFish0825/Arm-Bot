// HAL 共用的单调时钟工具：统一时间戳与周期调度的时基。
// 全部使用 steady_clock，保证时间戳不受系统时间调整影响。
#pragma once

#include <chrono>
#include <cstdint>

namespace arm_hal {

// 功能：读取单调时钟当前时刻。
// 输入：无。输出：自进程启动以来的纳秒数，可直接做差得到时间间隔。
inline uint64_t steadyNowNs() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     std::chrono::steady_clock::now().time_since_epoch())
                                     .count());
}

// 功能：把纳秒时间戳换算成单调时钟时间点，供 sleep_until 使用。
// 输入：timestamp_ns - 单调时钟纳秒时间戳。输出：对应的 steady_clock 时间点。
inline std::chrono::steady_clock::time_point steadyTimePoint(uint64_t timestamp_ns) {
    return std::chrono::steady_clock::time_point(std::chrono::nanoseconds(timestamp_ns));
}

}  // namespace arm_hal
