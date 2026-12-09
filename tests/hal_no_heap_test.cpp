// 实时线程零堆分配验证：用链接器 --wrap 拦截 malloc/calloc/realloc 与 operator new，
// 在实时循环运行期间统计分配次数，要求为 0。
// 统计窗口只覆盖循环运行期：线程创建等启动期一次性开销不计入。
#include "hal/arm_hal.hpp"
#include "hal/realman_joint_driver.hpp"
#include "realman_loopback_transport.hpp"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <memory>
#include <thread>
#include <vector>

namespace {

// 是否处于统计窗口内。
std::atomic<bool> g_armed{false};
// 统计窗口内的堆分配次数。
std::atomic<uint64_t> g_allocations{0};

// 功能：记录一次堆分配（仅统计窗口内有效）。
// 输入：无。输出：无。
void countAllocation() {
    if (g_armed.load(std::memory_order_relaxed)) {
        g_allocations.fetch_add(1, std::memory_order_relaxed);
    }
}

}  // namespace

extern "C" {

void* __real_malloc(size_t size);
void* __wrap_malloc(size_t size) {
    countAllocation();
    return __real_malloc(size);
}

void* __real_calloc(size_t count, size_t size);
void* __wrap_calloc(size_t count, size_t size) {
    countAllocation();
    return __real_calloc(count, size);
}

void* __real_realloc(void* ptr, size_t size);
void* __wrap_realloc(void* ptr, size_t size) {
    countAllocation();
    return __real_realloc(ptr, size);
}

void* __real__Znwy(size_t size);
void* __wrap__Znwy(size_t size) {
    countAllocation();
    return __real__Znwy(size);
}

void* __real__Znay(size_t size);
void* __wrap__Znay(size_t size) {
    countAllocation();
    return __real__Znay(size);
}

}  // extern "C"

namespace {

using arm_hal::ArmHal;
using arm_hal::ArmHalConfig;
using arm_hal::ControlMode;
using arm_hal::DriverStatus;
using arm_hal::IJointDriver;
using arm_hal::JointCommand;
using arm_hal::JointState;
using arm_hal::RealManJointConfig;
using arm_hal::RealManJointDriver;
using hal_test::RealManLoopbackTransport;

// 周期控制回调：每拍让全部关节跟踪 0.1 rad 目标位置。
// 输入：user - 未使用；states - 各关节状态；commands - 待填写指令；count - 关节数。输出：无。
void positionCallback(void* user, const JointState* states, JointCommand* commands, size_t count) {
    (void)user;
    (void)states;
    for (size_t i = 0; i < count; ++i) {
        commands[i].mode = ControlMode::Position;
        commands[i].position = 0.1;
        commands[i].valid = true;
    }
}

}  // namespace

// 功能：验证实时循环运行期间不发生堆分配。
// 输入：无。输出：零分配且循环正常推进返回 0；否则返回 1。
int main() {
    constexpr size_t kJointCount = 4;
    std::vector<uint8_t> ids;
    for (uint8_t id = 1; id <= kJointCount; ++id) {
        ids.push_back(id);
    }
    RealManLoopbackTransport transport(ids);

    std::vector<std::unique_ptr<RealManJointDriver>> storage;
    IJointDriver* drivers[kJointCount] = {};
    for (size_t i = 0; i < kJointCount; ++i) {
        RealManJointConfig config;
        config.joint_id = static_cast<uint8_t>(i + 1);
        config.torque_constant = 0.5;
        config.reply_timeout_us = 5000;
        storage.emplace_back(std::make_unique<RealManJointDriver>(transport, config));
        drivers[i] = storage.back().get();
    }

    ArmHalConfig config;
    config.period_s = 0.001;
    ArmHal hal(config, drivers, kJointCount);
    if (hal.initializeAll() != DriverStatus::Ok || hal.enableAll() != DriverStatus::Ok) {
        std::printf("HAL 初始化或使能失败\n");
        return 1;
    }
    if (!hal.start(&positionCallback, nullptr)) {
        std::printf("实时循环启动失败\n");
        return 1;
    }

    // 先跑 50 ms 让实时线程完成启动期的一次性初始化，再打开统计窗口。
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    g_allocations.store(0, std::memory_order_relaxed);
    g_armed.store(true, std::memory_order_relaxed);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    g_armed.store(false, std::memory_order_relaxed);

    const uint64_t allocations = g_allocations.load(std::memory_order_relaxed);
    const arm_hal::RealtimeLoop::Stats stats = hal.stats();
    hal.stop();

    std::printf("统计窗口内周期数 %llu，堆分配次数 %llu，最大单拍耗时 %.1f us\n",
                static_cast<unsigned long long>(stats.cycle_count),
                static_cast<unsigned long long>(allocations), stats.max_exec_ns / 1000.0);

    const bool ok = allocations == 0 && stats.cycle_count > 200 && !hal.safetyTripped();
    std::printf("%s\n", ok ? "实时循环零堆分配验证通过" : "实时循环零堆分配验证失败");
    return ok ? 0 : 1;
}
