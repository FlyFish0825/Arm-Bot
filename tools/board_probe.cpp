// 板上只读探针：通过 SocketCAN 打开单个睿尔曼关节，初始化并周期性读取状态。
// 明确不做：不使能、不发伺服指令、不修改任何参数（仅协议要求的 IAP 标志清零）。
// 同时统计初始化与每次读取的通信耗时，用于评估底层通信封装的实际性能。
// 用法：board_probe [--iface can0] [--id 1] [--count 10] [--interval-ms 50]
#include "hal/realman_joint_driver.hpp"
#include "hal/socketcan_transport.hpp"

#include <cstdio>

#if defined(__linux__)
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

namespace {

// 功能：打印用法。
// 输入：无。输出：无。
void printUsage() {
    std::printf(
        "用法：board_probe [--iface can0] [--id 1] [--count 10] [--interval-ms 50] [--kt 1.0]\n"
        "      --kt 为力矩系数 [N·m/A]，>0 时额外显示电流 [A]（电流 = torque / kt）。\n");
}

// 通信耗时统计：最小/平均/最大。
struct TimingStats {
    double min_ms = 1.0e9;  // 最小耗时 [ms]。
    double max_ms = 0.0;    // 最大耗时 [ms]。
    double sum_ms = 0.0;    // 累计耗时 [ms]。
    uint64_t count = 0;     // 样本数。

    // 功能：记录一次耗时样本。
    // 输入：elapsed_ms - 本次耗时 [ms]。输出：无。
    void add(double elapsed_ms) {
        min_ms = std::min(min_ms, elapsed_ms);
        max_ms = std::max(max_ms, elapsed_ms);
        sum_ms += elapsed_ms;
        ++count;
    }

    // 功能：计算平均耗时。
    // 输入：无。输出：平均耗时 [ms]；无样本时返回 0。
    double meanMs() const { return count == 0 ? 0.0 : sum_ms / static_cast<double>(count); }
};

// 功能：以毫秒测量一段可调用体。
// 输入：callable - 待测操作。输出：耗时 [ms]。
template <typename Callable>
double measureMs(Callable&& callable) {
    const auto start = std::chrono::steady_clock::now();
    callable();
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start)
        .count();
}

}  // namespace

// 功能：探针入口：解析参数、初始化单关节并读取多次状态，输出耗时统计。
// 输入：argc/argv - 命令行参数。输出：0 全部读取成功；1 参数错误；2 初始化失败；3 部分读取失败。
int main(int argc, char** argv) {
    std::string interface_name = "can0";
    int joint_id = 1;
    int count = 10;
    int interval_ms = 50;
    double torque_constant = 0.0;  // 力矩系数 [N·m/A]；>0 时额外显示电流 [A]。
    double current_unit_ma = 1.0;  // 电流寄存器单位 [mA]：10/30 关节为 1 mA，60 关节为 2 mA。
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--iface") == 0 && i + 1 < argc) {
            interface_name = argv[++i];
        } else if (std::strcmp(argv[i], "--id") == 0 && i + 1 < argc) {
            joint_id = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--count") == 0 && i + 1 < argc) {
            count = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--interval-ms") == 0 && i + 1 < argc) {
            interval_ms = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--kt") == 0 && i + 1 < argc) {
            torque_constant = std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--iunit-ma") == 0 && i + 1 < argc) {
            current_unit_ma = std::atof(argv[++i]);
        } else {
            printUsage();
            return 1;
        }
    }
    if (joint_id < 1 || joint_id > 0x1E || count <= 0 || interval_ms < 0) {
        printUsage();
        return 1;
    }

    arm_hal::SocketCanFdTransport transport(interface_name);
    arm_hal::RealManJointConfig config;
    config.joint_id = static_cast<uint8_t>(joint_id);
    config.torque_constant = torque_constant;  // >0 时 torque 字段即电流×kt，可反算电流。
    if (current_unit_ma > 0.0) {
        config.current_unit_a = current_unit_ma / 1000.0;
    }
    config.reply_timeout_us = 2000;  // 总线可能忙碌，探针放宽到 2 ms。
    arm_hal::RealManJointDriver driver(transport, config);

    std::printf("接口 %s，关节 ID %d，只读模式（不使能、不发运动指令）\n", interface_name.c_str(),
                joint_id);

    double init_ms = 0.0;
    arm_hal::DriverStatus init = arm_hal::DriverStatus::Ok;
    init_ms = measureMs([&] { init = driver.initialize(); });
    if (init != arm_hal::DriverStatus::Ok) {
        std::printf("初始化失败：%s（耗时 %.2f ms）\n", arm_hal::toString(init), init_ms);
        return 2;
    }
    std::printf("初始化成功：型号 0x%04X，固件 0x%04X，耗时 %.2f ms\n", driver.modelType(),
                driver.firmwareVersion(), init_ms);

    TimingStats timing;
    int ok_count = 0;
    for (int i = 0; i < count; ++i) {
        arm_hal::JointState state;
        arm_hal::DriverStatus status = arm_hal::DriverStatus::Ok;
        const double elapsed_ms = measureMs([&] { status = driver.readState(state); });
        timing.add(elapsed_ms);
        if (status == arm_hal::DriverStatus::Ok) {
            ++ok_count;
            if (torque_constant > 0.0) {
                std::printf("[%03d] %.2f ms  pos %8.4f rad  vel %7.3f rad/s  cur %7.3f A  "
                            "temp %5.1f C  volt %5.1f V  enabled %d  fault 0x%04X\n",
                            i, elapsed_ms, state.position, state.velocity,
                            state.torque / torque_constant, state.temperature, state.voltage,
                            state.enabled ? 1 : 0, state.fault_code);
            } else {
                std::printf("[%03d] %.2f ms  pos %8.4f rad  vel %7.3f rad/s  temp %5.1f C  "
                            "volt %5.1f V  enabled %d  fault 0x%04X\n",
                            i, elapsed_ms, state.position, state.velocity, state.temperature,
                            state.voltage, state.enabled ? 1 : 0, state.fault_code);
            }
        } else {
            std::printf("[%03d] %.2f ms  读取失败：%s\n", i, elapsed_ms,
                        arm_hal::toString(status));
        }
        if (interval_ms > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(interval_ms));
        }
    }

    uint16_t fault = 0;
    if (driver.readFault(fault) == arm_hal::DriverStatus::Ok) {
        std::printf("最终故障码 0x%04X\n", fault);
    }
    std::printf("读取统计：成功 %d/%d，min %.2f ms，avg %.2f ms，max %.2f ms\n", ok_count, count,
                timing.min_ms, timing.meanMs(), timing.max_ms);
    return ok_count == count ? 0 : 3;
}

#else

// 功能：非 Linux 平台占位入口。
// 输入：argc/argv - 未使用。输出：固定返回 1。
int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    std::printf("board_probe 仅支持 Linux（SocketCAN）\n");
    return 1;
}

#endif
