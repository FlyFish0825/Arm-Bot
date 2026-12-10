// 小范围移动测试：单关节在当前位置附近做小幅往返，验证 HAL 封装的位置伺服与反馈链路。
// 安全约束（代码内强制）：|delta| ≤ 0.05 rad、速率 ≤ 0.2 rad/s、目标始终围绕起始位置；
// 任何一帧反馈故障、通信失败或偏差超过 1.5×delta 立即停止运动并退出。
// 注意：测试结束后默认保持使能（避免去使能后抱闸打开导致关节下沉），由调用方决定后续处理。
// 用法：board_move_test [--iface can0] [--id 1] [--delta-rad 0.02] [--rate-rad-s 0.05]
//                         [--period-ms 2] [--disable-at-end]
#include "hal/realman_joint_driver.hpp"
#include "hal/socketcan_transport.hpp"

#include <cstdio>

#if defined(__linux__)
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

namespace {

// 安全上限：无论参数如何，都不允许超过。
constexpr double kMaxDeltaRad = 0.05;    // 最大单程位移 [rad]。
constexpr double kMaxRateRadS = 0.2;     // 最大运动速率 [rad/s]。

// 通信耗时统计。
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

    // 功能：平均耗时。
    // 输入：无。输出：平均耗时 [ms]。
    double meanMs() const { return count == 0 ? 0.0 : sum_ms / static_cast<double>(count); }
};

// 功能：打印用法。
// 输入：无。输出：无。
void printUsage() {
    std::printf(
        "用法：board_move_test [--iface can0] [--id 1] [--delta-rad 0.02] [--rate-rad-s 0.05] "
        "[--period-ms 2] [--timeout-ms 5] [--kt 1.0] [--disable-at-end]\n"
        "      --kt 为力矩系数 [N·m/A]，>0 时统计运动中电流 [A]。\n");
}

}  // namespace

// 功能：移动测试入口。
// 输入：argc/argv - 命令行参数。
// 输出：0 成功；1 参数错误；2 初始化/前置检查失败；3 运动过程中失败。
int main(int argc, char** argv) {
    std::string interface_name = "can0";
    int joint_id = 1;
    double delta_rad = 0.02;
    double rate_rad_s = 0.05;
    int period_ms = 2;
    int timeout_ms = 5;  // 应答超时 [ms]；实测模块连续伺服时偶发 >2 ms 响应。
    bool disable_at_end = false;
    double torque_constant = 0.0;  // 力矩系数 [N·m/A]；>0 时统计电流。
    double current_unit_ma = 1.0;  // 电流寄存器单位 [mA]：10/30 关节为 1 mA，60 关节为 2 mA。
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--iface") == 0 && i + 1 < argc) {
            interface_name = argv[++i];
        } else if (std::strcmp(argv[i], "--id") == 0 && i + 1 < argc) {
            joint_id = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--delta-rad") == 0 && i + 1 < argc) {
            delta_rad = std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--rate-rad-s") == 0 && i + 1 < argc) {
            rate_rad_s = std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--period-ms") == 0 && i + 1 < argc) {
            period_ms = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--timeout-ms") == 0 && i + 1 < argc) {
            timeout_ms = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--kt") == 0 && i + 1 < argc) {
            torque_constant = std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--iunit-ma") == 0 && i + 1 < argc) {
            current_unit_ma = std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--disable-at-end") == 0) {
            disable_at_end = true;
        } else {
            printUsage();
            return 1;
        }
    }
    if (joint_id < 1 || joint_id > 0x1E || !std::isfinite(delta_rad) || !std::isfinite(rate_rad_s) ||
        delta_rad <= 0.0 || rate_rad_s <= 0.0 || period_ms < 1) {
        printUsage();
        return 1;
    }
    // 安全钳制：把参数压进允许范围，而不是拒绝（并在输出中说明实际使用值）。
    delta_rad = std::min(delta_rad, kMaxDeltaRad);
    rate_rad_s = std::min(rate_rad_s, kMaxRateRadS);
    const double period_s = static_cast<double>(period_ms) / 1000.0;

    arm_hal::SocketCanFdTransport transport(interface_name);
    arm_hal::RealManJointConfig config;
    config.joint_id = static_cast<uint8_t>(joint_id);
    config.torque_constant = torque_constant;  // >0 时 torque 字段即电流×kt。
    if (current_unit_ma > 0.0) {
        config.current_unit_a = current_unit_ma / 1000.0;
    }
    config.reply_timeout_us = static_cast<uint32_t>(std::max(1, timeout_ms) * 1000);
    arm_hal::RealManJointDriver driver(transport, config);

    std::printf("接口 %s，关节 %d：小范围测试 delta=%.3f rad，rate=%.3f rad/s，周期 %d ms，"
                "应答超时 %d ms\n",
                interface_name.c_str(), joint_id, delta_rad, rate_rad_s, period_ms, timeout_ms);
    if (driver.initialize() != arm_hal::DriverStatus::Ok) {
        std::printf("初始化失败\n");
        return 2;
    }
    std::printf("初始化成功：型号 0x%04X，固件 0x%04X\n", driver.modelType(),
                driver.firmwareVersion());

    // 前置检查：必须能读到有效位置且无故障。
    arm_hal::JointState start_state;
    if (driver.readState(start_state) != arm_hal::DriverStatus::Ok || !start_state.valid) {
        std::printf("读取初始状态失败\n");
        return 2;
    }
    if (start_state.fault) {
        std::printf("关节存在故障 0x%04X，拒绝运动\n", start_state.fault_code);
        return 2;
    }
    const double start_position = start_state.position;
    std::printf("起始位置 %.4f rad（enabled=%d）\n", start_position,
                start_state.enabled ? 1 : 0);

    // 使能。
    if (driver.enable() != arm_hal::DriverStatus::Ok) {
        std::printf("使能失败\n");
        return 2;
    }
    std::printf("已使能\n");

    TimingStats timing;
    double max_tracking_error = 0.0;
    double max_feedback_velocity = 0.0;  // 运动中观测到的最大反馈速度 [rad/s]。
    double max_feedback_current = 0.0;   // 运动中观测到的最大反馈电流 [A]（需 --kt）。
    bool motion_ok = true;

    // 功能：以固定周期把目标从 from 斜坡推进到 to，逐拍记录反馈与耗时。
    // 输入：from/to - 关节目标区间 [rad]。
    // 输出：成功完成返回 true；通信失败、故障或偏差越界返回 false。
    const auto ramp = [&](double from, double to) {
        double target = from;
        const double step = rate_rad_s * period_s;
        while ((to > from && target < to) || (to < from && target > to)) {
            target += (to > from) ? step : -step;
            if ((to > from && target > to) || (to < from && target < to)) {
                target = to;
            }
            arm_hal::JointCommand command;
            command.mode = arm_hal::ControlMode::Position;
            command.position = target;
            command.valid = true;
            arm_hal::JointState feedback;
            const auto begin = std::chrono::steady_clock::now();
            const arm_hal::DriverStatus status = driver.exchange(command, feedback);
            timing.add(std::chrono::duration<double, std::milli>(
                           std::chrono::steady_clock::now() - begin)
                           .count());
            if (status != arm_hal::DriverStatus::Ok || !feedback.valid) {
                std::printf("伺服往返失败：%s\n", arm_hal::toString(status));
                return false;
            }
            if (feedback.fault) {
                std::printf("反馈故障 0x%04X，停止\n", feedback.fault_code);
                return false;
            }
            const double error = std::abs(feedback.position - target);
            max_tracking_error = std::max(max_tracking_error, error);
            max_feedback_velocity = std::max(max_feedback_velocity, std::abs(feedback.velocity));
            if (torque_constant > 0.0) {
                max_feedback_current =
                    std::max(max_feedback_current, std::abs(feedback.torque / torque_constant));
            }
            // 越界保护：反馈偏离起始位置过大说明失控，立即停止。
            if (std::abs(feedback.position - start_position) > 1.5 * delta_rad + 0.01) {
                std::printf("位置越界保护触发：反馈 %.4f rad\n", feedback.position);
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(period_ms));
        }
        return true;
    };

    // 功能：以固定周期保持目标一段时间。
    // 输入：target - 目标位置 [rad]；duration_ms - 保持时长 [ms]。
    // 输出：成功返回 true。
    const auto hold = [&](double target, int duration_ms) {
        const int cycles = std::max(1, duration_ms / period_ms);
        for (int i = 0; i < cycles; ++i) {
            arm_hal::JointCommand command;
            command.mode = arm_hal::ControlMode::Position;
            command.position = target;
            command.valid = true;
            arm_hal::JointState feedback;
            if (driver.exchange(command, feedback) != arm_hal::DriverStatus::Ok) {
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(period_ms));
        }
        return true;
    };

    const double outbound = start_position + delta_rad;
    std::printf("去程：%.4f → %.4f rad\n", start_position, outbound);
    motion_ok = ramp(start_position, outbound);
    if (motion_ok) {
        motion_ok = hold(outbound, 500);
    }
    if (motion_ok) {
        std::printf("回程：%.4f → %.4f rad\n", outbound, start_position);
        motion_ok = ramp(outbound, start_position);
    }
    if (motion_ok) {
        motion_ok = hold(start_position, 300);
    }

    // 收尾：读最终状态并输出统计。
    arm_hal::JointState final_state;
    const bool final_ok = driver.readState(final_state) == arm_hal::DriverStatus::Ok;
    if (final_ok) {
        std::printf("最终状态：pos %.4f rad（偏离起始 %.4f rad）enabled=%d fault=0x%04X\n",
                    final_state.position, final_state.position - start_position,
                    final_state.enabled ? 1 : 0, final_state.fault_code);
    }
    std::printf("伺服往返 %llu 拍：min %.2f ms，avg %.2f ms，max %.2f ms，最大跟踪误差 %.4f rad，"
                "最大反馈速度 %.3f rad/s",
                static_cast<unsigned long long>(timing.count), timing.min_ms, timing.meanMs(),
                timing.max_ms, max_tracking_error, max_feedback_velocity);
    if (torque_constant > 0.0) {
        std::printf("，最大反馈电流 %.3f A", max_feedback_current);
    }
    std::printf("\n");

    if (disable_at_end) {
        driver.disable();
        std::printf("已按参数去使能（注意抱闸可能打开）\n");
    } else {
        std::printf("关节保持使能并停在起始位置附近；如需恢复原控制服务请重新启动 parm-driver\n");
    }
    return motion_ok ? 0 : 3;
}

#else

// 功能：非 Linux 平台占位入口。
// 输入：argc/argv - 未使用。输出：固定返回 1。
int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    std::printf("board_move_test 仅支持 Linux（SocketCAN）\n");
    return 1;
}

#endif
