// 板端异步管线通信验证工具（500 Hz 量级）。
// 用途：验证“接收常开 + 拍起点取反馈 + 定时发帧”的通信架构，不经过 ABCP 服务。
// 支持两种模式：
//   query - 每拍发送状态查询帧（只读，不使能，完全安全）；
//   servo - 先读取当前位置并保持使能，每拍发送“当前位置”位置伺服帧（保持不动）。
// 指标：每拍新反馈比例、反馈年龄、往返延迟、发送节拍抖动、最长连续缺更。
// 仅 Linux（SocketCAN）；其他平台编译为占位入口。
#include "hal/hal_time.hpp"
#include "hal/realman_joint_driver.hpp"
#include "hal/socketcan_transport.hpp"

#include <cstdio>

#if defined(__linux__)
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#if defined(__linux__)
#include <pthread.h>
#include <sched.h>
#endif

namespace {

// 单关节统计。
struct JointStats {
    uint64_t sent = 0;                 // 发帧次数。
    uint64_t replies = 0;              // 收到反馈次数。
    uint64_t fresh_ticks = 0;          // 本拍有新反馈的拍数。
    uint64_t missing_streak = 0;       // 当前连续缺更拍数。
    uint64_t max_missing_streak = 0;   // 最长连续缺更拍数。
    std::vector<uint64_t> age_ns;      // 反馈年龄样本 [ns]（拍起点 - 收帧时刻）。
    std::vector<uint64_t> rtt_ns;      // 往返延迟样本 [ns]（收帧时刻 - 最近一次发帧时刻）。
    uint64_t pending_send_ns = 0;      // 最近一次尚未匹配应答的发帧时刻 [ns]。
    bool has_pending = false;          // 是否存在待匹配的发送。
};

// 功能：计算样本的 P99（最近秩法）。空样本返回 0。
uint64_t percentile99(std::vector<uint64_t>& samples) {
    if (samples.empty()) {
        return 0;
    }
    std::sort(samples.begin(), samples.end());
    const size_t index = static_cast<size_t>(std::ceil(0.99 * static_cast<double>(samples.size()))) - 1;
    return samples[std::min(index, samples.size() - 1)];
}

// 功能：按绝对时刻睡眠到 target_ns（单调时钟）。
void sleepUntil(uint64_t target_ns) {
    while (true) {
        const uint64_t now = arm_hal::steadyNowNs();
        if (now >= target_ns) {
            return;
        }
        const uint64_t remain = target_ns - now;
        std::this_thread::sleep_for(std::chrono::nanoseconds(std::min<uint64_t>(remain, 200000)));
    }
}

}  // namespace

// 功能：工具入口。
int main(int argc, char** argv) {
    std::string iface = "can0";
    int first_id = 1;
    int count = 7;
    int hz = 500;
    int seconds = 5;
    bool servo_mode = false;
    int stagger_us = 0;
    double kt = 0.0;
    double iunit_ma = 2.0;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--iface") == 0 && i + 1 < argc) {
            iface = argv[++i];
        } else if (std::strcmp(argv[i], "--first-id") == 0 && i + 1 < argc) {
            first_id = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--count") == 0 && i + 1 < argc) {
            count = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--hz") == 0 && i + 1 < argc) {
            hz = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--seconds") == 0 && i + 1 < argc) {
            seconds = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--servo") == 0) {
            servo_mode = true;
        } else if (std::strcmp(argv[i], "--stagger-us") == 0 && i + 1 < argc) {
            stagger_us = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--kt") == 0 && i + 1 < argc) {
            kt = std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--iunit-ma") == 0 && i + 1 < argc) {
            iunit_ma = std::atof(argv[++i]);
        } else {
            std::printf("用法：pipeline_test [--iface can0] [--first-id 1] [--count 7] [--hz 500] "
                        "[--seconds 5] [--servo] [--stagger-us 0] [--kt 0] [--iunit-ma 2]\n");
            return 1;
        }
    }
    if (hz < 1 || hz > 2000 || count < 1 || count > 14 || seconds < 1) {
        std::printf("参数越界\n");
        return 1;
    }

    // 主线程提升为实时优先级：发送节拍抖动是关键指标，必须排除普通调度的干扰。
    sched_param param{};
    param.sched_priority = 45;
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);

    arm_hal::SocketCanFdTransport transport(iface);
    if (!transport.open()) {
        std::printf("无法打开 %s\n", iface.c_str());
        return 2;
    }

    std::vector<std::unique_ptr<arm_hal::RealManJointDriver>> drivers;
    drivers.reserve(static_cast<size_t>(count));
    for (int i = 0; i < count; ++i) {
        arm_hal::RealManJointConfig config;
        config.joint_id = static_cast<uint8_t>(first_id + i);
        config.torque_constant = kt;
        config.current_unit_a = iunit_ma / 1000.0;
        config.reply_timeout_us = 3000;
        drivers.push_back(std::make_unique<arm_hal::RealManJointDriver>(transport, config));
    }

    std::vector<arm_hal::JointState> states(drivers.size());
    for (size_t i = 0; i < drivers.size(); ++i) {
        if (drivers[i]->initialize() != arm_hal::DriverStatus::Ok ||
            drivers[i]->readState(states[i]) != arm_hal::DriverStatus::Ok || !states[i].valid) {
            std::printf("关节 %u 初始化或读取状态失败（ID=%d）\n", static_cast<unsigned>(i + 1),
                        drivers[i]->jointId());
            transport.close();
            return 3;
        }
    }
    std::printf("已连接 %s：%zu 轴，%d Hz，%d s，模式=%s\n", iface.c_str(), drivers.size(), hz,
                seconds, servo_mode ? "servo-hold" : "state-query");

    // 伺服保持模式：确认使能并冻结当前角度作为目标。
    std::vector<double> hold_position(drivers.size());
    for (size_t i = 0; i < drivers.size(); ++i) {
        hold_position[i] = states[i].position;
        if (servo_mode && !states[i].enabled) {
            if (drivers[i]->enable() != arm_hal::DriverStatus::Ok) {
                std::printf("关节 %zu 使能失败\n", i + 1);
                transport.close();
                return 4;
            }
        }
    }
    if (!transport.startAsyncReceiver()) {
        std::printf("异步接收线程启动失败\n");
        transport.close();
        return 5;
    }

    const uint64_t period_ns = 1000000000ULL / static_cast<uint64_t>(hz);
    const uint64_t stagger_ns = static_cast<uint64_t>(stagger_us) * 1000ULL;
    const uint64_t ticks = static_cast<uint64_t>(hz) * static_cast<uint64_t>(seconds);
    std::vector<JointStats> stats(drivers.size());
    std::vector<uint64_t> send_jitter_ns;  // 实际发送时刻与绝对计划的偏差 [ns]。
    send_jitter_ns.reserve(static_cast<size_t>(ticks));
    uint64_t overruns = 0;

    const uint64_t start_ns = arm_hal::steadyNowNs() + 100000000ULL;  // 预留 100 ms 启动。
    for (uint64_t tick = 0; tick < ticks; ++tick) {
        const uint64_t tick_start = start_ns + tick * period_ns;
        sleepUntil(tick_start);
        const uint64_t now = arm_hal::steadyNowNs();
        if (now > tick_start && now - tick_start > period_ns) {
            ++overruns;  // 拍起点已越过下一拍，记一次超时。
        }
        // 1) 取走截至拍起点的全部反馈（t 收）。
        std::vector<bool> fresh(drivers.size(), false);
        for (int guard = 0; guard < 4096; ++guard) {
            arm_hal::CanFdFrame frame;
            uint64_t rx_ns = 0;
            if (!transport.receiveTimed(frame, rx_ns, 0)) {
                break;
            }
            for (size_t i = 0; i < drivers.size(); ++i) {
                arm_hal::JointState feedback;
                if (drivers[i]->parseFeedback(frame, feedback) == arm_hal::FeedbackKind::None) {
                    continue;
                }
                JointStats& s = stats[i];
                ++s.replies;
                fresh[i] = true;
                s.age_ns.push_back(now > rx_ns ? now - rx_ns : 0);
                if (s.has_pending && rx_ns >= s.pending_send_ns) {
                    s.rtt_ns.push_back(rx_ns - s.pending_send_ns);
                    s.has_pending = false;
                }
                break;
            }
        }
        for (size_t i = 0; i < stats.size(); ++i) {
            if (fresh[i]) {
                ++stats[i].fresh_ticks;
                stats[i].missing_streak = 0;
            } else {
                ++stats[i].missing_streak;
                stats[i].max_missing_streak =
                    std::max(stats[i].max_missing_streak, stats[i].missing_streak);
            }
        }

        // 2) 本拍计算并下发（t+1 用这条数据算出的目标在下一拍生效）。
        //    stagger_us > 0 时按轴错峰发送，避免多轴查询在设备端形成突发。
        for (size_t i = 0; i < drivers.size(); ++i) {
            const uint64_t slot_target = tick_start + static_cast<uint64_t>(i) * stagger_ns;
            if (stagger_ns > 0) {
                sleepUntil(slot_target);
            }
            arm_hal::JointCommand command;
            if (servo_mode) {
                command.valid = true;
                command.mode = arm_hal::ControlMode::Position;
                command.position = hold_position[i];
                command.timestamp_ns = now;
            } else {
                command.valid = false;  // 状态查询帧。
            }
            bool sent_motion = false;
            if (drivers[i]->sendCommand(command, &sent_motion) == arm_hal::DriverStatus::Ok) {
                ++stats[i].sent;
                stats[i].pending_send_ns = arm_hal::steadyNowNs();
                stats[i].has_pending = true;
            }
            const uint64_t send_now = arm_hal::steadyNowNs();
            send_jitter_ns.push_back(send_now > slot_target ? send_now - slot_target : 0);
        }
    }

    transport.stopAsyncReceiver();
    const uint64_t dropped = transport.droppedFrames();  // 应用层环形缓存丢帧计数。

    // 恢复安全状态：若为伺服测试则去使能。
    if (servo_mode) {
        for (auto& driver : drivers) {
            driver->disable();
        }
    }
    transport.close();

    // 汇总输出。
    std::printf("\n== 结果（%d Hz，%d s，错峰 %d us）==\n", hz, seconds, stagger_us);
    std::printf("发送节拍偏差 P99=%.0f us，超时拍=%llu，环形缓存丢帧=%llu，总拍数=%llu\n",
                static_cast<double>(percentile99(send_jitter_ns)) / 1000.0,
                static_cast<unsigned long long>(overruns),
                static_cast<unsigned long long>(dropped),
                static_cast<unsigned long long>(ticks));
    for (size_t i = 0; i < stats.size(); ++i) {
        JointStats& s = stats[i];
        const double fresh_ratio =
            ticks > 0 ? 100.0 * static_cast<double>(s.fresh_ticks) / static_cast<double>(ticks) : 0.0;
        const uint64_t age_p99 = percentile99(s.age_ns);
        uint64_t age_max = 0;
        for (const uint64_t value : s.age_ns) {
            age_max = std::max(age_max, value);
        }
        const uint64_t rtt_p99 = percentile99(s.rtt_ns);
        uint64_t rtt_max = 0;
        for (const uint64_t value : s.rtt_ns) {
            rtt_max = std::max(rtt_max, value);
        }
        std::printf("J%zu(id=%u): 发=%llu 回=%llu 新鲜=%.2f%% 年龄P99=%.3fms 最大=%.3fms "
                    "往返P99=%.3fms 最大=%.3fms 最长缺更=%llu\n",
                    i + 1, static_cast<unsigned>(drivers[i]->jointId()),
                    static_cast<unsigned long long>(s.sent),
                    static_cast<unsigned long long>(s.replies), fresh_ratio,
                    static_cast<double>(age_p99) / 1e6, static_cast<double>(age_max) / 1e6,
                    static_cast<double>(rtt_p99) / 1e6, static_cast<double>(rtt_max) / 1e6,
                    static_cast<unsigned long long>(s.max_missing_streak));
    }
    return 0;
}

#else  // 非 Linux：占位入口。

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    std::printf("pipeline_test 仅支持 Linux（SocketCAN）\n");
    return 1;
}

#endif
