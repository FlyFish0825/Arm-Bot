// 板端 ABCP V1.0 服务：SocketCAN 双臂 14 轴 + TCP 管理(5700) + UDP 运动(5701) + UDP 遥测(5702)。
// 与 tools/upper-web 上位机联调使用；V1 仅实现关节位置模式与运动遥测。
// 安全策略：目标按最大角速度限幅（默认 0.2 rad/s）、位置钳制 ±3.0 rad、
//           断线/心跳超时/去使能时立即停止下发运动目标（驱动保持当前位置）。
// 仅 Linux（SocketCAN/POSIX）；其他平台编译为占位入口，便于本地编译检查。
#include "gripper_modbus.hpp"
#include "hal/arm_hal.hpp"
#include "hal/hal_time.hpp"
#include "hal/realman_joint_driver.hpp"
#include "hal/socketcan_transport.hpp"

#include <cstdio>

#if defined(__linux__)
#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {

// 功能：把当前线程绑定到指定 CPU 核；负值或系统拒绝时保持不绑定。
// 输入：cpu - 核编号。输出：无。
void pinCurrentThreadToCpu(int cpu) {
    if (cpu < 0) {
        return;
    }
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu, &set);
    pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
}

// ---- ABCP 常量（与 upper_protocol.hpp / abcp.mjs 一致） ----

constexpr uint32_t kMagic = 0x41424350;      // 'A''B''C''P'。
constexpr uint16_t kVersion = 0x0100;        // V1.0。
constexpr size_t kHeaderBytes = 32;          // 固定包头。
constexpr size_t kCrcBytes = 4;              // CRC32C。
constexpr size_t kAuthBytes = 32;            // HMAC-SHA256 标签。
constexpr size_t kJointCount = 14;           // 双臂关节数。

constexpr uint16_t kTypeHello = 0x0001;
constexpr uint16_t kTypeHelloAck = 0x0002;
constexpr uint16_t kTypeHeartbeat = 0x0003;
constexpr uint16_t kTypeHeartbeatAck = 0x0004;
constexpr uint16_t kTypeGetCapabilities = 0x0010;
constexpr uint16_t kTypeCapabilities = 0x0011;
constexpr uint16_t kTypeGetStatus = 0x0012;
constexpr uint16_t kTypeStatus = 0x0013;
constexpr uint16_t kTypeSetMode = 0x0020;
constexpr uint16_t kTypeArm = 0x0021;
constexpr uint16_t kTypeDisarm = 0x0022;
constexpr uint16_t kTypeStop = 0x0023;
constexpr uint16_t kTypeReset = 0x0024;
constexpr uint16_t kTypeResult = 0x0030;
constexpr uint16_t kTypeFault = 0x0031;
constexpr uint16_t kTypeGripperCommand = 0x0040;  // 夹爪指令（TCP 管理，HMAC 认证）。
constexpr uint16_t kTypePosition = 0x0100;
constexpr uint16_t kTypeMotion = 0x0200;
constexpr uint16_t kTypeGripper = 0x0203;         // 夹爪遥测（UDP，10 Hz）。

// 各消息负载固定长度（与上位机 LOAD_SIZE 一致）。
size_t payloadSizeOf(uint16_t type) {
    switch (type) {
        case kTypeHello: return 4;
        case kTypeHelloAck: return 4;
        case kTypeHeartbeat: return 0;
        case kTypeHeartbeatAck: return 0;
        case kTypeGetCapabilities: return 0;
        case kTypeCapabilities: return 12;
        case kTypeGetStatus: return 0;
        case kTypeStatus: return 16;
        case kTypeSetMode: return 4;
        case kTypeArm: return 0;
        case kTypeDisarm: return 0;
        case kTypeStop: return 0;
        case kTypeReset: return 0;
        case kTypeResult: return 4;
        case kTypeFault: return 8;
        case kTypeGripperCommand: return 16;
        case kTypePosition: return 116;
        case 0x0101: return 116;   // velocity（V1 不执行）。
        case kTypeMotion: return 452;
        case 0x0201: return 284;   // diagnostics。
        case 0x0202: return 32;    // system。
        case kTypeGripper: return 40;
        default: return static_cast<size_t>(-1);
    }
}

// 功能：判断消息类型是否需要 HMAC（控制类 = type < 0x0200）。
// 输入：type - 消息类型。输出：需要认证返回 true。
bool isControl(uint16_t type) {
    return type < kTypeMotion;
}

// ---- 大端读写 ----

void putU16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v >> 8);
    p[1] = static_cast<uint8_t>(v);
}
void putU32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v >> 24);
    p[1] = static_cast<uint8_t>(v >> 16);
    p[2] = static_cast<uint8_t>(v >> 8);
    p[3] = static_cast<uint8_t>(v);
}
void putU64(uint8_t* p, uint64_t v) {
    putU32(p, static_cast<uint32_t>(v >> 32));
    putU32(p + 4, static_cast<uint32_t>(v));
}
void putF32(uint8_t* p, float v) {
    uint32_t raw = 0;
    std::memcpy(&raw, &v, 4);
    putU32(p, raw);
}
void putF64(uint8_t* p, double v) {
    uint64_t raw = 0;
    std::memcpy(&raw, &v, 8);
    putU64(p, raw);
}
uint16_t getU16(const uint8_t* p) {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}
uint32_t getU32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) | p[3];
}
uint64_t getU64(const uint8_t* p) {
    return (static_cast<uint64_t>(getU32(p)) << 32) | getU32(p + 4);
}
double getF64(const uint8_t* p) {
    const uint64_t raw = getU64(p);
    double v = 0.0;
    std::memcpy(&v, &raw, 8);
    return v;
}

// ---- CRC32C（Castagnoli，反射多项式 0x82F63B78） ----

uint32_t crc32c(const uint8_t* data, size_t len) {
    static uint32_t table[256] = {};
    static bool ready = false;
    if (!ready) {
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t remainder = i;
            for (int bit = 0; bit < 8; ++bit) {
                remainder = (remainder >> 1) ^ ((remainder & 1u) ? 0x82F63B78u : 0u);
            }
            table[i] = remainder;
        }
        ready = true;
    }
    uint32_t remainder = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        remainder = table[(remainder ^ data[i]) & 0xFFu] ^ (remainder >> 8);
    }
    return remainder ^ 0xFFFFFFFFu;
}

// ---- SHA-256 与 HMAC-SHA256（自实现，无外部依赖） ----

struct Sha256 {
    uint32_t state[8];      // 中间哈希状态。
    uint64_t bit_count;     // 已处理位数。
    uint8_t buffer[64];     // 分组缓冲。
    size_t buffer_len;      // 缓冲内字节数。

    // 功能：初始化 SHA-256 状态。
    void reset() {
        static const uint32_t init[8] = {0x6A09E667u, 0xBB67AE85u, 0x3C6EF372u, 0xA54FF53Au,
                                         0x510E527Fu, 0x9B05688Cu, 0x1F83D9ABu, 0x5BE0CD19u};
        std::memcpy(state, init, sizeof(state));
        bit_count = 0;
        buffer_len = 0;
    }

    // 功能：处理一个 64 字节分组。
    static void transform(uint32_t state[8], const uint8_t block[64]) {
        static const uint32_t k[64] = {
            0x428A2F98u, 0x71374491u, 0xB5C0FBCFu, 0xE9B5DBA5u, 0x3956C25Bu, 0x59F111F1u,
            0x923F82A4u, 0xAB1C5ED5u, 0xD807AA98u, 0x12835B01u, 0x243185BEu, 0x550C7DC3u,
            0x72BE5D74u, 0x80DEB1FEu, 0x9BDC06A7u, 0xC19BF174u, 0xE49B69C1u, 0xEFBE4786u,
            0x0FC19DC6u, 0x240CA1CCu, 0x2DE92C6Fu, 0x4A7484AAu, 0x5CB0A9DCu, 0x76F988DAu,
            0x983E5152u, 0xA831C66Du, 0xB00327C8u, 0xBF597FC7u, 0xC6E00BF3u, 0xD5A79147u,
            0x06CA6351u, 0x14292967u, 0x27B70A85u, 0x2E1B2138u, 0x4D2C6DFCu, 0x53380D13u,
            0x650A7354u, 0x766A0ABBu, 0x81C2C92Eu, 0x92722C85u, 0xA2BFE8A1u, 0xA81A664Bu,
            0xC24B8B70u, 0xC76C51A3u, 0xD192E819u, 0xD6990624u, 0xF40E3585u, 0x106AA070u,
            0x19A4C116u, 0x1E376C08u, 0x2748774Cu, 0x34B0BCB5u, 0x391C0CB3u, 0x4ED8AA4Au,
            0x5B9CCA4Fu, 0x682E6FF3u, 0x748F82EEu, 0x78A5636Fu, 0x84C87814u, 0x8CC70208u,
            0x90BEFFFAu, 0xA4506CEBu, 0xBEF9A3F7u, 0xC67178F2u};
        uint32_t w[64];
        for (int i = 0; i < 16; ++i) {
            w[i] = (static_cast<uint32_t>(block[i * 4]) << 24) |
                   (static_cast<uint32_t>(block[i * 4 + 1]) << 16) |
                   (static_cast<uint32_t>(block[i * 4 + 2]) << 8) | block[i * 4 + 3];
        }
        for (int i = 16; i < 64; ++i) {
            const uint32_t s0 = (w[i - 15] >> 7 | w[i - 15] << 25) ^
                                (w[i - 15] >> 18 | w[i - 15] << 14) ^ (w[i - 15] >> 3);
            const uint32_t s1 = (w[i - 2] >> 17 | w[i - 2] << 15) ^
                                (w[i - 2] >> 19 | w[i - 2] << 13) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = state[0], b = state[1], c = state[2], d = state[3];
        uint32_t e = state[4], f = state[5], g = state[6], h = state[7];
        for (int i = 0; i < 64; ++i) {
            const uint32_t s1 = (e >> 6 | e << 26) ^ (e >> 11 | e << 21) ^ (e >> 25 | e << 7);
            const uint32_t ch = (e & f) ^ (~e & g);
            const uint32_t temp1 = h + s1 + ch + k[i] + w[i];
            const uint32_t s0 = (a >> 2 | a << 30) ^ (a >> 13 | a << 19) ^ (a >> 22 | a << 10);
            const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const uint32_t temp2 = s0 + maj;
            h = g;
            g = f;
            f = e;
            e = d + temp1;
            d = c;
            c = b;
            b = a;
            a = temp1 + temp2;
        }
        state[0] += a;
        state[1] += b;
        state[2] += c;
        state[3] += d;
        state[4] += e;
        state[5] += f;
        state[6] += g;
        state[7] += h;
    }

    // 功能：吸入一段数据。
    void update(const uint8_t* data, size_t len) {
        bit_count += static_cast<uint64_t>(len) * 8;
        while (len > 0) {
            const size_t take = std::min(sizeof(buffer) - buffer_len, len);
            std::memcpy(buffer + buffer_len, data, take);
            buffer_len += take;
            data += take;
            len -= take;
            if (buffer_len == sizeof(buffer)) {
                transform(state, buffer);
                buffer_len = 0;
            }
        }
    }

    // 功能：结束计算并输出 32 字节摘要。
    void finish(uint8_t out[32]) {
        const uint64_t total_bits = bit_count;
        const uint8_t pad = 0x80;
        update(&pad, 1);
        const uint8_t zero = 0;
        while (buffer_len != 56) {
            update(&zero, 1);
        }
        uint8_t length_bytes[8];
        for (int i = 0; i < 8; ++i) {
            length_bytes[i] = static_cast<uint8_t>(total_bits >> (56 - 8 * i));
        }
        bit_count -= 64;  // 长度字段不计入消息长度。
        update(length_bytes, 8);
        for (int i = 0; i < 8; ++i) {
            putU32(out + i * 4, state[i]);
        }
    }
};

// 功能：计算 HMAC-SHA256。
// 输入：key/key_len - 密钥；data/len - 消息；out[32] - 输出标签。
void hmacSha256(const uint8_t* key, size_t key_len, const uint8_t* data, size_t len,
                uint8_t out[32]) {
    uint8_t block[64] = {};
    if (key_len > 64) {
        Sha256 hasher;
        hasher.reset();
        hasher.update(key, key_len);
        hasher.finish(block);
    } else {
        std::memcpy(block, key, key_len);
    }
    uint8_t inner[64];
    uint8_t outer[64];
    for (int i = 0; i < 64; ++i) {
        inner[i] = block[i] ^ 0x36;
        outer[i] = block[i] ^ 0x5C;
    }
    uint8_t inner_hash[32];
    Sha256 first;
    first.reset();
    first.update(inner, 64);
    first.update(data, len);
    first.finish(inner_hash);
    Sha256 second;
    second.reset();
    second.update(outer, 64);
    second.update(inner_hash, 32);
    second.finish(out);
}

// ---- ABCP 帧编解码 ----

// 解码结果。
struct Frame {
    uint16_t type = 0;            // 消息类型。
    uint32_t sequence = 0;        // 序号。
    uint64_t session = 0;         // 会话号。
    const uint8_t* payload = nullptr;  // 负载指针（指向输入缓冲）。
    size_t payload_len = 0;       // 负载长度。
};

// 功能：校验并解码一帧；control 指定是否要求 HMAC。
bool decodeFrame(const uint8_t* data, size_t len, bool control, const std::vector<uint8_t>& key,
                 Frame& out) {
    if (len < kHeaderBytes || getU32(data) != kMagic || getU16(data + 4) != kVersion) {
        return false;
    }
    const uint16_t type = getU16(data + 6);
    const size_t payload_size = payloadSizeOf(type);
    if (payload_size == static_cast<size_t>(-1) || getU32(data + 8) != payload_size) {
        return false;
    }
    if (isControl(type) != control) {
        return false;
    }
    const size_t total = kHeaderBytes + payload_size + kCrcBytes + (control ? kAuthBytes : 0);
    if (len != total) {
        return false;
    }
    const uint8_t* content = data;
    const size_t content_len = kHeaderBytes + payload_size;
    if (getU32(data + content_len) != crc32c(content, content_len)) {
        return false;
    }
    if (control) {
        uint8_t tag[32];
        hmacSha256(key.data(), key.size(), content, content_len, tag);
        if (std::memcmp(tag, data + content_len + kCrcBytes, kAuthBytes) != 0) {
            return false;
        }
    }
    out.type = type;
    out.sequence = getU32(data + 12);
    out.session = getU64(data + 16);
    out.payload = data + kHeaderBytes;
    out.payload_len = payload_size;
    return true;
}

// 功能：编码一帧（自动追加 CRC32C，控制类追加 HMAC-SHA256）。
std::vector<uint8_t> encodeFrame(uint16_t type, uint32_t sequence, uint64_t session,
                                 const uint8_t* payload, size_t payload_len,
                                 const std::vector<uint8_t>& key) {
    const size_t content_len = kHeaderBytes + payload_len;
    std::vector<uint8_t> frame(content_len + kCrcBytes +
                               (isControl(type) ? kAuthBytes : 0));
    putU32(&frame[0], kMagic);
    putU16(&frame[4], kVersion);
    putU16(&frame[6], type);
    putU32(&frame[8], static_cast<uint32_t>(payload_len));
    putU32(&frame[12], sequence);
    putU64(&frame[16], session);
    putU64(&frame[24], arm_hal::steadyNowNs());  // 发送端时间戳，仅诊断用。
    if (payload_len > 0) {
        std::memcpy(&frame[kHeaderBytes], payload, payload_len);
    }
    putU32(&frame[content_len], crc32c(frame.data(), content_len));
    if (isControl(type)) {
        hmacSha256(key.data(), key.size(), frame.data(), content_len,
                   &frame[content_len + kCrcBytes]);
    }
    return frame;
}

// 功能：判断 u32 序号 current 是否比 previous 新（支持回绕）。
bool isNewer(uint32_t current, uint32_t previous) {
    return static_cast<int32_t>(current - previous) > 0;
}

}  // namespace

// ---- 板端服务 ----

// ABCP 板端服务：管理 14 轴、接收位置目标并发布运动遥测。
class AbcpBoardService {
public:
    // 服务配置。
    struct Config {
        std::string psk_hex;                       // 预共享密钥（十六进制）。
        uint16_t tcp_port = 5700;                  // 管理端口。
        uint16_t motion_port = 5701;               // 运动目标端口。
        uint16_t telemetry_port = 5702;            // 遥测目标端口。
        int period_ms = 20;                        // 实时控制周期 [ms]：20=50 Hz，10=100 Hz。
        double max_rate_rad_s = 0.2;               // 目标最大角速度 [rad/s]。
        double position_limit_rad = 3.0;           // 目标位置钳制 [rad]。
        std::string gripper_dev = "/dev/ttyS4";    // 左夹爪串口；空字符串表示禁用夹爪。 
        int send_stagger_us = 140;                 // 管线轴间错峰发送 [us]；0 表示同拍集中发送。
        int control_cpu = 1;                       // 实时控制线程绑定的 CPU 核。
        int io_cpu = 2;                            // 上位机通信与非实时线程绑定的 CPU 核。
    };

    explicit AbcpBoardService(Config config) : config_(std::move(config)) {}

    // 功能：启动 HAL、网络线程并阻塞运行，直到进程收到退出信号。
    // 输入：无。输出：进程退出码。
    int run() {
        if (!parseKey()) {
            std::printf("PSK 十六进制非法\n");
            return 1;
        }
        // 开机后短时间内不启动实时控制：系统启动负载会拉长控制拍，进而引发补拍。
        {
            std::ifstream uptime_file("/proc/uptime");
            double uptime_s = 0.0;
            if (uptime_file >> uptime_s && uptime_s < 60.0) {
                const auto wait_s = static_cast<int>(60.0 - uptime_s);
                std::printf("系统启动未满 60 s（%.1f s），等待 %d s 后再启动实时控制\n",
                            uptime_s, wait_s);
                std::this_thread::sleep_for(std::chrono::seconds(wait_s));
            }
        }
        if (!startHal()) {
            return 2;
        }
        if (!startNetwork()) {
            return 3;
        }
        std::printf("ABCP 服务已启动：TCP:%u UDP:%u 遥测->%u，14 轴已使能，周期 %d ms\n",
                    config_.tcp_port, config_.motion_port, config_.telemetry_port,
                    config_.period_ms);
        std::thread(&AbcpBoardService::monitorLoop, this).detach();
        while (!stop_.load()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
        shutdown();
        return 0;
    }

    // 功能：请求停止（信号处理或外部触发）。
    void requestStop() { stop_.store(true); }

private:
    // 功能：解析 PSK 十六进制字符串。
    bool parseKey() {
        const std::string& hex = config_.psk_hex;
        if (hex.empty() || hex.size() % 2 != 0) {
            return false;
        }
        key_.resize(hex.size() / 2);
        for (size_t i = 0; i < key_.size(); ++i) {
            const char hi = hex[i * 2];
            const char lo = hex[i * 2 + 1];
            auto value = [](char c) -> int {
                if (c >= '0' && c <= '9') return c - '0';
                if (c >= 'a' && c <= 'f') return c - 'a' + 10;
                if (c >= 'A' && c <= 'F') return c - 'A' + 10;
                return -1;
            };
            const int h = value(hi);
            const int l = value(lo);
            if (h < 0 || l < 0) {
                return false;
            }
            key_[i] = static_cast<uint8_t>((h << 4) | l);
        }
        return !key_.empty();
    }

    // 功能：初始化 14 轴 HAL（can0/can1 各 7 轴）并使能。
    bool startHal() {
        for (int bus = 0; bus < 2; ++bus) {
            for (int id = 1; id <= 7; ++id) {
                arm_hal::RealManJointConfig driver_config;
                driver_config.joint_id = static_cast<uint8_t>(id);
                driver_config.torque_constant = 0.0;
                driver_config.current_unit_a = 0.002;  // 关节 60 的电流单位。
                driver_config.reply_timeout_us = 3000;
                auto transport = std::make_unique<arm_hal::SocketCanFdTransport>(
                    bus == 0 ? "can0" : "can1");
                transport->setRxCpuAffinity(config_.control_cpu);  // 收帧线程与控制线程同核。
                drivers_.push_back(std::make_unique<arm_hal::RealManJointDriver>(
                    *transport, driver_config));
                transports_.push_back(std::move(transport));
                driver_ptrs_[bus * 7 + id - 1] = drivers_.back().get();
            }
        }

        arm_hal::ArmHalConfig hal_config;
        hal_config.period_s = static_cast<double>(config_.period_ms) / 1000.0;  // 2 ms = 500 Hz。
        hal_config.thread_priority = 40;       // SCHED_FIFO（PREEMPT_RT 上生效）。
        hal_config.control_cpu = config_.control_cpu;  // 实时控制绑核，避免与上位机通信争抢。
        hal_config.exchange_timeout_us = 8000; // 仅同步初始化/使能路径使用 [us]。
        // 异步管线：收帧线程常开、拍起点取走已到反馈、下发不等应答（500 Hz 必需）。
        // 原批量通道在真实硬件上存在未定位的应答丢失问题，已由管线路径取代。
        hal_config.batch_feedback = false;
        hal_config.pipeline_feedback = true;
        // 多轴同拍集中查询会在关节端形成突发（实测 7 轴 500 Hz 时丢应答最高 45%），
        // 140 us 轴间错峰可把应答率恢复到 99.9% 以上，且仍在 2 ms 拍内。
        hal_config.send_stagger_us = static_cast<uint32_t>(config_.send_stagger_us);
        hal_config.max_comm_failures = 3;
        hal_config.command_timeout_ns = 150ull * 1000ull * 1000ull;  // 150 ms 未更新即保持。
        hal_config.timeout_policy = arm_hal::CommandTimeoutPolicy::Hold;
        hal_ = std::make_unique<arm_hal::ArmHal>(hal_config, driver_ptrs_, kJointCount);
        if (hal_->initializeAll() != arm_hal::DriverStatus::Ok) {
            std::printf("HAL 初始化失败\n");
            return false;
        }
        arm_hal::DriverStatus enable_status = hal_->enableAll();
        if (enable_status != arm_hal::DriverStatus::Ok) {
            // 使能失败常见于驱动器刚上电/刚清障的状态切换延迟：等 100 ms 重试一次。
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            enable_status = hal_->enableAll();
        }
        if (enable_status != arm_hal::DriverStatus::Ok) {
            std::printf("HAL 使能失败：%s；逐关节诊断：\n",
                        arm_hal::toString(enable_status));
            for (size_t i = 0; i < kJointCount; ++i) {
                uint16_t fault = 0;
                drivers_[i]->readFault(fault);
                std::printf("  j%zu(%s,id=%u): fault=0x%04X enabled=%d\n", i,
                            i < 7 ? "can0" : "can1", drivers_[i]->jointId(), fault,
                            drivers_[i]->isEnabled() ? 1 : 0);
            }
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(300));  // 等待驱动器使能生效
        if (!hal_->start(nullptr, nullptr)) {
            std::printf("HAL 实时循环启动失败\n");
            return false;
        }
        hal_->useExternalCommands(true);  // 控制指令全部来自 ABCP UDP 运动通道。
        return true;
    }

    // 功能：创建 TCP 监听与 UDP 套接字并启动三个非实时线程。
    bool startNetwork() {
        listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        if (listen_fd_ < 0) {
            return false;
        }
        int reuse = 1;
        ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_port = htons(config_.tcp_port);
        address.sin_addr.s_addr = htonl(INADDR_ANY);
        if (::bind(listen_fd_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0 ||
            ::listen(listen_fd_, 4) != 0) {
            std::printf("TCP %u 监听失败\n", config_.tcp_port);
            return false;
        }
        udp_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (udp_fd_ < 0) {
            return false;
        }
        sockaddr_in udp_address{};
        udp_address.sin_family = AF_INET;
        udp_address.sin_port = htons(config_.motion_port);
        udp_address.sin_addr.s_addr = htonl(INADDR_ANY);
        if (::bind(udp_fd_, reinterpret_cast<sockaddr*>(&udp_address), sizeof(udp_address)) != 0) {
            std::printf("UDP %u 绑定失败\n", config_.motion_port);
            return false;
        }
        // 左夹爪 Modbus 线程与 CAN 实时循环相互独立；串口打不开时仅置离线状态。
        if (!config_.gripper_dev.empty()) {
            gripper_ = std::make_unique<Tg9801Gripper>(config_.gripper_dev, config_.io_cpu);
            const bool started = gripper_->start();
            std::printf("左夹爪 Modbus：%s（%s）\n", config_.gripper_dev.c_str(),
                        started ? "轮询已启动" : "线程启动失败");
        }
        tcp_thread_ = std::thread(&AbcpBoardService::tcpLoop, this);
        udp_thread_ = std::thread(&AbcpBoardService::udpLoop, this);
        telemetry_thread_ = std::thread(&AbcpBoardService::telemetryLoop, this);
        return true;
    }

    // 功能：停止线程并关闭套接字。
    void shutdown() {
        stop_.store(true);
        closeClient();
        if (listen_fd_ >= 0) {
            ::close(listen_fd_);
            listen_fd_ = -1;
        }
        if (udp_fd_ >= 0) {
            ::close(udp_fd_);
            udp_fd_ = -1;
        }
        if (tcp_thread_.joinable()) tcp_thread_.join();
        if (udp_thread_.joinable()) udp_thread_.join();
        if (telemetry_thread_.joinable()) telemetry_thread_.join();
        if (gripper_) gripper_->stop();
        if (hal_) hal_->stop();
    }

    // 功能：关闭当前客户端并复位会话与运动授权。
    void closeClient() {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (client_fd_ >= 0) {
            ::close(client_fd_);
            client_fd_ = -1;
        }
        session_ = 0;
        role_ = 0;
        safety_ = 1;  // Idle。
        mode_ = 0;
        has_motion_sequence_ = false;
        stopMotion();  // 立即停止下发运动目标。
    }

    // 功能：停止运动：向 HAL 写 14 条无效指令（驱动保持当前位置）。
    void stopMotion() {
        arm_hal::JointCommand commands[kJointCount];
        for (size_t i = 0; i < kJointCount; ++i) {
            commands[i].valid = false;
        }
        hal_->setExternalCommands(commands, kJointCount);
    }

    // 功能：发送一条管理消息到当前客户端（失败时关闭连接）。
    void sendFrame(uint16_t type, const uint8_t* payload, size_t payload_len) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (client_fd_ < 0) {
            return;
        }
        tcp_sequence_ = (tcp_sequence_ + 1) & 0xFFFFFFFFu;
        const std::vector<uint8_t> frame =
            encodeFrame(type, tcp_sequence_, session_, payload, payload_len, key_);
        size_t sent = 0;
        while (sent < frame.size()) {
            const ssize_t n = ::send(client_fd_, frame.data() + sent, frame.size() - sent, 0);
            if (n <= 0) {
                ::close(client_fd_);
                client_fd_ = -1;
                return;
            }
            sent += static_cast<size_t>(n);
        }
    }

    // 功能：处理一条 TCP 管理消息。
    void handleMessage(const Frame& frame) {
        bool send_hello_ack = false;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            last_contact_ns_ = arm_hal::steadyNowNs();
            // 建立会话：要求未占用、会话号为 0、版本匹配。
            if (session_ == 0 && frame.type == kTypeHello && frame.session == 0 &&
                frame.payload_len == 4 && getU16(frame.payload) == kVersion) {
                role_ = frame.payload[2];
                session_ = next_session_++;
                send_hello_ack = true;
            } else {
                if (session_ == 0 || frame.session != session_) {
                    return;  // 会话不匹配：丢弃。
                }
            }
        }
        if (send_hello_ack) {
            const uint8_t ack[4] = {2, 0, static_cast<uint8_t>(kVersion >> 8),
                                    static_cast<uint8_t>(kVersion & 0xFF)};
            sendFrame(kTypeHelloAck, ack, sizeof(ack));
            return;
        }

        switch (frame.type) {
            case kTypeHeartbeat:
                sendFrame(kTypeHeartbeatAck, nullptr, 0);
                break;
            case kTypeGetCapabilities: {
                uint8_t payload[12] = {};
                putU16(payload, kJointCount);
                payload[2] = 0x01;  // 仅关节位置模式。
                putU32(payload + 4, static_cast<uint32_t>(hal_->period() * 1.0e6));
                putU16(payload + 8, 100);  // 最大运动指令频率 100 Hz。
                sendFrame(kTypeCapabilities, payload, sizeof(payload));
                break;
            }
            case kTypeGetStatus: {
                uint8_t payload[16] = {};
                {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    uint8_t reported = safety_;
                    const arm_hal::SafetyState hal_state = hal_->safetyState();
                    if (hal_state == arm_hal::SafetyState::Fault ||
                        hal_state == arm_hal::SafetyState::EmergencyStop) {
                        reported = 3;  // HAL 故障/急停时对外报告 Fault。
                    }
                    payload[0] = reported;
                    payload[1] = mode_;
                    payload[2] = reported == 2 ? 1 : 0;
                    putF32(payload + 4, static_cast<float>(hal_->period() * 1.0e6));
                    putU64(payload + 8, hal_->stats().cycle_count);
                }
                sendFrame(kTypeStatus, payload, sizeof(payload));
                break;
            }
            case kTypeSetMode:
            case kTypeArm:
            case kTypeDisarm:
            case kTypeStop:
            case kTypeReset: {
                uint8_t reason = 0;
                {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    if (role_ != 1) {
                        reason = 2;  // WrongRole：只有 Mini PC 有控制权。
                    } else if (frame.type == kTypeSetMode && safety_ == 1 && frame.payload[0] == 1) {
                        mode_ = 1;
                    } else if (frame.type == kTypeArm && safety_ == 1 && mode_ == 1) {
                        // HAL 处于故障/急停时先尝试恢复：停循环 → 清锁 → 使能 → 等生效 → 重启。
                        const arm_hal::SafetyState hal_state = hal_->safetyState();
                        bool recovered = true;
                        if (hal_state == arm_hal::SafetyState::Fault ||
                            hal_state == arm_hal::SafetyState::EmergencyStop) {
                            hal_->stop();
                            hal_->clearSafetyTrip();
                            recovered = hal_->enableAll() == arm_hal::DriverStatus::Ok;
                            if (recovered) {
                                std::this_thread::sleep_for(std::chrono::milliseconds(300));
                                recovered = hal_->start(nullptr, nullptr);
                                if (recovered) {
                                    hal_->useExternalCommands(true);
                                }
                            }
                        }
                        // 只有全部关节状态有效时才允许运动：指令起点从实测位置播种，
                        // 避免恢复后快照为零导致首个目标把关节拉向零点。
                        if (recovered && seedCommandFromStates(500)) {
                            safety_ = 2;
                            has_motion_sequence_ = false;
                        } else {
                            reason = 3;
                        }
                    } else if (frame.type == kTypeStop) {
                        stopMotion();
                    } else if (frame.type == kTypeDisarm || frame.type == kTypeReset) {
                        stopMotion();
                        safety_ = 1;
                    } else {
                        reason = 3;  // WrongMode/SafetyLocked。
                    }
                }
                uint8_t result[4];
                putU16(result, frame.type);
                result[2] = reason ? 3 : 2;  // 3 = Rejected，2 = Completed。
                result[3] = reason;
                sendFrame(kTypeResult, result, sizeof(result));
                break;
            }
            case kTypeGripperCommand: {
                // 夹爪与手臂使能状态无关：会话有效、角色为 Mini PC 且夹爪在线即可下发。
                uint8_t reason = 0;
                {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    if (role_ != 1) {
                        reason = 2;  // WrongRole：只有 Mini PC 有控制权。
                    } else if (!gripper_) {
                        reason = 11;  // 能力不支持：服务未启用夹爪串口。
                    } else if (!gripper_->available()) {
                        reason = 12;  // 夹爪离线：Modbus 轮询超时。
                    } else {
                        const uint8_t hand = frame.payload[0];
                        const uint8_t speed = frame.payload[1];
                        const uint8_t force = frame.payload[2];
                        const double position = getF64(frame.payload + 8);
                        if (hand != 1 || speed < 1 || speed > 100 ||
                            (force != 0 && (force < 20 || force > 100)) ||
                            !(position >= 0.0 && position <= 100.0)) {
                            reason = 6;  // 参数错误。
                        } else {
                            Tg9801Gripper::Command command;
                            command.position = position;
                            command.speed = speed;
                            command.force = force;
                            // 负载字节 3（flags）保留，V1 不使用（0x000E 启动位会触发回零）。
                            if (!gripper_->submit(command)) {
                                reason = 10;  // 请求忙：模块线程未运行。
                            }
                        }
                    }
                }
                uint8_t result[4];
                putU16(result, frame.type);
                result[2] = reason ? 3 : 2;  // 3 = Rejected，2 = Completed（指令已入队）。
                result[3] = reason;
                sendFrame(kTypeResult, result, sizeof(result));
                break;
            }
            default:
                break;
        }
    }

    // 功能：TCP 管理线程：单客户端、拆帧、心跳超时。
    void tcpLoop() {
        pinCurrentThreadToCpu(config_.io_cpu);
        uint8_t buffer[4096];
        while (!stop_.load()) {
            pollfd descriptor{};
            descriptor.fd = listen_fd_;
            descriptor.events = POLLIN;
            if (::poll(&descriptor, 1, 200) <= 0) {
                // 无新连接：检查现有客户端心跳。
                std::lock_guard<std::mutex> lock(state_mutex_);
                if (client_fd_ >= 0 && last_contact_ns_ != 0 &&
                    arm_hal::steadyNowNs() - last_contact_ns_ > 3500ull * 1000ull * 1000ull) {
                    ::close(client_fd_);
                    client_fd_ = -1;
                    session_ = 0;
                    role_ = 0;
                    safety_ = 1;
                    mode_ = 0;
                    stopMotion();
                }
                continue;
            }
            sockaddr_in peer{};
            socklen_t peer_len = sizeof(peer);
            const int client = ::accept(listen_fd_, reinterpret_cast<sockaddr*>(&peer), &peer_len);
            if (client < 0) {
                continue;
            }
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                if (client_fd_ >= 0) {
                    ::close(client);
                    continue;
                }
                client_fd_ = client;
                last_contact_ns_ = arm_hal::steadyNowNs();
                char text[INET_ADDRSTRLEN] = {};
                inet_ntop(AF_INET, &peer.sin_addr, text, sizeof(text));
                peer_ip_ = text;
                std::printf("上位机已连接：%s\n", peer_ip_.c_str());
            }

            // 客户端会话循环：拆帧直到断开。
            size_t buffered = 0;
            while (!stop_.load()) {
                int fd = -1;
                {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    fd = client_fd_;
                }
                if (fd < 0) {
                    break;
                }
                pollfd descriptor2{};
                descriptor2.fd = fd;
                descriptor2.events = POLLIN;
                if (::poll(&descriptor2, 1, 200) <= 0) {
                    continue;  // 超时由上方心跳检查处理。
                }
                const ssize_t received = ::recv(fd, buffer + buffered, sizeof(buffer) - buffered, 0);
                if (received <= 0) {
                    break;
                }
                buffered += static_cast<size_t>(received);
                size_t consumed = 0;
                while (buffered - consumed >= kHeaderBytes) {
                    const uint8_t* frame_data = buffer + consumed;
                    const uint16_t type = getU16(frame_data + 6);
                    const size_t payload_size = payloadSizeOf(type);
                    if (type >= kTypePosition || payload_size == static_cast<size_t>(-1)) {
                        consumed = buffered;  // 非法帧：放弃本次缓冲。
                        break;
                    }
                    const size_t total = kHeaderBytes + payload_size + kCrcBytes + kAuthBytes;
                    if (buffered - consumed < total) {
                        break;
                    }
                    Frame frame;
                    if (decodeFrame(frame_data, total, true, key_, frame)) {
                        handleMessage(frame);
                    }
                    consumed += total;
                }
                if (consumed > 0) {
                    std::memmove(buffer, buffer + consumed, buffered - consumed);
                    buffered -= consumed;
                }
                if (buffered >= sizeof(buffer)) {
                    break;  // 缓冲异常。
                }
            }

            closeClient();
            std::printf("上位机已断开\n");
        }
    }

    // 功能：UDP 运动线程：校验位置目标并按限幅写入 HAL。
    void udpLoop() {
        pinCurrentThreadToCpu(config_.io_cpu);
        uint8_t buffer[1500];
        while (!stop_.load()) {
            pollfd descriptor{};
            descriptor.fd = udp_fd_;
            descriptor.events = POLLIN;
            if (::poll(&descriptor, 1, 100) <= 0) {
                continue;
            }
            const ssize_t received = ::recv(udp_fd_, buffer, sizeof(buffer), 0);
            if (received <= 0) {
                continue;
            }
            Frame frame;
            if (!decodeFrame(buffer, static_cast<size_t>(received), true, key_, frame)) {
                continue;
            }
            if (frame.type != kTypePosition) {
                continue;  // V1 只执行位置目标。
            }
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (session_ == 0 || frame.session != session_ || role_ != 1 || safety_ != 2 ||
                mode_ != 1) {
                continue;
            }
            // HAL 自身处于故障/急停时不允许任何运动目标。
            const arm_hal::SafetyState hal_state = hal_->safetyState();
            if (hal_state != arm_hal::SafetyState::Ready) {
                continue;
            }
            const uint32_t sequence = frame.sequence;
            if (has_motion_sequence_ && !isNewer(sequence, motion_sequence_)) {
                continue;  // 旧包/重包丢弃。
            }
            const uint32_t valid_for_ms = getU32(frame.payload);
            if (valid_for_ms == 0 || valid_for_ms > 1000) {
                continue;
            }
            motion_sequence_ = sequence;
            has_motion_sequence_ = true;

            // 目标限幅：位置钳制 + 按最大角速度限速，防止远距离跳变。
            const uint64_t now = arm_hal::steadyNowNs();
            const double dt = last_motion_ns_ == 0
                                  ? 0.02
                                  : std::clamp((now - last_motion_ns_) / 1.0e9, 0.001, 0.1);
            last_motion_ns_ = now;
            const double max_step = config_.max_rate_rad_s * dt;
            arm_hal::JointCommand commands[kJointCount];
            for (size_t i = 0; i < kJointCount; ++i) {
                const double requested = std::clamp(getF64(frame.payload + 4 + i * 8),
                                                    -config_.position_limit_rad,
                                                    config_.position_limit_rad);
                const double delta = std::clamp(requested - last_command_[i], -max_step, max_step);
                last_command_[i] += delta;
                commands[i].mode = arm_hal::ControlMode::Position;
                commands[i].position = last_command_[i];
                commands[i].valid = true;
                commands[i].timestamp_ns = now;
            }
            hal_->setExternalCommands(commands, kJointCount);
        }
    }

    // 功能：遥测线程：50 Hz 向已连接上位机发送运动遥测。
    void telemetryLoop() {
        pinCurrentThreadToCpu(config_.io_cpu);
        const auto period = std::chrono::milliseconds(20);
        auto next = std::chrono::steady_clock::now();
        uint32_t sequence = 0;          // 运动遥测序号（u32 回绕）。
        uint32_t gripper_sequence = 0;  // 夹爪遥测独立序号。
        uint32_t tick = 0;              // 20 ms 周期计数，用于 10 Hz 夹爪节拍。
        while (!stop_.load()) {
            std::string peer;
            uint64_t session = 0;
            uint8_t safety = 1;
            uint8_t mode = 0;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                peer = peer_ip_;
                session = session_;
                safety = safety_;
                mode = mode_;
            }
            if (session != 0 && !peer.empty()) {
                arm_hal::JointState states[arm_hal::kMaxHalJoints];
                hal_->copyStates(states);
                uint8_t payload[452] = {};
                const arm_hal::SafetyState hal_state = hal_->safetyState();
                payload[0] = (hal_state == arm_hal::SafetyState::Fault ||
                              hal_state == arm_hal::SafetyState::EmergencyStop)
                                 ? 3
                                 : safety;
                payload[1] = mode;
                const uint64_t now = arm_hal::steadyNowNs();
                for (size_t i = 0; i < kJointCount; ++i) {
                    const arm_hal::JointState& state = states[i];
                    const size_t offset = 4 + i * 32;
                    putF64(payload + offset, state.position);
                    putF64(payload + offset + 8, state.velocity);
                    putF64(payload + offset + 16, state.torque);
                    const uint64_t age_us =
                        now > state.timestamp_ns ? (now - state.timestamp_ns) / 1000 : 0;
                    putU32(payload + offset + 24,
                           static_cast<uint32_t>(std::min<uint64_t>(age_us, 4000000)));
                    payload[offset + 28] = static_cast<uint8_t>((state.valid ? 1 : 0) |
                                                                (state.enabled ? 2 : 0));
                }
                sequence = (sequence + 1) & 0xFFFFFFFFu;
                const std::vector<uint8_t> frame =
                    encodeFrame(kTypeMotion, sequence, session, payload, sizeof(payload), key_);
                sockaddr_in destination{};
                destination.sin_family = AF_INET;
                destination.sin_port = htons(config_.telemetry_port);
                inet_pton(AF_INET, peer.c_str(), &destination.sin_addr);
                ::sendto(udp_fd_, frame.data(), frame.size(), 0,
                         reinterpret_cast<sockaddr*>(&destination), sizeof(destination));

                // 夹爪遥测 10 Hz：每 5 个 20 ms 周期发送一帧 40 字节状态。
                if (gripper_ && tick % 5 == 0) {
                    const Tg9801Gripper::State grip =
                        gripper_->snapshot(arm_hal::steadyNowNs());
                    uint8_t grip_payload[40] = {};
                    grip_payload[0] = grip.present ? 1 : 0;
                    grip_payload[1] = grip.moving ? 1 : 0;
                    putU32(grip_payload + 4, grip.error);
                    putF64(grip_payload + 8, grip.position);
                    putF64(grip_payload + 16, grip.target);
                    putF64(grip_payload + 24, grip.force);
                    putU32(grip_payload + 32,
                           static_cast<uint32_t>(std::min<uint64_t>(grip.age_ns / 1000, 4000000)));
                    ++gripper_sequence;
                    const std::vector<uint8_t> grip_frame =
                        encodeFrame(kTypeGripper, gripper_sequence, session, grip_payload,
                                    sizeof(grip_payload), key_);
                    ::sendto(udp_fd_, grip_frame.data(), grip_frame.size(), 0,
                             reinterpret_cast<sockaddr*>(&destination), sizeof(destination));
                }
            }
            ++tick;
            next += period;
            std::this_thread::sleep_until(next);
        }
    }

    Config config_;                       // 服务配置。
    std::vector<uint8_t> key_;            // 预共享密钥。
    std::vector<std::unique_ptr<arm_hal::SocketCanFdTransport>> transports_;  // 两条 CAN 链路。
    std::vector<std::unique_ptr<arm_hal::RealManJointDriver>> drivers_;       // 14 个驱动。
    arm_hal::IJointDriver* driver_ptrs_[kJointCount] = {};                    // 驱动指针数组。
    std::unique_ptr<arm_hal::ArmHal> hal_;                                    // 硬件抽象层。
    std::unique_ptr<Tg9801Gripper> gripper_;                                  // 左夹爪 Modbus 主站。

    int listen_fd_ = -1;                  // TCP 监听套接字。
    int udp_fd_ = -1;                     // UDP 套接字（运动接收 + 遥测发送）。
    std::thread tcp_thread_;              // 管理线程。
    std::thread udp_thread_;              // 运动线程。
    std::thread telemetry_thread_;        // 遥测线程。
    std::atomic<bool> stop_{false};       // 停止标志。

    std::mutex state_mutex_;              // 保护以下会话状态（仅非实时线程）。
    int client_fd_ = -1;                  // 当前客户端套接字。
    std::string peer_ip_;                 // 客户端 IP（遥测目标）。
    uint64_t session_ = 0;                // 当前会话号。
    uint64_t next_session_ = 1;           // 下一个会话号。
    uint8_t role_ = 0;                    // 客户端角色。
    uint8_t safety_ = 1;                  // ABCP 安全状态：1 Idle，2 Ready。
    uint8_t mode_ = 0;                    // ABCP 模式：0 Disabled，1 位置。
    uint32_t tcp_sequence_ = 0;           // 管理消息序号。
    uint32_t motion_sequence_ = 0;        // 最近接受的运动序号。
    bool has_motion_sequence_ = false;    // 是否已接受过运动序号。
    uint64_t last_contact_ns_ = 0;        // 最近管理通信时刻。
    uint64_t last_motion_ns_ = 0;         // 最近运动目标时刻。
    double last_command_[kJointCount] = {};  // 最近下发的目标位置 [rad]。
    bool has_last_command_ = false;       // 是否已有下发历史。

    // 功能：从最新发布快照为运动指令播种起点；等待全部关节状态有效后才返回成功。
    // 输入：timeout_ms - 最长等待时间 [ms]。输出：全部有效并完成播种返回 true。
    bool seedCommandFromStates(int timeout_ms) {
        for (int waited = 0; waited <= timeout_ms; waited += 20) {
            arm_hal::JointState states[arm_hal::kMaxHalJoints];
            hal_->copyStates(states);
            bool all_valid = true;
            for (size_t i = 0; i < kJointCount; ++i) {
                if (!states[i].valid || !std::isfinite(states[i].position) ||
                    std::abs(states[i].position) > 4.0) {
                    all_valid = false;
                    break;
                }
            }
            if (all_valid) {
                for (size_t i = 0; i < kJointCount; ++i) {
                    last_command_[i] = states[i].position;
                }
                has_last_command_ = true;
                return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        return false;
    }

    // 功能：每 2 秒打印一次 HAL 状态摘要（安全状态、实际控制频率、超时次数）。
    // 输入：无。输出：无。
    void monitorLoop() {
        pinCurrentThreadToCpu(config_.io_cpu);
        uint64_t last_cycles = 0;
        uint64_t last_overruns = 0;
        int last_safety = -1;
        uint64_t last_comm[kJointCount] = {};
        while (!stop_.load()) {
            std::this_thread::sleep_for(std::chrono::seconds(2));
            const arm_hal::RealtimeLoop::Stats stats = hal_->stats();
            const int safety = static_cast<int>(hal_->safetyState());
            const double rate = static_cast<double>(stats.cycle_count - last_cycles) / 2.0;
            const uint64_t overruns = stats.overrun_count - last_overruns;
            std::printf("[监控] safety=%d 控制频率=%.1f Hz 超时=%llu/2s 最大单拍=%.1f ms\n", safety,
                        rate, static_cast<unsigned long long>(overruns),
                        stats.max_exec_ns / 1.0e6);
            // 每关节伺服反馈计数增量：为 0 的关节即伺服帧不应答的嫌疑对象。
            std::printf("[监控] 伺服反馈/2s:");
            for (size_t i = 0; i < kJointCount; ++i) {
                const uint64_t count = hal_->commStats(i).count;
                std::printf(" %llu", static_cast<unsigned long long>(count - last_comm[i]));
                last_comm[i] = count;
            }
            std::printf("\n");
            if (gripper_) {
                const Tg9801Gripper::State grip = gripper_->snapshot(arm_hal::steadyNowNs());
                std::printf("[监控] 夹爪在线=%d 开度=%.1f%% 目标=%.1f%% 力=%.0f%% 错误=0x%04X\n",
                            grip.present ? 1 : 0, grip.position, grip.target, grip.force,
                            grip.error);
            }
            if (safety != last_safety) {
                std::printf("[监控] 安全状态变化 %d -> %d\n", last_safety, safety);
                last_safety = safety;
            }
            last_cycles = stats.cycle_count;
            last_overruns = stats.overrun_count;
        }
    }
};

    // 功能：解析十六进制命令行参数。
bool parseHexArg(const char* text, uint16_t& out) {
    const long value = std::strtol(text, nullptr, 0);
    if (value < 0 || value > 65535) {
        return false;
    }
    out = static_cast<uint16_t>(value);
    return true;
}

// 信号处理：请求退出。
AbcpBoardService* g_service = nullptr;
void onSignal(int) {
    if (g_service != nullptr) {
        g_service->requestStop();
    }
}

// 功能：服务入口。
int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IONBF, 0);  // 日志立即输出，便于后台运行时排查。
    AbcpBoardService::Config config;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--psk-hex") == 0 && i + 1 < argc) {
            config.psk_hex = argv[++i];
        } else if (std::strcmp(argv[i], "--tcp-port") == 0 && i + 1 < argc && parseHexArg(argv[i + 1], config.tcp_port)) {
            ++i;
        } else if (std::strcmp(argv[i], "--motion-port") == 0 && i + 1 < argc && parseHexArg(argv[i + 1], config.motion_port)) {
            ++i;
        } else if (std::strcmp(argv[i], "--telemetry-port") == 0 && i + 1 < argc && parseHexArg(argv[i + 1], config.telemetry_port)) {
            ++i;
        } else if (std::strcmp(argv[i], "--period-ms") == 0 && i + 1 < argc) {
            config.period_ms = std::atoi(argv[++i]);
            if (config.period_ms < 2) {
                std::printf("--period-ms 必须 >= 2（2 ms = 500 Hz，异步管线不再在拍内等待应答）\n");
                return 1;
            }
        } else if (std::strcmp(argv[i], "--rate-rad-s") == 0 && i + 1 < argc) {
            config.max_rate_rad_s = std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--stagger-us") == 0 && i + 1 < argc) {
            config.send_stagger_us = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--control-cpu") == 0 && i + 1 < argc) {
            config.control_cpu = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--io-cpu") == 0 && i + 1 < argc) {
            config.io_cpu = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--gripper-dev") == 0 && i + 1 < argc) {
            config.gripper_dev = argv[++i];
        } else if (std::strcmp(argv[i], "--no-gripper") == 0) {
            config.gripper_dev.clear();
        } else {
            std::printf(
                "用法：abcp_service --psk-hex <hex> [--tcp-port 5700] [--motion-port 5701] "
                "[--telemetry-port 5702] [--period-ms 20] [--rate-rad-s 0.2] [--stagger-us 140] "
                "[--control-cpu 1] [--io-cpu 2] [--gripper-dev /dev/ttyS4] [--no-gripper]\n");
            return 1;
        }
    }
    if (config.psk_hex.empty()) {
        std::printf("必须提供 --psk-hex 共享密钥\n");
        return 1;
    }
    AbcpBoardService service(config);
    g_service = &service;
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    return service.run();
}

#else  // 非 Linux：占位入口，便于在 Windows 上编译检查。

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    std::printf("abcp_service 仅支持 Linux（SocketCAN）\n");
    return 1;
}

#endif
