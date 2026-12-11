// TG9801 触觉夹爪的 Modbus RTU 主站（左夹爪，RS-485 /dev/ttyS4，从站地址 1）。
// 所属模块：板端 ABCP 服务的夹爪控制部分，由独立非实时线程工作，不参与 CAN 实时控制。
// 寄存器映射与换算来自厂商 parm_gripper_server v0.7.10 驱动的反汇编，并经右爪实机验证：
//   写 0x000F 速度原始值 [200,1500]、0x0010 位置原始值 [0,1000]（0=全开，1000=全闭）、
//   0x0012 夹持力 [%]；不写 0x000E（写 1 会触发设备初始化/回零，禁止使用）；
//   读 0x0008 位置反馈、0x000E..0x0012 参数块、0x0023 模式字、0x002F 启动反馈（非错误码）。
// 换算：实测开度 [%] = clamp((1000 - 位置原始值) / 10, 0, 100)；
//       速度原始值 = round((速度[%] - 1) * 1300 / 99 + 200)，钳制 [200,1500]；
//       夹持力原始值 = round(力度[%])，范围 [20,100]。
#ifndef ARM_BOT_TOOLS_GRIPPER_MODBUS_HPP
#define ARM_BOT_TOOLS_GRIPPER_MODBUS_HPP

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

// 单台 TG9801 夹爪的 Modbus RTU 控制与状态缓存。
// 线程模型：start() 后由内部线程独占串口；submit()/snapshot()/available()
// 可从管理线程与遥测线程并发调用（内部使用小锁，均为非阻塞短临界区）。
class Tg9801Gripper {
public:
    // 上位机下发的运动指令；position/speed/force 单位均为百分比 [%]。
    struct Command {
        double position = 100.0;  // 目标开度 [%]：0=全闭，100=全开。
        double speed = 35.0;      // 速度档位 [%]：1..100，越大越快。
        double force = 0.0;       // 夹持力 [%]：0=沿用设备上次值，20..100 时下发。
    };

    // 供遥测线程读取的状态快照。
    struct State {
        bool present = false;   // 最近 500 ms 内轮询成功（设备在线）。
        bool moving = false;    // 设备目标与实测开度差超过 0.5%（近似运动判定）。
        uint32_t error = 0;     // 设备错误码（寄存器 0x002F，0 表示无错误）。
        double position = 0.0;  // 实测开度 [%]。
        double target = 0.0;    // 设备内目标开度 [%]（寄存器 0x0010 回读）。
        double force = 0.0;     // 夹持力回读 [%]（寄存器 0x0012）。
        uint64_t age_ns = 0;    // 距最近一次成功轮询的时间 [ns]；无成功记录时为最大值。
    };

    // 功能：绑定串口设备路径，不打开串口；start() 后由工作线程打开并自动重试。
    // 输入：device - 串口路径；cpu_affinity - 工作线程绑定的 CPU 核，<0 表示不绑定。
    explicit Tg9801Gripper(std::string device, int cpu_affinity = -1);

    // 功能：停止工作线程并关闭串口。
    ~Tg9801Gripper();

    // 功能：启动轮询线程；返回是否成功创建线程。串口不在线由 snapshot() 反映，不影响返回值。
    bool start();

    // 功能：停止轮询线程并关闭串口；可重复调用。
    void stop();

    // 功能：提交最新运动指令（覆盖未执行的旧指令），返回是否已入队。
    // 参数：command - 指令内容，单位 [%]。线程安全，不阻塞串口。
    bool submit(const Command& command);

    // 功能：读取状态快照。参数：now_ns - 当前单调时钟 [ns]。线程安全，不访问串口。
    State snapshot(uint64_t now_ns) const;

    // 功能：夹爪当前是否在线（最近 500 ms 内轮询成功）。
    bool available() const;

private:
    // 功能：工作线程主体：开串口、10 Hz 全量轮询、离线 1 Hz 探测、应用新指令。
    void run();

    // 功能：以 115200 8N1 原始模式打开串口；失败返回 false。
    bool openPort();

    // 功能：关闭串口（若已打开）。
    void closePort();

    // 功能：一次 Modbus 事务：清输入、写请求、读定长应答并校验 CRC/从站号。
    // 返回 false 表示写超时、读超时、CRC 错或异常应答；成功后会插入 5 ms 帧间隔。
    bool transact(const uint8_t* request, size_t request_len, uint8_t* response,
                  size_t response_len);

    // 功能：FC03 读保持寄存器。参数：address - 起始寄存器；count - 数量（≤8）；
    // values - 输出数组。返回是否成功。
    bool readRegisters(uint16_t address, uint16_t count, uint16_t* values);

    // 功能：FC06 写单个寄存器。返回设备回显是否匹配。
    bool writeRegister(uint16_t address, uint16_t value);

    // 功能：FC16 写多个连续寄存器。返回设备回显是否匹配。
    bool writeRegisters(uint16_t address, uint16_t count, const uint16_t* values);

    // 功能：把指令换算为原始值并下发（可选力度、速度+位置块）。
    // 返回全部写入是否成功；失败时调用方保持指令未确认状态以便下周期重试。
    bool applyCommand(const Command& command);

    // 功能：在 stop_ 置位前按毫秒分段休眠，避免停止时长时间阻塞。
    void sleepInterruptible(int timeout_ms);

    std::string device_;                  // 串口设备路径，如 /dev/ttyS4。
    int cpu_affinity_ = -1;               // 工作线程绑定的 CPU 核；<0 表示不绑定。
    int fd_ = -1;                         // 串口文件描述符，-1 表示未打开。
    std::atomic<bool> stop_{false};       // 线程停止标志。
    std::thread thread_;                  // 轮询线程。

    mutable std::mutex mutex_;            // 保护 command_ 与 state_ 的短临界区。
    Command command_;                     // 最新待执行指令。
    uint64_t command_seq_ = 0;            // 指令入队序号，仅 submit 递增。
    uint64_t applied_seq_ = 0;            // 已成功下发的指令序号。
    State state_;                         // 最近一次全量轮询的状态。
    uint64_t last_ok_ns_ = 0;             // 最近一次成功轮询时刻 [ns]。
    bool online_ = false;                 // 仅工作线程访问的在线状态。
    int failures_ = 0;                    // 连续失败次数，达到 3 次判定离线。
    Command active_command_;              // 已成功下发的指令（仅工作线程访问）。
    bool has_active_command_ = false;     // active_command_ 是否有效；每周期重发防止设备自行闭合。
};

#endif  // ARM_BOT_TOOLS_GRIPPER_MODBUS_HPP
