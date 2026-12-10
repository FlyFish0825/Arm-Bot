// ArmBot 上位机通信协议（ABCP）V1.0 —— 协议接口定义。
// 本文件只定义：协议版本、消息类型、负载字段、单位、结果码与会话规则；
// 不含任何编解码实现（见后续 protocol_codec）。
//
// 传输布局：
//   TCP 5700  管理通道：HELLO / 心跳 / 能力与状态查询 / 模式与使能请求 / 执行结果 / 故障事件
//   UDP 5701  运动指令：14 关节位置或速度目标，最新值语义
//   UDP 5702  状态反馈：运动遥测（50 Hz）/ 关节诊断（1~5 Hz）/ 系统诊断（10~50 Hz）
//
// 线路格式（全部网络字节序，大端）：
//   +--------+---------+--------------+-------------+----------+------------+------------+
//   | magic  | version | message_type | payload_size| sequence | session_id | timestamp  |
//   | u32    | u16     | u16          | u32         | u32      | u64        | u64        |
//   +--------+---------+--------------+-------------+----------+------------+------------+
//   | payload (payload_size 字节) | crc32c (u32, 覆盖包头+负载) | auth_tag (u8[32], 仅控制类) |
//
// 认证约定：
//   - 控制类消息 = 全部 TCP 管理消息 + 两条 UDP 运动指令，必须携带 HMAC-SHA256 认证标签；
//   - 遥测消息只带 CRC32C，不带认证标签（单向流，接收方自行校验来源网络）。
//   - UDP 单包总长不超过 1200 字节，避免 IP 分片。
//
// 会话规则（ControlSession）：
//   1. 仅配置白名单中的 Mini PC 可申请会话（默认 192.168.3.210，Jetson 192.168.3.220 仅观测）。
//   2. HELLO 认证成功后由 RK3506 生成 session_id；TCP 断开立即废止会话与运动权限。
//   3. UDP 运动指令必须携带有效 session_id，序号严格递增，旧包/重包丢弃。
//   4. 运动指令有效期从 RK3506 本地收到时刻起算，发送端 timestamp_ns 仅用于诊断。
//   5. 运动超时进入本地受控停止；重连后必须重新建立会话，不自动恢复旧运动。
#pragma once

#include <cstddef>
#include <cstdint>

namespace abcp {

// ---- 版本与常量 ----

constexpr uint32_t kMagic = 0x41424350;    // 'A''B''C''P'，网络字节序写入。
constexpr uint16_t kVersion = 0x0100;      // ABCP V1.0；不兼容修改必须提升主版本。
constexpr size_t kJointCount = 14;         // 双臂关节总数（左 7 + 右 7）。

constexpr uint16_t kTcpManagementPort = 5700;   // TCP 管理通道默认端口。
constexpr uint16_t kUdpMotionPort = 5701;       // UDP 运动指令默认端口。
constexpr uint16_t kUdpTelemetryPort = 5702;    // UDP 遥测默认端口；端口均可在配置中修改。

constexpr size_t kHeaderBytes = 32;        // 固定包头长度。
constexpr size_t kCrcBytes = 4;            // CRC32C 字段长度。
constexpr size_t kAuthTagBytes = 32;       // HMAC-SHA256 标签长度（仅控制类消息）。
constexpr size_t kControlOverheadBytes = kHeaderBytes + kCrcBytes + kAuthTagBytes;  // 68。
constexpr size_t kTelemetryOverheadBytes = kHeaderBytes + kCrcBytes;                // 36。
constexpr size_t kMaxDatagramBytes = 1200; // UDP 单包上限（含包头与校验）。

constexpr uint32_t kDefaultMotionRateHz = 100;     // 上位机运动指令建议频率。
constexpr uint32_t kDefaultTelemetryRateHz = 50;   // 运动遥测建议频率。
constexpr uint32_t kDefaultHeartbeatHz = 1;        // 心跳建议频率。
constexpr uint32_t kDefaultMotionValidityMs = 50;  // 运动指令默认有效期。
constexpr uint32_t kDefaultRealtimePeriodUs = 2000;  // 实时控制周期默认 500 Hz。

// 包头（32 字节，网络字节序）。
struct MessageHeader {
    uint32_t magic = kMagic;              // 协议魔数。
    uint16_t version = kVersion;          // 协议版本。
    uint16_t message_type = 0;            // MessageType。
    uint32_t payload_size = 0;            // 负载字节数（不含包头/CRC/认证标签）。
    uint32_t sequence = 0;                // 消息序号：管理消息每连接递增；运动指令为运动序号；遥测为快照序号。
    uint64_t session_id = 0;              // 会话标识：HELLO_ACK 之后由服务端分配，运动指令必须携带。
    uint64_t timestamp_ns = 0;            // 发送端单调时钟时间戳 [ns]，仅用于诊断，不参与超时计算。
};

// ---- 消息类型 ----
// 0x00xx = TCP 管理；0x01xx = UDP 运动；0x02xx = UDP 遥测。
enum class MessageType : uint16_t {
    // TCP 管理通道。
    Hello = 0x0001,             // Mini PC → RK3506：建立会话（携带协议版本与客户端角色）。
    HelloAck = 0x0002,          // RK3506 → Mini PC：接受结果；session_id 在包头中。
    Heartbeat = 0x0003,         // 双向：1 Hz 保活；超过 heartbeat_timeout 断开会话。
    HeartbeatAck = 0x0004,      // 对端 → 心跳方：确认存活。
    GetCapabilities = 0x0010,   // Mini PC → RK3506：查询关节数与支持的模式。
    Capabilities = 0x0011,      // RK3506 → Mini PC：能力描述。
    GetStatus = 0x0012,         // Mini PC → RK3506：查询安全状态与实时统计。
    StatusSnapshot = 0x0013,    // RK3506 → Mini PC：状态快照。
    SetMode = 0x0020,           // Mini PC → RK3506：请求切换控制模式（经安全状态机执行）。
    ArmRequest = 0x0021,        // Mini PC → RK3506：请求使能。
    DisarmRequest = 0x0022,     // Mini PC → RK3506：请求去使能。
    StopRequest = 0x0023,       // Mini PC → RK3506：请求受控停止。
    ResetFault = 0x0024,        // Mini PC → RK3506：请求故障复位。
    CommandResult = 0x0030,     // RK3506 → Mini PC：任一管理请求的执行结果。
    FaultEvent = 0x0031,        // RK3506 → Mini PC：故障事件主动通知。

    // UDP 运动指令（完整 14 关节原子更新；不开放单关节增量，避免双臂时刻不一致）。
    JointPositionSetpoint = 0x0100,  // 目标单位 [rad]。
    JointVelocitySetpoint = 0x0101,  // 目标单位 [rad/s]。

    // UDP 遥测（单向流式，接收方随时可加入/退出）。
    JointMotionTelemetry = 0x0200,       // 50 Hz：位置/速度/电流/反馈年龄。
    JointDiagnosticsTelemetry = 0x0201,  // 1~5 Hz：温度/电压/故障码。
    SystemDiagnosticsTelemetry = 0x0202, // 10~50 Hz：周期耗时/抖动/超时/CAN 错误。
};

// 客户端角色：只有 MiniPc 具备运动控制权限；JetsonObserver 仅可查询。
enum class ClientRole : uint8_t {
    MiniPc = 1,        // 唯一运动指令出口。
    JetsonObserver = 2 // 只读观测，不可申请使能/模式/运动。
};

// 控制模式：V1 只开放位置与速度；力矩模式待电流-力矩标定完成后另行定义。
enum class ControlMode : uint8_t {
    Disabled = 0,      // 未使能或安全状态不允许运动。
    JointPosition = 1, // 关节位置模式，目标单位 [rad]。
    JointVelocity = 2, // 关节速度模式，目标单位 [rad/s]。
};

// 管理请求的执行状态（随时间推进：RECEIVED → ACCEPTED → COMPLETED / REJECTED）。
enum class CommandState : uint8_t {
    Received = 0,  // 请求已收到，尚未进入安全状态机。
    Accepted = 1,  // 安全状态机允许执行，指令已下发。
    Completed = 2, // 执行完成（如使能成功）。
    Rejected = 3,  // 拒绝执行，原因见 RejectReason。
};

// 拒绝原因码。
enum class RejectReason : uint8_t {
    None = 0,            // 无拒绝。
    NotAuthenticated,    // 未建立会话或认证失败。
    WrongRole,           // 角色无权限（如 Jetson 请求运动控制）。
    WrongMode,           // 当前模式与请求不符（UDP 消息类型与 SET_MODE 不一致）。
    NotArmed,            // 未使能。
    SafetyLocked,        // 安全状态机处于 Fault / EmergencyStop 锁定。
    InvalidArgument,     // 参数非法（关节数、范围、非有限值）。
    StaleSequence,       // 运动序号不新，旧包丢弃。
    Expired,             // 运动指令有效期已过。
    Timeout,             // 请求在时限内未完成。
    Busy,                // 上一请求未完成。
    Unsupported,         // 能力不支持（如力矩模式）。
};

// 安全状态码（与 ArmHal::SafetyState 一一对应）。
enum class SafetyStateCode : uint8_t {
    Uninitialized = 0, // 尚未初始化。
    Idle = 1,          // 已初始化、未使能。
    Ready = 2,         // 已使能、可运动。
    Fault = 3,         // 故障锁定。
    EmergencyStop = 4, // 急停锁定。
};

// 能力位（Capabilities.mode_bits）。
constexpr uint8_t kModeBitJointPosition = 1u << 0;  // 支持关节位置模式。
constexpr uint8_t kModeBitJointVelocity = 1u << 1;  // 支持关节速度模式。

// ---- 负载结构（逻辑字段；序列化规则由 protocol_codec 实现） ----
// 注意：以下结构体只描述字段与单位，禁止直接 memcpy 到网络。

// HELLO：建立会话。
// 线路大小：4 字节。
struct HelloPayload {
    uint16_t protocol_version = kVersion;  // 客户端协议版本；不一致时服务端拒绝。
    uint8_t client_role = 0;               // ClientRole。
    uint8_t reserved = 0;                  // 置 0。
};

// HELLO_ACK：会话建立结果；session_id 在包头中。
// 线路大小：4 字节。
struct HelloAckPayload {
    uint8_t state = 0;         // CommandState：Completed 表示接受。
    uint8_t reject_reason = 0; // RejectReason。
    uint16_t server_version = kVersion;  // 服务端协议版本。
};

// HEARTBEAT / HEARTBEAT_ACK：无负载（0 字节），时间戳取包头。

// GET_CAPABILITIES：无负载（0 字节）。

// CAPABILITIES：硬件能力描述。
// 线路大小：12 字节。
struct CapabilitiesPayload {
    uint16_t joint_count = kJointCount;    // 关节数。
    uint8_t mode_bits = 0;                 // 支持的模式位掩码。
    uint8_t reserved = 0;                  // 置 0。
    uint32_t realtime_period_us = kDefaultRealtimePeriodUs;  // 实时控制周期 [us]。
    uint16_t max_motion_rate_hz = 0;       // 服务端接受的最大运动指令频率 [Hz]。
    uint16_t reserved2 = 0;                // 置 0。
};

// GET_STATUS：无负载（0 字节）。

// STATUS_SNAPSHOT：状态快照。
// 线路大小：16 字节。
struct StatusSnapshotPayload {
    uint8_t safety_state = 0;   // SafetyStateCode。
    uint8_t control_mode = 0;   // ControlMode。
    uint8_t armed = 0;          // 1 表示已使能（SafetyStateCode::Ready）。
    uint8_t reserved = 0;       // 置 0。
    float loop_period_us = 0.0f;  // 当前控制周期 [us]。
    uint64_t loop_count = 0;      // 已执行的控制拍数（诊断用）。
};

// SET_MODE：请求切换模式。
// 线路大小：4 字节。
struct SetModePayload {
    uint8_t mode = 0;      // ControlMode；只接受 JointPosition / JointVelocity。
    uint8_t reserved[3] = {0, 0, 0};  // 置 0。
};

// ARM_REQUEST / DISARM_REQUEST / STOP_REQUEST / RESET_FAULT：无负载（0 字节）。
// 执行结果统一通过 COMMAND_RESULT 返回。

// COMMAND_RESULT：管理请求的执行结果。
// 线路大小：4 字节。
struct CommandResultPayload {
    uint16_t request_type = 0;  // 对应请求的 MessageType（如 SetMode / ArmRequest）。
    uint8_t state = 0;          // CommandState。
    uint8_t reject_reason = 0;  // RejectReason。
};

// FAULT_EVENT：故障主动通知。
// 线路大小：8 字节。
struct FaultEventPayload {
    uint32_t fault_code = 0;    // 原始故障码（位定义随驱动器）。
    uint8_t safety_state = 0;   // SafetyStateCode。
    uint8_t reserved[3] = {0, 0, 0};  // 置 0。
};

// JOINT_POSITION_SETPOINT / JOINT_VELOCITY_SETPOINT：运动指令。
// 线路大小：4 + 14 × 8 = 116 字节。
// 序号使用包头 sequence 字段（与统一包头一致；负载不重复），必须严格递增。
struct JointSetpointPayload {
    uint32_t valid_for_ms = kDefaultMotionValidityMs;  // 有效期 [ms]，从服务端收到时刻起算。
    double target[kJointCount] = {};  // 目标：位置模式 [rad]，速度模式 [rad/s]。
};

// JOINT_MOTION_TELEMETRY：运动遥测（建议 50 Hz）。
// 线路大小：4 + 14 × 32 = 452 字节。
struct JointMotionTelemetryPayload {
    uint8_t safety_state = 0;  // SafetyStateCode。
    uint8_t control_mode = 0;  // ControlMode。
    uint16_t reserved = 0;     // 置 0。
    struct Joint {
        double position_rad = 0.0;    // 关节位置 [rad]。
        double velocity_rad_s = 0.0;  // 关节速度 [rad/s]。
        double current_a = 0.0;       // 电机电流反馈 [A]（注意：不是关节力矩）。
        uint32_t feedback_age_us = 0; // 该关节反馈相对本包的年龄 [us]。
        uint8_t flags = 0;            // bit0 数据有效，bit1 已使能。
        uint8_t reserved[3] = {0, 0, 0};  // 置 0。
    } joints[kJointCount] = {};
};

// JOINT_DIAGNOSTICS_TELEMETRY：关节诊断（建议 1~5 Hz）。
// 线路大小：4 + 14 × 20 = 284 字节。
struct JointDiagnosticsTelemetryPayload {
    uint8_t safety_state = 0;  // SafetyStateCode。
    uint8_t reserved[3] = {0, 0, 0};  // 置 0。
    struct Joint {
        float temperature_c = 0.0f;   // 温度 [℃]。
        float voltage_v = 0.0f;       // 电压 [V]。
        uint32_t fault_code = 0;      // 原始故障码。
        uint32_t feedback_age_us = 0; // 诊断数据年龄 [us]。
        uint8_t valid = 0;            // 1 表示本组诊断数据有效。
        uint8_t reserved[3] = {0, 0, 0};  // 置 0。
    } joints[kJointCount] = {};
};

// SYSTEM_DIAGNOSTICS_TELEMETRY：实时系统诊断（建议 10~50 Hz）。
// 线路大小：32 字节。
struct SystemDiagnosticsTelemetryPayload {
    float control_period_us = 0.0f;   // 控制周期 [us]。
    float execution_time_us = 0.0f;   // 平均单拍耗时 [us]。
    float jitter_us = 0.0f;           // 周期抖动（最大周期 − 标称周期）[us]。
    uint32_t deadline_misses = 0;     // 周期超时累计次数。
    uint32_t can_rx_errors = 0;       // CAN 接收错误计数（适配器提供，未接入时置 0）。
    uint32_t can_tx_errors = 0;       // CAN 发送错误计数（同上）。
    uint32_t stale_feedback_count = 0;  // 因反馈过期被拒绝的拍数累计。
    uint8_t safety_state = 0;         // SafetyStateCode。
    uint8_t control_mode = 0;         // ControlMode。
    uint16_t reserved = 0;            // 置 0。
};

// ---- 各消息负载线路长度（供 codec 与测试使用） ----

constexpr size_t kHelloBytes = 4;
constexpr size_t kHelloAckBytes = 4;
constexpr size_t kCapabilitiesBytes = 12;
constexpr size_t kStatusSnapshotBytes = 16;
constexpr size_t kSetModeBytes = 4;
constexpr size_t kCommandResultBytes = 4;
constexpr size_t kFaultEventBytes = 8;
constexpr size_t kJointSetpointBytes = 4 + kJointCount * 8;                  // 116。
constexpr size_t kJointMotionTelemetryBytes = 4 + kJointCount * 32;          // 452。
constexpr size_t kJointDiagnosticsTelemetryBytes = 4 + kJointCount * 20;     // 284。
constexpr size_t kSystemDiagnosticsTelemetryBytes = 32;

// 功能：判断消息类型是否属于控制类（需要 HMAC 认证标签）。
// 输入：type - 消息类型。输出：控制类返回 true；遥测类返回 false。
constexpr bool isControlMessage(MessageType type) {
    return static_cast<uint16_t>(type) < 0x0100 ||
           type == MessageType::JointPositionSetpoint || type == MessageType::JointVelocitySetpoint;
}

}  // namespace abcp
