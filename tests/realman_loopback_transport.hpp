// 睿尔曼关节模块环回模拟传输：在内存中模拟一条 CANFD 总线与若干关节模块，
// 用于在没有硬件的情况下验证驱动协议打包/解析、单位换算与实时循环行为。
// 模拟内容：内存控制表读写、位置/速度/电流伺服指令与反馈帧、状态查询与状态反馈帧。
// 运行期零堆分配：模块状态与应答队列都用固定数组，便于验证实时线程不分配堆内存。
#pragma once

#include "hal/can_transport.hpp"

#include <cstdint>
#include <mutex>
#include <vector>

namespace hal_test {

// 单个模拟关节模块的内部状态。
struct SimulatedModule {
    uint16_t registers[0x92] = {};   // 内存控制表，按协议默认值初始化。
    int32_t position_raw = 0;        // 当前位置原始值，单位 0.0001°。
    int32_t target_position_raw = 0;  // 目标位置原始值，单位 0.0001°。
    int32_t target_speed_raw = 0;    // 目标速度原始值，单位 0.002 RPM。
    int32_t target_current_raw = 0;  // 目标电流原始值，单位 mA。
    int32_t speed_raw = 0;           // 反馈速度原始值，单位 0.02 RPM。
    int32_t current_raw = 0;         // 反馈电流原始值，单位 mA。
};

// 环回模拟传输实现：把收到的指令帧按睿尔曼协议处理后把应答帧放进接收队列。
class RealManLoopbackTransport final : public arm_hal::ICanFdTransport {
public:
    // 模拟总线支持的最大模块数（模块 ID 取值 0~30）。
    static constexpr size_t kMaxModules = 31;
    // 应答帧环形队列容量；队列满时丢弃最旧的应答帧。
    static constexpr size_t kReplyQueueSize = 64;

    // 功能：构造一条包含若干关节模块的模拟总线。
    // 输入：joint_ids - 模拟的模块 ID 列表（1~30）。
    // 输出：未打开的模拟传输实例。
    explicit RealManLoopbackTransport(const std::vector<uint8_t>& joint_ids);

    // ---- ICanFdTransport 接口 ----
    bool open() override;    // 打开模拟总线。
    void close() override;   // 关闭模拟总线并清空接收队列。
    bool isOpen() const override;  // 查询模拟总线是否已打开。
    // 功能：处理一帧指令并生成对应应答帧；未打开时返回 false。
    bool send(const arm_hal::CanFdFrame& frame, uint32_t timeout_us) override;
    // 功能：从接收队列取一帧应答；队列为空时最多等待 timeout_us。
    bool receive(arm_hal::CanFdFrame& frame, uint32_t timeout_us) override;

    // ---- 测试辅助接口 ----
    // 功能：控制是否丢弃全部应答帧，用于验证驱动超时处理。
    // 输入：drop - true 表示不生成任何应答。输出：无。
    void setDropResponses(bool drop);

    // 功能：只丢弃诊断状态应答帧（ID+0x700），伺服反馈照常返回。
    // 输入：drop - true 表示不生成状态反馈应答。输出：无。
    void setDropStateFeedback(bool drop);

    // 功能：给指定模块注入故障码（同时写入错误寄存器与反馈帧）。
    // 输入：joint_id - 模块 ID；fault_code - 16 位错误码。输出：无。
    void setFaultCode(uint8_t joint_id, uint16_t fault_code);

    // 功能：注入不可清除的故障码：写清除错误标志也不会清零，用于验证使能失败回滚。
    // 输入：joint_id - 模块 ID；fault_code - 16 位错误码。输出：无。
    void setPersistentFault(uint8_t joint_id, uint16_t fault_code);

    // 功能：读取指定模块最近一次收到的伺服指令目标原始值。
    // 输入：joint_id - 模块 ID。输出：目标原始值（位置 0.0001°/速度 0.002 RPM/电流 mA）。
    int32_t lastServoTargetRaw(uint8_t joint_id) const;

    // 功能：直接设置指定模块的当前位置原始值。
    // 输入：joint_id - 模块 ID；position_raw - 位置原始值（0.0001°）。输出：无。
    void setPositionRaw(uint8_t joint_id, int32_t position_raw);

    // 功能：直接写指定模块的内存控制表寄存器（绕过协议，用于搭建测试初态）。
    // 输入：joint_id - 模块 ID；index - 寄存器索引；value - 寄存器值。输出：无。
    void setRegister(uint8_t joint_id, uint8_t index, uint16_t value);

    // 功能：读取指定模块的内存控制表寄存器。
    // 输入：joint_id - 模块 ID；index - 寄存器索引。输出：寄存器值；模块不存在时返回 0。
    uint16_t registerValue(uint8_t joint_id, uint8_t index) const;

    // 功能：读取指定模块的当前位置原始值。
    // 输入：joint_id - 模块 ID。输出：位置原始值（0.0001°）；模块不存在时返回 0。
    int32_t positionRaw(uint8_t joint_id) const;

    // 功能：查询接收队列中尚未取走的应答帧数量。
    // 输入：无。输出：待取应答帧数。
    size_t pendingResponses() const;

    // 功能：查询累计收到的指令帧数量。
    // 输入：无。输出：指令帧计数。
    size_t sentFrameCount() const;

private:
    // 功能：按协议分发一帧指令（读写寄存器、伺服指令、状态查询）并生成应答。
    // 输入：frame - 指令帧。输出：无。
    void handleFrame(const arm_hal::CanFdFrame& frame);

    // 功能：处理内存控制表读指令并生成应答帧。
    // 输入：module_id - 模块 ID；frame - 指令帧。输出：无。
    void handleRead(uint8_t module_id, const arm_hal::CanFdFrame& frame);

    // 功能：处理内存控制表写指令并生成应答帧。
    // 输入：module_id - 模块 ID；frame - 指令帧。输出：无。
    void handleWrite(uint8_t module_id, const arm_hal::CanFdFrame& frame);

    // 功能：处理伺服指令帧，推进一次运动仿真并生成伺服反馈帧。
    // 输入：module_id - 模块 ID；offset - 指令帧 ID 偏移（0x200/0x300/0x400）；frame - 指令帧。输出：无。
    void handleServo(uint8_t module_id, uint32_t offset, const arm_hal::CanFdFrame& frame);

    // 功能：处理状态查询指令并生成状态反馈帧。
    // 输入：module_id - 模块 ID。输出：无。
    void handleStateQuery(uint8_t module_id);

    // 功能：推进一个 1 ms 控制周期的运动仿真（位置跟随、速度与电流反馈）。
    // 输入：module - 模块状态。输出：无。
    void stepSimulation(SimulatedModule& module);

    // 功能：把一帧应答放进接收队列（丢弃开关打开时不入队）。
    // 输入：frame - 应答帧。输出：无。
    void pushReply(const arm_hal::CanFdFrame& frame);

    mutable std::mutex mutex_;               // 保护全部内部状态（测试代码，允许加锁）。
    SimulatedModule modules_[kMaxModules];   // 按模块 ID 索引的模块状态。
    bool present_[kMaxModules] = {};         // 该 ID 上是否存在模拟模块。
    bool persistent_fault_[kMaxModules] = {};  // 该模块的故障是否不可清除。
    int32_t last_servo_target_[kMaxModules] = {};  // 各模块最近一次伺服指令目标原始值。
    arm_hal::CanFdFrame replies_[kReplyQueueSize];  // 应答帧环形队列。
    size_t reply_head_ = 0;                  // 队列头指针。
    size_t reply_tail_ = 0;                  // 队列尾指针。
    size_t reply_count_ = 0;                 // 队列中待取走的应答帧数量。
    bool open_ = false;                      // 模拟总线是否已打开。
    bool drop_responses_ = false;            // 是否丢弃全部应答帧。
    bool drop_state_feedback_ = false;       // 是否只丢弃诊断状态应答帧。
    size_t sent_frames_ = 0;                 // 累计收到的指令帧数量。
};

}  // namespace hal_test
