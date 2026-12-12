// 自定义算法入口，使用与实机相同的关节反馈和指令结构。原生界面 F11 进入，退格键复位。
// 轴序为左 J1～J7、右 J1～J7，电机坐标；位置 [rad]、速度 [rad/s]、力矩 [N·m]。
#pragma once

#include "hal/hal_types.hpp"

#include <array>
#include <cmath>
#include <cstddef>

namespace arm_sim {

// 用户控制器：每次进入此模式时重新构造，可在实例中保存积分、滤波等跨拍状态。
struct UserController {
    // 驱动内环类型。位置、速度、力矩三选一，下方输出须与这里的模式一致。
    static constexpr auto mode = arm_hal::ControlMode::Position;
    std::array<double, 14> initial{};  // 首拍实测的两臂起姿，电机坐标 [rad]。
    bool initialized = false;  // 历史帧恢复时首拍时间可能非零，按实例记录初始化状态。

    // 功能：每个控制周期调用一次；在此替换示例算法，或调用已有 HAL 回调。
    // 输入：states 为本拍各轴反馈，count 为双臂总轴数 14，时间戳为仿真单调时钟 [ns]。
    // 输出：commands 填写本拍各轴指令；无有效反馈时只查询，避免沿用上一拍的有效位。
    void compute(const arm_hal::JointState* states, arm_hal::JointCommand* commands,
                 std::size_t count) {
        // 示例：双臂第 4 关节做周期 4 秒、幅度 0.35 rad 的往复动作，其余关节保持起姿。
        if (count != initial.size()) {
            for (std::size_t i = 0; i < count; ++i) commands[i] = {};
            return;
        }
        const double seconds = states[0].timestamp_ns * 1e-9;
        const double bend = 0.175 * (1.0 - std::cos(1.5707963267948966 * seconds));
        for (std::size_t i = 0; i < count; ++i) {
            auto& command = commands[i];
            command = {};
            command.mode = mode;
            command.valid = states[i].valid && states[i].missed_cycles == 0;
            if (!initialized) initial[i] = states[i].position;
            command.position = initial[i];
            if (i == 3) command.position -= bend;
            if (i == 10) command.position += bend;
        }
        initialized = true;
    }
};

}  // namespace arm_sim
