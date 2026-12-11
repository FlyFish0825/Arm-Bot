// L2 实时控制层的最小双臂入口：两个独立 ArmController 实例 + L1 统一回调适配。
// 职责：同一 500 Hz 回调内顺序计算左右臂，各自维护独立参考状态与目标；
//       输出 14 轴关节位置指令（左臂前 JointCount 轴，右臂后 JointCount 轴）。
// 实时性：callback/control 在 L1 实时线程内执行，不分配堆内存、不加锁、不阻塞。
// 说明：左右臂顺序执行而非并行，便于后续加入双臂互碰撞约束时保证数据一致性。
#pragma once

#include "control/arm_controller.hpp"

#include <cstddef>

namespace arm_control {

// 双臂控制器：模板参数 JointCount 为单臂关节数（本项目为 7，总计 14 轴）。
// 线程约定：setTarget 通过 left()/right() 返回的控制器由外部单一线程调用；
//           callback 由 L1 实时线程调用；finish 查询可任意线程读取。
template <size_t JointCount>
class DualArmControl {
public:
    // 双臂配置：左右臂各自独立，互不共享参数与状态。
    struct Config {
        typename ArmController<JointCount>::Config left;   // 左臂配置。
        typename ArmController<JointCount>::Config right;  // 右臂配置。
    };

    // 功能：构造双臂控制器（左右臂独立实例）。
    // 输入：config - 左右臂各自的控制周期、限速与阈值配置。
    // 输出：未跟踪目标的控制器；配置非法时抛出 std::invalid_argument。
    explicit DualArmControl(const Config& config) : left_(config.left), right_(config.right) {}

    // 功能：访问左臂控制器（用于设置目标或查询到位状态）。
    // 输入：无。输出：左臂控制器引用。
    ArmController<JointCount>& left() { return left_; }

    // 功能：访问右臂控制器（用于设置目标或查询到位状态）。
    // 输入：无。输出：右臂控制器引用。
    ArmController<JointCount>& right() { return right_; }

    // 功能：执行一拍双臂控制并把指令写入 14 轴数组。
    // 输入：states - 至少 2×JointCount 个关节状态（先左臂后右臂）；
    //       commands - 至少 2×JointCount 个指令数组，函数覆写前 2×JointCount 项。
    // 输出：无。
    void control(const arm_hal::JointState* states, arm_hal::JointCommand* commands) {
        left_.control(states, commands);
        right_.control(states + JointCount, commands + JointCount);
    }

    // 功能：L1 周期回调适配入口（可直接传给 ArmHal::start）。
    // 输入：user - DualArmControl 实例指针；states - 本拍全部关节状态；
    //       commands - 本拍指令输出；count - 关节总数（应 >= 2×JointCount）。
    // 输出：无；关节数不足时把全部指令置为无效，超出双臂的关节保持无效。
    // 实时性：不得分配堆内存、不得阻塞。
    static void callback(void* user, const arm_hal::JointState* states,
                         arm_hal::JointCommand* commands, size_t count) {
        auto* self = static_cast<DualArmControl*>(user);
        if (self == nullptr || states == nullptr || commands == nullptr ||
            count < 2 * JointCount) {
            if (commands != nullptr) {
                for (size_t i = 0; i < count; ++i) {
                    commands[i].valid = false;
                }
            }
            return;
        }
        self->control(states, commands);
        // 超出双臂范围的关节不产生运动指令，由 L1 按无效指令处理。
        for (size_t i = 2 * JointCount; i < count; ++i) {
            commands[i].valid = false;
        }
    }

private:
    ArmController<JointCount> left_;   // 左臂独立控制器。
    ArmController<JointCount> right_;  // 右臂独立控制器。
};

}  // namespace arm_control
