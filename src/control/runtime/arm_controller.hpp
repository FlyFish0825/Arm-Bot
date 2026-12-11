// L2 运行时组织层的单臂控制器：只负责选择控制策略、调度轨迹播放器与位置控制器。
// 本文件不实现轨迹插值、限幅插值、逆解、PD、动力学或碰撞逻辑。
// 数据流：固定轨迹优先（Motion 层）→ 否则目标跟踪（JointPositionController）。
// 实时性：control() 在 L1 实时线程内调用，不分配堆内存、不加锁、不阻塞。
#pragma once

#include "control/controllers/joint_space/joint_position_controller.hpp"
#include "control/motion/trajectory/fixed_trajectory_player.hpp"
#include "hal/hal_time.hpp"
#include "hal/hal_types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace arm_control {

// 单臂运行时控制器：组织固定轨迹执行与关节位置伺服两种策略。
// 线程约定：轨迹提交/启动/清除与 setTarget 只允许单一非实时线程调用；
//           control() 只由 L1 实时线程调用；查询接口可在任意线程读取。
template <std::size_t JointCount>
class ArmController {
public:
    // 目标跟踪配置（与关节位置控制器共用同一配置类型）。
    using Config = typename JointPositionController<JointCount>::Config;

    // 功能：构造单臂控制器。
    // 输入：config - 位置控制器的周期、限速与阈值配置。
    // 输出：未跟踪目标的控制器；配置非法时抛出 std::invalid_argument。
    explicit ArmController(const Config& config) : position_controller_(config) {}

    // 功能：更新整臂目标位置（固定轨迹执行期间不生效，轨迹清除后恢复）。
    // 输入：target - 各关节目标位置 [rad]。
    // 输出：写入成功返回 true；存在非有限数值时拒绝。
    bool setTarget(const std::array<double, JointCount>& target) {
        return position_controller_.setTarget(target);
    }

    // 功能：执行一拍控制（使用当前单调时钟）。
    // 输入：states - 本臂关节状态；commands - 输出指令数组。输出：无。
    void control(const arm_hal::JointState* states, arm_hal::JointCommand* commands) {
        control(states, commands, arm_hal::steadyNowNs());
    }

    // 功能：执行一拍控制：固定轨迹优先，其次目标跟踪。
    // 输入：states - 本臂关节状态；commands - 输出指令数组；
    //       now_ns - 本拍单调时钟时刻 [ns]（双臂同步时两臂传入同一个值）。
    // 输出：无；commands[i] 写入位置模式指令。
    // 说明：轨迹执行期间 valid 恒为 true，按本地时间推进；
    //       无轨迹或未到开始时间时交给位置控制器做目标跟踪。
    void control(const arm_hal::JointState* states, arm_hal::JointCommand* commands,
                 uint64_t now_ns) {
        JointReference<JointCount> reference;
        if (player_.update(now_ns, reference)) {
            // 轨迹参考同步给位置控制器，保证轨迹结束/清除后的目标跟踪从最终位置继续。
            position_controller_.syncReference(reference.position, reference.velocity);
            for (std::size_t i = 0; i < JointCount; ++i) {
                arm_hal::JointCommand& command = commands[i];
                command.mode = arm_hal::ControlMode::Position;
                command.position = reference.position[i];
                command.velocity = 0.0;
                command.torque = 0.0;
                command.valid = true;
            }
            return;
        }
        position_controller_.step(states, commands);
    }

    // 功能：查询指定关节是否已完成当前策略。
    // 输入：index - 关节序号。输出：轨迹模式下为参考完成；目标跟踪模式为到达目标。
    bool jointFinished(std::size_t index) const {
        if (player_.state() != TrajectoryState::Empty) {
            return player_.isReferenceFinished();
        }
        return position_controller_.jointFinished(index);
    }

    // 功能：查询全部关节是否已完成当前策略。
    // 输入：无。输出：轨迹模式为参考完成；目标跟踪模式为全部到达。
    bool allFinished() const {
        if (player_.state() != TrajectoryState::Empty) {
            return player_.isReferenceFinished();
        }
        return position_controller_.allFinished();
    }

    // ---- 固定轨迹执行接口（单一非实时线程调用；查询可任意线程） ----

    // 功能：提交多维轨迹视图并按关节偏移切片给本臂（双臂联合轨迹用）。
    // 输入：view - 源轨迹视图；joint_offset - 本臂起始关节下标。
    // 输出：成功进入 Loaded 返回 true；状态非 Empty 或数据非法返回 false。
    template <std::size_t SourceJoints>
    bool submitTrajectoryFrom(const JointTrajectoryView<SourceJoints>& view,
                              std::size_t joint_offset) {
        return player_.submitTrajectory(view, joint_offset);
    }

    // 功能：提交单臂轨迹视图。
    // 输入：view - JointCount 维轨迹视图。输出：成功进入 Loaded 返回 true。
    bool submitTrajectory(const JointTrajectoryView<JointCount>& view) {
        return player_.submitTrajectory(view, 0);
    }

    // 功能：以当前时刻启动已加载轨迹。输入：无。输出：成功进入 Scheduled 返回 true。
    bool startNow() { return player_.startNow(); }

    // 功能：指定本地开始时间启动已加载轨迹。
    // 输入：start_time_ns - steady_clock 纳秒时刻。输出：成功进入 Scheduled 返回 true。
    bool startAt(uint64_t start_time_ns) { return player_.startAt(start_time_ns); }

    // 功能：清除轨迹回到 Empty（Running/Scheduled 时拒绝）。
    // 输入：无。输出：清除成功返回 true。
    bool clearTrajectory() { return player_.clearTrajectory(); }

    // 功能：查询轨迹执行状态。输入：无。输出：TrajectoryState。
    TrajectoryState executionState() const { return player_.state(); }

    // 功能：查询执行进度。输入：无。输出：0~1 的进度值。
    double executionProgress() const { return player_.progressPermille() / 1000.0; }

    // 功能：查询当前（或最近一次）轨迹编号。输入：无。输出：trajectory_id。
    uint64_t currentTrajectoryId() const { return player_.trajectoryId(); }

    // 功能：查询参考是否已采样完成（不代表真实机械臂已到位）。
    // 输入：无。输出：Finished 返回 true。
    bool isReferenceFinished() const { return player_.isReferenceFinished(); }

    // 功能：读取最近一次发布的参考状态。
    // 输入：无。输出：reference - 参考副本；尚无参考时返回 false。
    bool copyCurrentReference(JointReference<JointCount>& reference) const {
        return player_.copyCurrentReference(reference);
    }

private:
    FixedTrajectoryPlayer<JointCount> player_;               // Motion 层：固定轨迹执行。
    JointPositionController<JointCount> position_controller_;  // Controllers 层：位置伺服。
};

}  // namespace arm_control
