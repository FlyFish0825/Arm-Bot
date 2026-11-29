// 关节空间时间最优位置插补控制器封装（基于 Ruckig）：
// 在位置、速度、加速度与加加速度（jerk）约束下逐拍生成平滑的关节参考轨迹，并校验全段位置限位。
#pragma once

#include "arm_ctrl/ctrl_types.hpp"

#include <memory>

namespace arm_ctrl {

// 单个控制周期的关节运动学参考状态（位置、速度、加速度）。
template <int JointCount>
struct JointMotionStateFor {
    JointVecFor<JointCount> q = JointVecFor<JointCount>::Zero();    // 关节位置 [rad]。
    JointVecFor<JointCount> dq = JointVecFor<JointCount>::Zero();   // 关节角速度 [rad/s]。
    JointVecFor<JointCount> ddq = JointVecFor<JointCount>::Zero();  // 关节角加速度 [rad/s²]。
};

// 默认六轴关节运动状态类型别名。
using JointMotionState = JointMotionStateFor<kArmDof>;

// 位置插补单步更新返回状态枚举。
enum class PositionStepStatus {
    Working,        // 轨迹正在进行中，尚未到达目标点。
    Finished,       // 本拍已精确到达目标位置且速度/加速度归零。
    NotReady,       // 尚未通过 reset() 成功初始化状态，无法生成轨迹。
    PositionLimit,  // 规划出的整段轨迹极值超出允许的位置上下限 [q_min, q_max]。
    SolverFailure   // 底层 Ruckig 求解器报错或输入约束不可行。
};

namespace detail {

// 预分配 Ruckig 实例与极值检查缓冲区的后端封装类（通过 PIMPL 隐藏 Ruckig 头文件）。
// 构造后运行期不分配堆内存；非线程安全。
class PositionBackend {
public:
    // 功能：构造并校验控制周期及各轴运动学上下限，初始化 Ruckig 在线轨迹生成器。
    // 输入：
    //   dt_s             - 控制周期 [s]（须 > 0）；
    //   q_min / q_max    - 各轴位置下限与上限 [rad]（须满足 q_min < q_max）；
    //   max_velocity     - 各轴最大速度 [rad/s]（须 > 0）；
    //   max_acceleration - 各轴最大加速度 [rad/s²]（须 > 0）；
    //   max_jerk         - 各轴最大加加速度 [rad/s³]（须 > 0）。
    // 输出：构造完成的后端实例；任一参数非法或非有限时抛出 std::invalid_argument。
    PositionBackend(double dt_s, Eigen::Ref<const Eigen::VectorXd> q_min,
                    Eigen::Ref<const Eigen::VectorXd> q_max, Eigen::Ref<const Eigen::VectorXd> max_velocity,
                    Eigen::Ref<const Eigen::VectorXd> max_acceleration, Eigen::Ref<const Eigen::VectorXd> max_jerk);
    ~PositionBackend();

    // 功能：从实测或估计的当前运动状态重建插补起点，并校验输入是否合法。
    // 输入：q - 当前位置 [rad]；dq - 当前速度 [rad/s]；ddq - 当前加速度 [rad/s²]。
    // 输出：状态在限位内且通过 Ruckig 输入校验返回 true（并置就绪状态），否则返回 false。
    bool reset(Eigen::Ref<const Eigen::VectorXd> q, Eigen::Ref<const Eigen::VectorXd> dq,
               Eigen::Ref<const Eigen::VectorXd> ddq);

    // 功能：设置新的关节目标位置（目标速度与目标加速度默认设为零）。
    // 输入：q_target - 目标关节位置 [rad]。
    // 输出：已就绪且目标在位置限位内返回 true，否则返回 false（保持原目标不变）。
    bool setTarget(Eigen::Ref<const Eigen::VectorXd> q_target);

    // 功能：推进一个控制周期 dt_s，计算下一拍关节位置、速度与加速度，并校核全段极值是否越界。
    // 输入：无（使用内部当前状态与目标位置）。
    // 输出：
    //   q, dq, ddq - 成功时写入下一拍参考位置 [rad]、速度 [rad/s] 与加速度 [rad/s²]；
    //   返回值     - PositionStepStatus（Working / Finished / NotReady / PositionLimit / SolverFailure）。
    PositionStepStatus update(Eigen::Ref<Eigen::VectorXd> q, Eigen::Ref<Eigen::VectorXd> dq,
                              Eigen::Ref<Eigen::VectorXd> ddq);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;  // 隐藏 Ruckig 实例与定尺寸缓冲。
};

}  // namespace detail

// 关节空间多轴同步位置插补控制器模板类（按轴数 JointCount 提供强类型定长接口）。
template <int JointCount>
class PositionControllerFor {
    static_assert(JointCount > 0, "JointCount must be positive");

public:
    using State = JointMotionStateFor<JointCount>;   // 关节位置/速度/加速度状态类型。
    using Limits = JointLimitsFor<JointCount>;       // 关节位置/速度/加速度/jerk 限位类型。

    // 功能：构造指定控制周期与关节运动约束的插补控制器。
    // 输入：dt_s - 控制步长 [s]；limits - 各轴上下限与动力学约束。
    // 输出：未就绪状态的控制器（开始 update 前须先调用 reset()）。
    PositionControllerFor(double dt_s, const Limits& limits)
        : backend_(dt_s, limits.position_min, limits.position_max, limits.max_velocity,
                   limits.max_acceleration, limits.max_jerk) {}

    // 功能：从实测或估计的 q/dq/ddq 重建插补初态（用于上电启动、切模式或异常恢复）。
    // 输入：current - 当前关节运动状态。
    // 输出：初态合法且通过校验返回 true，否则返回 false。
    bool reset(const State& current) { return backend_.reset(current.q, current.dq, current.ddq); }

    // 功能：更新静止终点目标位置（终点速度和加速度均为零）。
    // 输入：q_target - 期望到达的关节位置 [rad]。
    // 输出：控制器已就绪且目标在位置限位内返回 true，否则返回 false。
    bool setTarget(const JointVecFor<JointCount>& q_target) { return backend_.setTarget(q_target); }

    // 功能：推进一个周期，生成下一拍满足全部约束的平滑关节参考。
    // 输入：无（内部推进状态）。
    // 输出：output - 成功时填入下一拍 q/dq/ddq；返回值 - 单步执行状态。
    PositionStepStatus update(State& output) { return backend_.update(output.q, output.dq, output.ddq); }

private:
    detail::PositionBackend backend_;  // 底层 Ruckig 插补后端。
};

// 默认六轴位置插补控制器类型别名。
using PositionController = PositionControllerFor<kArmDof>;

}  // namespace arm_ctrl
