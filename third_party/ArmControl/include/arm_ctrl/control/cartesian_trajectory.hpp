// 笛卡尔空间直线轨迹（movep）生成器公共接口：
// 在起点与终点工具位姿之间生成"直线平移 + 姿态 slerp"的连续轨迹，并用 Ruckig 单自由度时间缩放
// 保证平移与转动的速度、加速度、加加速度都不超限；输出每拍位姿与世界系旋量，
// 供上层接差分逆运动学、速度 QP 或位置伺服。
// 设计约束：后端通过 PIMPL 隐藏 Ruckig；构造完成后运行期不分配堆内存；非线程安全。
// 坐标系与单位：世界系；位置 [m]、姿态转动向量 [rad]、线速度 [m/s]、角速度 [rad/s]。
#pragma once

#include "arm_ctrl/ctrl_types.hpp"

#include <memory>

namespace arm_ctrl {

// 笛卡尔轨迹运动约束：平移与转动各一组速度/加速度/加加速度上限。
struct CartesianLimits {
    double max_velocity_trans = 0.25;     // 平移速度上限 [m/s]；须 > 0。
    double max_acceleration_trans = 1.0;  // 平移加速度上限 [m/s²]；须 > 0。
    double max_jerk_trans = 10.0;         // 平移加加速度上限 [m/s³]；须 > 0。
    double max_velocity_rot = 1.0;        // 转动速度上限 [rad/s]；须 > 0。
    double max_acceleration_rot = 5.0;    // 转动加速度上限 [rad/s²]；须 > 0。
    double max_jerk_rot = 50.0;           // 转动加加速度上限 [rad/s³]；须 > 0。
};

// 笛卡尔轨迹单步更新返回状态枚举。
enum class CartesianStepStatus {
    Working,        // 轨迹正在进行中，尚未到达终点。
    Finished,       // 本拍已到达终点并停稳（速度、加速度为零）。
    NotReady,       // 尚未通过 reset() 成功初始化，无法生成轨迹。
    SolverFailure   // 底层时间缩放求解失败，本拍输出无效。
};

namespace detail {

// 预分配 Ruckig 单自由度实例与路径参数的笛卡尔轨迹后端（通过 PIMPL 隐藏 Ruckig 头文件）。
// 构造后运行期不分配堆内存；非线程安全。
class CartesianTrajectoryBackend {
public:
    // 功能：构造并校验控制周期与笛卡尔运动约束，初始化单自由度时间缩放器。
    // 输入：dt_s - 控制周期 [s]（须 > 0）；limits - 平移/转动速度、加速度、jerk 上限（须全部 > 0）。
    // 输出：构造完成的后端实例；任一参数非法或非有限时抛出 std::invalid_argument。
    CartesianTrajectoryBackend(double dt_s, const CartesianLimits& limits);
    ~CartesianTrajectoryBackend();

    // 功能：以当前工具位姿建立轨迹起点（速度与加速度按零处理），置为就绪。
    // 输入：current - 当前工具世界系位姿 [m]/[rad]。
    // 输出：位姿有限返回 true 并置就绪；含非有限值返回 false（保持原状态）。
    bool reset(const Pose& current);

    // 功能：以当前位姿为新起点登记终点位姿并重新规划时间缩放。
    // 输入：target - 目标工具世界系位姿 [m]/[rad]。
    // 输出：已就绪、目标有限且时间缩放输入校验通过返回 true，否则返回 false（保持原轨迹不变）。
    //       运动中换目标时保持当前速度大小、方向改为沿新直线（存在方向突变，需上层注意）。
    bool setTarget(const Pose& target);

    // 功能：推进一个控制周期，输出下一拍位姿与世界系旋量。
    // 输入：无（使用内部当前状态与目标）。
    // 输出：
    //   pose_out  - 成功时写入下一拍工具位姿（世界系）；
    //   twist_out - 成功时写入同一时刻的世界系旋量 [线速度 m/s; 角速度 rad/s]；
    //   返回值    - CartesianStepStatus（Working / Finished / NotReady / SolverFailure）。
    CartesianStepStatus update(Pose& pose_out, TwistVec& twist_out);

    // 功能：返回当前轨迹的平移路径长度 [m]。
    double translationLength() const;
    // 功能：返回当前轨迹的转动路径角度 [rad]。
    double rotationAngle() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;  // 隐藏 Ruckig 实例与路径参数。
};

}  // namespace detail

// 笛卡尔空间直线轨迹生成器：直线平移 + 姿态 slerp，时间缩放满足平移/转动全部运动约束。
class CartesianTrajectory {
public:
    // 功能：构造指定控制周期与笛卡尔运动约束的轨迹生成器。
    // 输入：dt_s - 控制周期 [s]；limits - 平移/转动速度、加速度、jerk 上限。
    // 输出：未就绪的生成器（开始 update 前须先调用 reset()）；参数非法时抛出 std::invalid_argument。
    CartesianTrajectory(double dt_s, const CartesianLimits& limits) : backend_(dt_s, limits) {}

    // 功能：以当前工具位姿建立轨迹起点（速度与加速度按零处理），置为就绪。
    // 输入：current - 当前工具世界系位姿 [m]/[rad]。
    // 输出：位姿有限返回 true；含非有限值返回 false。
    bool reset(const Pose& current) { return backend_.reset(current); }

    // 功能：以当前位姿为新起点登记终点位姿并重新规划时间缩放。
    // 输入：target - 目标工具世界系位姿 [m]/[rad]。
    // 输出：登记成功返回 true；未就绪、目标非有限或时间缩放输入非法返回 false。
    bool setTarget(const Pose& target) { return backend_.setTarget(target); }

    // 功能：推进一个周期，生成下一拍位姿与旋量。
    // 输入：无（内部推进状态）。
    // 输出：pose_out / twist_out - 成功时填入下一拍位姿与旋量；返回值 - 单步执行状态。
    CartesianStepStatus update(Pose& pose_out, TwistVec& twist_out) {
        return backend_.update(pose_out, twist_out);
    }

    // 功能：返回当前轨迹的平移路径长度 [m]。
    double translationLength() const { return backend_.translationLength(); }

    // 功能：返回当前轨迹的转动路径角度 [rad]。
    double rotationAngle() const { return backend_.rotationAngle(); }

private:
    detail::CartesianTrajectoryBackend backend_;  // 底层时间缩放与路径后端。
};

}  // namespace arm_ctrl
