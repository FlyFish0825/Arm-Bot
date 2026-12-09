// 导纳回拉的单拍输入；调用方提供已接受的关节参考所对应的世界系工具位姿。
// 不保存模型、求解器或历史指针。每拍传值数据，由调用线程独占。
#pragma once

#include "arm_ctrl/ctrl_types.hpp"

namespace arm_ctrl {

// 可行状态反馈。位姿与导纳本拍积分前的目标对齐；回拉前馈之外的实际执行误差由上层监督。
struct AdmittancePullback {
    Pose feasible_pose = Pose::Identity();  // 本拍开始时的可行工具位姿，世界系，平移 [m]。
    double gain = 0.0;                     // 误差收敛增益 [1/s]，非负，零关闭。
    double max_linear = 0.0;               // 平移校正速度上限 [m/s]，非负，零关闭平移校正。
    double max_angular = 0.0;              // 旋转校正速度上限 [rad/s]，非负，零关闭姿态校正。
    bool suspend_dynamics = false;         // 暂停外力、弹簧和阻尼积分并清虚拟速度；继续执行回拉。
};

}  // namespace arm_ctrl
