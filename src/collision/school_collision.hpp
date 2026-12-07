// 学校双臂自碰撞胶囊监控模块：从 MuJoCo 场景模型提取安装座、躯干、头部与双臂各连杆的碰撞网格，
// 拟合球/胶囊包络，逐拍计算有效胶囊对的表面最小距离，并提供视图叠加绘制与 HUD 状态文本。
// 坐标系与单位：世界系（= base_link 系）；长度 [m]、耗时 [us]。
#pragma once

#include "collision/self_collision.hpp"

#include <mujoco/mujoco.h>

#include <cstddef>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace school {
class SchoolArm;
}

namespace school_collision {

// 着色与告警阈值（表面距离）：低于停机距离显示红色，低于警告距离显示黄色，其余为正常色。
inline constexpr double kStopDistance = 0.02;  // 停机距离 [m]。
inline constexpr double kWarnDistance = 0.05;  // 警告距离 [m]。

// 监控统计：最近一拍与全程的最小距离、胶囊对名称及耗时统计，供 HUD 与退出汇总使用。
struct Stats {
    long ticks = 0;                        // 已执行的更新次数（拍）。
    double control_dt = 0.0;               // 仿真控制周期 [s]（用于换算更新频率）。
    double last_us = 0.0;                  // 最近一拍距离计算耗时 [us]。
    double max_us = 0.0;                   // 单拍最大耗时 [us]。
    double total_us = 0.0;                 // 累计耗时（用于均值统计）[us]。
    self_collision::MinDistance last_min;  // 最近一拍的最小距离胶囊对。
    self_collision::MinDistance run_min;   // 全程最小距离胶囊对。
    std::string run_min_pair;              // 全程最小距离对应的刚体对名称。
    double arm_contact_distance = std::numeric_limits<double>::infinity();  // 非相邻臂段最近的 MuJoCo 接触距离 [m]。
    int arm_contact_a = -1;  // 非相邻接触体 A 的监控组下标，-1 表示无接触。
    int arm_contact_b = -1;  // 非相邻接触体 B 的监控组下标，-1 表示无接触。
};

// 学校双臂胶囊自碰撞监控器：单实例、非线程安全。
// 生命周期：build 一次后每个仿真步调用 update；渲染帧调用 overlay。update 的胶囊对遍历
// 复用 self_collision::Monitor 预生成的配对表，首次 update 时自动执行 build。
class Monitor {
public:
    // 功能：从场景模型构建监控器：提取机身与双臂碰撞网格、拟合胶囊包络、生成有效胶囊对并打印模型表。
    // 输入：
    //   model - 已加载的 MuJoCo 模型（场景中的刚体与网格命名须与学校模型一致）。
    // 输出：无；缺少必要刚体或可用刚体不足时保持未就绪并输出警告。
    void build(const mjModel& model);

    // 功能：按当前仿真状态更新全部胶囊对距离；未构建时先自动 build。
    // 输入：arm - 已完成前向计算的仿真对象（读取 mjData 中刚体世界位姿与步长）；
    //       record_step - 默认统计控制步，暂停摆姿或回看历史时传 false，只刷新当前距离与着色。
    // 输出：无（统计结果通过 stats() 查询）。
    void update(const school::SchoolArm& arm, bool record_step = true);

    // 功能：向渲染场景叠加全部胶囊（按各自最近距离着色），并向 HUD 追加自碰撞状态文本。
    // 输入：
    //   scene - mjv_updateScene 之后的渲染场景（追加 mjCAT_DECOR 显示几何体，不参与物理）；
    //   hud   - 左上角状态栏文本，函数在其后追加两行（最小距离与耗时统计）。
    // 输出：无；监控器未就绪时不追加任何内容。
    void overlay(mjvScene& scene, std::string& hud) const;

    // 功能：返回监控器是否已成功构建。
    bool ready() const { return ready_; }
    // 功能：返回参与监控的刚体数量。
    std::size_t bodyCount() const;
    // 功能：返回胶囊总数。
    std::size_t capsuleCount() const;
    // 功能：返回有效胶囊对数量。
    std::size_t pairCount() const;
    // 功能：读取当前拟合与世界系胶囊，供诊断或模型验证使用。
    // 输入：无。输出：监控器拥有的只读几何视图；尚未构建时返回空指针。
    const self_collision::Monitor* capsuleGeometry() const {
        return monitor_ ? &*monitor_ : nullptr;
    }
    // 功能：返回运行统计的只读引用。
    const Stats& stats() const { return stats_; }
    // 功能：返回最近一拍最小距离对应的“刚体A <-> 刚体B”文本（无有效对时返回 "-"）。
    std::string lastMinPairText() const;

private:
    bool ready_ = false;                              // 几何与监控器是否已构建。
    std::optional<self_collision::Monitor> monitor_;  // 胶囊距离监控器。
    std::vector<int> mujoco_body_;                    // 各监控刚体对应的 MuJoCo body id；静态组为 -1。
    std::vector<int> arm_group_;                      // MuJoCo body id 对应的运动臂段监控组，-1 表示其它部件。
    Stats stats_;                                     // 运行统计。
};

}  // namespace school_collision
