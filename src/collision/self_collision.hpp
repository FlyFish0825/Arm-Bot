// 自碰撞胶囊模型与距离监控（独立于 MuJoCo 与仿真器，可在 PC 或控制板上复用）：
// 提供点云包络体拟合（球 / 单胶囊 / 双胶囊按体积择优）、胶囊-胶囊最短距离与逐拍最小距离统计。
// 单位约定：长度 [m]，时间 [us]；胶囊端点存储于所属刚体（连杆）的局部坐标系。
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstddef>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace self_collision {

// 胶囊体：两端点 + 半径；端点 a 与 b 重合时退化为球。
// 端点坐标位于所属刚体的局部坐标系，随刚体世界位姿一起变换。
struct Capsule {
    Eigen::Vector3d a = Eigen::Vector3d::Zero();  // 端点 A（刚体局部坐标）[m]。
    Eigen::Vector3d b = Eigen::Vector3d::Zero();  // 端点 B（刚体局部坐标）[m]。
    double radius = 0.0;                          // 胶囊半径（球为球半径）[m]。
};

// 参与自碰撞监控的刚体（连杆或静态部件）。
struct Body {
    std::string name;               // 刚体名称（用于日志与 HUD 显示）。
    std::vector<Capsule> capsules;  // 刚体局部坐标系下的包络胶囊列表。
};

// 包络体拟合选项。
struct FitOptions {
    double two_capsule_gain = 0.85;  // 双胶囊总体积小于当前最优体积的该比例才启用双胶囊。
    int min_points = 8;              // 分段后每侧至少需要的原始顶点数，默认 8。
};

// 功能：在刚体局部系拟合包络；仅当两段总体积达到收益阈值时拆分。
// 输入：points 为局部顶点 [m]；options 指定分段条件；edges 为面片全部边的零基顶点下标对。
// 输出：覆盖顶点的 1～2 个胶囊；传入面片边时也覆盖面片内部。空输入返回空列表。
std::vector<Capsule> fitCapsules(const std::vector<Eigen::Vector3d>& points,
                                 const FitOptions& options = {},
                                 const std::vector<std::pair<int, int>>& edges = {});

// 功能：计算两条线段的最短距离（Ericson 线段-线段最近点算法）。
// 输入：
//   p1/q1 - 线段 1 的起点/终点 [m]；
//   p2/q2 - 线段 2 的起点/终点 [m]。
// 输出：线段间最短距离 [m]；可选通过 s/t 返回两条线段上的最近点参数（范围 [0,1]）。
double segmentSegmentDistance(const Eigen::Vector3d& p1, const Eigen::Vector3d& q1,
                              const Eigen::Vector3d& p2, const Eigen::Vector3d& q2,
                              double* s = nullptr, double* t = nullptr);

// 功能：计算两个胶囊的表面最短距离。
// 输入：first/second - 两个胶囊（端点须在同一坐标系，如都是世界系）。
// 输出：表面距离 [m]；负值表示两胶囊穿透深度。
double capsuleDistance(const Capsule& first, const Capsule& second);

// 单拍最小距离查询结果（用全局胶囊下标描述接近对）。
struct MinDistance {
    double distance = std::numeric_limits<double>::infinity();  // 表面距离 [m]。
    int capsule_a = -1;                                         // 接近对中胶囊 A 的全局下标。
    int capsule_b = -1;                                         // 接近对中胶囊 B 的全局下标。
};

// 单拍更新统计。
struct UpdateStats {
    double update_us = 0.0;  // 本拍距离计算耗时（墙钟）[us]。
    MinDistance min;         // 本拍所有有效胶囊对中的最小表面距离。
};

// 自碰撞监控器：持有各刚体的局部胶囊与预筛后的胶囊对，按调用方给出的世界位姿逐拍求距离。
// 设计约束：构造完成后 update 不做堆分配（在既有容量内运行），便于实时环复用；非线程安全。
class Monitor {
public:
    // 功能：默认构造函数，用于延迟初始化场景（空监控器）。
    Monitor() = default;

    // 功能：构造监控器并预生成胶囊对列表。
    // 输入：
    //   bodies               - 各刚体及其局部胶囊，顺序即后续 update 位姿输入顺序；
    //   excluded_body_pairs  - 需要排除的刚体下标对（如父子连杆）；同一刚体内的胶囊对自动排除。
    // 输出：可立即调用 update 的监控器。
    Monitor(std::vector<Body> bodies, std::vector<std::pair<int, int>> excluded_body_pairs);

    // 功能：按刚体世界位姿更新全部胶囊端点并重算全部有效胶囊对的距离。
    // 输入：pose - 与构造时 bodies 顺序一致的世界位姿列表（数量必须相等）。
    // 输出：本拍耗时与本拍最小距离；同时更新 bodyDistance/capsuleDistance 查询缓存。
    UpdateStats update(const std::vector<Eigen::Isometry3d>& pose);

    // 功能：返回刚体定义（名称与局部胶囊）。
    const std::vector<Body>& bodies() const { return bodies_; }
    // 功能：返回每个胶囊所属刚体下标（全局胶囊下标 → 刚体下标）。
    const std::vector<int>& capsuleBody() const { return capsule_body_; }
    // 功能：返回最近一次 update 后的世界系胶囊（端点已变换），用于可视化。
    const std::vector<Capsule>& worldCapsules() const { return world_capsules_; }
    // 功能：返回每个胶囊到其它刚体胶囊的最近距离 [m]（无有效对时为 +inf），用于着色。
    const std::vector<double>& capsuleDistance() const { return capsule_distance_; }
    // 功能：返回每个刚体（其任一胶囊）到其它刚体的最近距离 [m]，用于统计。
    const std::vector<double>& bodyDistance() const { return body_distance_; }
    // 功能：返回参与计算的胶囊对数量。
    std::size_t pairCount() const { return pairs_.size(); }

private:
    std::vector<Body> bodies_;                      // 刚体与局部胶囊定义。
    std::vector<int> capsule_body_;                 // 全局胶囊下标 → 刚体下标。
    std::vector<Capsule> world_capsules_;           // 最近一次更新的世界系胶囊。
    std::vector<std::pair<int, int>> pairs_;        // 预筛后的有效胶囊对（全局胶囊下标）。
    std::vector<double> capsule_distance_;          // 每个胶囊的最近距离缓存 [m]。
    std::vector<double> body_distance_;             // 每个刚体的最近距离缓存 [m]。
};

}  // namespace self_collision
