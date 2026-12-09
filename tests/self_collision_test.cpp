// 学校双臂胶囊监控测试：核对解析距离、直接连接段全限位间隙、非相邻接近与运行耗时。
// 位姿采用模型世界坐标，长度 [m]、角度 [rad]、耗时 [us]。
#include "collision/school_collision.hpp"
#include "school_arm.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

namespace {

// 功能：构造解析测试用胶囊；输入：同坐标系下的轴线端点 a、b 和半径 r [m]。
// 输出：可直接交给距离函数的胶囊。
self_collision::Capsule makeCapsule(const Eigen::Vector3d& a, const Eigen::Vector3d& b, double r) {
    self_collision::Capsule capsule;
    capsule.a = a;
    capsule.b = b;
    capsule.radius = r;
    return capsule;
}

// 功能：胶囊距离数学自检：重叠球、平行线段、垂直线段交叉三种解析可验证情形。
// 输入：无。
// 输出：全部通过返回 true；任一失败时打印期望/实际值并返回 false。
bool checkCapsuleMath() {
    bool ok = true;
    // 功能：核对一个解析距离；输入：名称、实测和期望距离 [m]；输出：打印结果并写回总判定。
    const auto expect = [&ok](const char* name, double actual, double expected) {
        const bool pass = std::abs(actual - expected) < 1e-9;
        std::printf("  [%s] %s: 实际 %.6f m，期望 %.6f m\n", pass ? "通过" : "失败", name, actual,
                    expected);
        ok = ok && pass;
    };
    // 1. 两个球心距 0.15 m、半径各 0.10 m：表面距离 = 0.15 - 0.20 = -0.05 m（穿透）。
    const auto sphere_a = makeCapsule({0, 0, 0}, {0, 0, 0}, 0.10);
    const auto sphere_b = makeCapsule({0.15, 0, 0}, {0.15, 0, 0}, 0.10);
    expect("重叠球", self_collision::capsuleDistance(sphere_a, sphere_b), -0.05);
    // 2. 两条平行线段相距 0.30 m、半径各 0.05 m：表面距离 = 0.30 - 0.10 = 0.20 m。
    const auto line_a = makeCapsule({0, 0, 0}, {1, 0, 0}, 0.05);
    const auto line_b = makeCapsule({0, 0.3, 0}, {1, 0.3, 0}, 0.05);
    expect("平行线段", self_collision::capsuleDistance(line_a, line_b), 0.20);
    // 3. 两条中点相交的垂直线段、半径各 0.05 m：轴线距离 0，表面距离 = -0.10 m。
    const auto cross_a = makeCapsule({0, -0.5, 0}, {0, 0.5, 0}, 0.05);
    const auto cross_b = makeCapsule({-0.5, 0, 0}, {0.5, 0, 0}, 0.05);
    expect("垂直线段交叉", self_collision::capsuleDistance(cross_a, cross_b), -0.10);
    return ok;
}

// 功能：按关节限位逐段计算相邻胶囊的连续最小间隙下界。
// 输入：arm - 处于零位且已前向计算的模型；geometry - 同一帧的胶囊几何。
// 输出：所有直接连接组合的最小间隙下界 [m]；缺少关节或胶囊时返回负无穷。
double adjacentGapLowerBound(const school::SchoolArm& arm, const self_collision::Monitor& geometry) {
    constexpr int intervals = 512;  // 含端点的均匀角度分段数。
    const auto& model = *arm.model();
    const auto& data = *arm.data();
    const auto& groups = geometry.bodies();
    const auto& owners = geometry.capsuleBody();
    const auto& world = geometry.worldCapsules();
    double minimum = std::numeric_limits<double>::infinity();

    for (const std::string side : {"left", "right"}) {
        for (int link = 1; link <= 7; ++link) {
            const auto child = side + "_arm_link" + std::to_string(link);
            const auto parent = link == 1 ? "arm_" + side + "_base"
                                          : side + "_arm_link" + std::to_string(link - 1);
            const int id = mj_name2id(&model, mjOBJ_BODY, child.c_str());
            if (id < 0 || model.body_jntnum[id] != 1) {
                return -std::numeric_limits<double>::infinity();
            }
            const int joint = model.body_jntadr[id];
            const Eigen::Vector3d pivot(data.xanchor + 3 * joint);  // 世界系转轴上一点 [m]。
            const Eigen::Vector3d axis(data.xaxis + 3 * joint);     // 世界系转轴单位向量。
            const double lower = model.jnt_range[2 * joint];
            const double step = (model.jnt_range[2 * joint + 1] - lower) / intervals;
            std::vector<std::size_t> parents;
            std::vector<std::size_t> children;
            for (std::size_t i = 0; i < world.size(); ++i) {
                if (groups[owners[i]].name == parent) {
                    parents.push_back(i);
                } else if (groups[owners[i]].name == child) {
                    children.push_back(i);
                }
            }
            if (parents.empty() || children.empty()) {
                return -std::numeric_limits<double>::infinity();
            }

            // 相邻两体的相对位姿仅由连接关节决定。每个采样点覆盖前后半个角度步长。
            for (const auto index : children) {
                const auto& capsule = world[index];
                const Eigen::Vector3d a = capsule.a - pivot;
                const Eigen::Vector3d b = capsule.b - pivot;
                const double radius = std::max(a.cross(axis).norm(), b.cross(axis).norm());
                // 端点在半步内最多移动一段弦长，线段及其等距半球面的变化受同一上界约束。
                const double between_samples = 2 * radius * std::sin(step / 4);
                for (int i = 0; i <= intervals; ++i) {
                    const Eigen::AngleAxisd rotation(lower + i * step, axis);
                    const auto moved = makeCapsule(pivot + rotation * a, pivot + rotation * b, capsule.radius);
                    for (const auto preceding : parents) {
                        const double gap = self_collision::capsuleDistance(world[preceding], moved);
                        minimum = std::min(minimum, gap - between_samples);
                    }
                }
            }
        }
    }
    return minimum;
}

// 功能：用已知关节构型验证非相邻碰撞，避开 IK 收敛对测试的干扰。
// 输入：arm 和 monitor - 当前学校模型与监控；target - 左右臂各 7 轴关节角 [rad]；
//       expected_pair - 最终预期的胶囊对；expect_contact - 是否同时要求 MuJoCo 接触。
// 输出：目标在限位内且正确识别警告和最终穿入时返回 true。
bool checkApproach(school::SchoolArm& arm, school_collision::Monitor& monitor,
                   const school::Vector& target, const char* expected_pair, bool expect_contact) {
    const auto* model = arm.model();
    std::array<int, school::kDof> addresses{};
    for (int i = 0; i < school::kDof; ++i) {
        const int joint = mj_name2id(model, mjOBJ_JOINT, school::kJointNames[i]);
        if (joint < 0 || target[i] < model->jnt_range[2 * joint] ||
            target[i] > model->jnt_range[2 * joint + 1]) {
            return false;
        }
        addresses[i] = model->jnt_qposadr[joint];
    }

    arm.reset();
    bool warned = false;
    for (int i = 0; i <= 30; ++i) {
        const double fraction = i / 30.0;  // 从零位到目标的关节空间插值比例。
        for (int j = 0; j < school::kDof; ++j) {
            arm.data()->qpos[addresses[j]] = fraction * target[j];
        }
        mj_forward(model, arm.data());
        monitor.update(arm, false);
        const double distance = monitor.stats().last_min.distance;
        warned |= distance >= school_collision::kStopDistance && distance < school_collision::kWarnDistance;
    }
    const auto& stats = monitor.stats();
    const bool pass = warned && stats.last_min.distance < 0 && monitor.lastMinPairText() == expected_pair &&
                      (!expect_contact || (stats.arm_contact_a >= 0 && stats.arm_contact_distance < 0));
    std::printf("  [%s] %s，胶囊距离 %.2f mm，MuJoCo 接触 %s\n", pass ? "通过" : "失败",
                monitor.lastMinPairText().c_str(), 1000 * stats.last_min.distance,
                stats.arm_contact_a >= 0 ? "已检出" : "无");
    return pass;
}

}  // namespace

// 功能：执行胶囊距离、装配间隙、检测路径和耗时检查。
// 输入：无，场景路径由构建配置提供。输出：全部通过返回 0，否则返回 1。
int main() {
    bool ok = checkCapsuleMath();
    school::SchoolArm arm(ARM_SCENE_PATH);
    school_collision::Monitor monitor;
    monitor.update(arm, false);
    const auto* geometry = monitor.capsuleGeometry();
    if (!geometry) {
        return 1;
    }

    const double clearance = adjacentGapLowerBound(arm, *geometry);
    const bool separated = clearance > 0;
    std::printf("  [%s] 左右臂直接连接组合限位内的间隙下界 %.2f mm\n",
                separated ? "通过" : "失败", 1000 * clearance);
    ok = separated && ok;

    // 从当前模型关节限位内固定复现的跨臂接近与同臂折回姿态，单位 [rad]。
    school::Vector cross, folded;
    cross << 3.785523, 1.734042, -0.111218, 1.590999, 0.954248, 0.085866, -0.900019,
             -3.012391, 0.156540, -0.650325, -1.366666, -2.699983, 0.829317, 1.313268;
    folded << -0.723792, -0.627106, 3.636891, 2.233801, 3.662064, -1.553611, 0.202365,
              -3.774725, 1.705261, 3.569999, 0.539536, 2.089032, 0.991015, 0.565442;
    ok = checkApproach(arm, monitor, cross, "left_arm_link7 <-> right_arm_link2", true) && ok;
    ok = checkApproach(arm, monitor, folded, "left_arm_link2 <-> left_arm_link7", false) && ok;

    arm.reset();
    constexpr int ticks = 1000;  // 零位监控耗时统计的采样数。
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < ticks; ++i) {
        monitor.update(arm, false);
    }
    const double average_us =
        std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count() / ticks;
    const bool realtime = average_us < 2000.0;
    std::printf("  [%s] 零位监控平均 %.1f us（500 Hz 周期 2000 us）\n", realtime ? "通过" : "失败", average_us);
    return ok && realtime ? 0 : 1;
}
