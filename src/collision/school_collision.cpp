// 学校双臂自碰撞胶囊监控模块实现：网格提取、胶囊包络拟合、逐拍距离统计与视图叠加。
#include "collision/school_collision.hpp"

#include "school_arm.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace school_collision {
namespace {

// 参与监控的 MuJoCo 刚体（机身 + 双臂，固定关节的手部几何已并入各 link7 body）。
constexpr std::array<const char*, 17> kLinkBodies{
    "body_middle_link",
    "head_link1",       "head_link2",
    "left_arm_link1",   "left_arm_link2",  "left_arm_link3",  "left_arm_link4",
    "left_arm_link5",   "left_arm_link6",  "left_arm_link7",
    "right_arm_link1",  "right_arm_link2", "right_arm_link3", "right_arm_link4",
    "right_arm_link5",  "right_arm_link6", "right_arm_link7"};

// 静态部件位于世界刚体；body_plate 同时含底盘机柜与中央躯干，仅提取机柜顶面以上的躯干。
constexpr std::array<const char*, 3> kStaticMeshes{"arm_left_base", "arm_right_base", "body_plate"};

// 单个几何体的表面拓扑，顶点使用所属刚体的局部坐标；只在初始化拟合时持有。
struct Surface {
    std::vector<Eigen::Vector3d> points;     // 局部顶点 [m]。
    std::vector<std::pair<int, int>> edges;  // 无向边端点在 points 中的零基下标。
};

// 功能：提取 model 中编号为 geom 的网格或盒体，返回刚体局部坐标 [m] 下的顶点与边。
// 输入：
//   model          - MuJoCo 模型；
//   geom           - 几何体下标；
//   collect_edges  - 是否提取网格边（盒体恒提取）；按三角面裁剪躯干时不需要边。
// 输出：刚体局部坐标下的表面点与边；盒体 size 按半边长展开。
Surface collectSurface(const mjModel& model, int geom, bool collect_edges = true) {
    Surface surface;
    if (model.geom_type[geom] == mjGEOM_MESH) {
        const int mesh = model.geom_dataid[geom];
        const int first = model.mesh_vertadr[mesh];
        for (int i = 0; i < model.mesh_vertnum[mesh]; ++i) {
            surface.points.push_back(
                Eigen::Map<const Eigen::Vector3f>(model.mesh_vert + 3 * (first + i)).cast<double>());
        }
        for (int i = 0; collect_edges && i < model.mesh_facenum[mesh]; ++i) {
            const int* face = model.mesh_face + 3 * (model.mesh_faceadr[mesh] + i);
            for (int k = 0; k < 3; ++k) {
                surface.edges.push_back(std::minmax(face[k], face[(k + 1) % 3]));
            }
        }
        std::sort(surface.edges.begin(), surface.edges.end());
        surface.edges.erase(std::unique(surface.edges.begin(), surface.edges.end()), surface.edges.end());
    } else if (model.geom_type[geom] == mjGEOM_BOX) {
        const mjtNum* size = model.geom_size + 3 * geom;
        for (int i = 0; i < 8; ++i) {
            surface.points.emplace_back(i & 1 ? size[0] : -size[0], i & 2 ? size[1] : -size[1],
                                        i & 4 ? size[2] : -size[2]);
            // 三个索引位分别控制三个轴的符号；只翻转零位即可枚举十二条边。
            for (int bit : {1, 2, 4}) {
                if ((i & bit) == 0) {
                    surface.edges.emplace_back(i, i | bit);
                }
            }
        }
    }
    const Eigen::Map<const Eigen::Vector3d> pos(model.geom_pos + 3 * geom);
    const mjtNum* q = model.geom_quat + 4 * geom;  // MuJoCo 四元数顺序为 w、x、y、z。
    const Eigen::Quaterniond rotation(q[0], q[1], q[2], q[3]);
    for (auto& p : surface.points) {
        p = pos + rotation * p;
    }
    return surface;
}

// 一个静态躯干面片的三个世界系顶点 [m]；学校模型中 body_plate 的原点与世界原点重合。
using Triangle = std::array<Eigen::Vector3d, 3>;

// 功能：用坐标平面裁剪三角网格。axis 为世界系轴编号 0/1/2，cut 为平面坐标 [m]；
// upper 选择坐标大于等于 cut 的半空间，否则选择小于等于的一侧。返回该侧的三角面片。
std::vector<Triangle> clipTorso(const std::vector<Triangle>& triangles, int axis,
                                double cut, bool upper) {
    std::vector<Triangle> result;
    for (const auto& face : triangles) {
        std::array<Eigen::Vector3d, 4> polygon;  // 三角形与半空间相交至多产生四边形。
        int count = 0;
        for (int i = 0; i < 3; ++i) {
            const auto& a = face[i];
            const auto& b = face[(i + 1) % 3];
            const double da = a[axis] - cut, db = b[axis] - cut;
            if (upper ? da >= 0 : da <= 0) {
                polygon[count++] = a;
            }
            if ((da < 0 && db > 0) || (da > 0 && db < 0)) {
                polygon[count++] = a + (da / (da - db)) * (b - a);
            }
        }
        for (int i = 2; i < count; ++i) {
            result.push_back({polygon[0], polygon[i - 1], polygon[i]});
        }
    }
    return result;
}

// 功能：从 body_plate 的编译后网格中分离并拟合机柜顶面以上的中央躯干。
// 输入：
//   model  - MuJoCo 模型（提供面索引）；
//   mesh   - body_plate 网格下标；
//   points - 网格的世界系顶点 [m]。
// 输出：世界系胶囊列表；分区尺寸按学校模型装配实测（见下方常量）。
std::vector<self_collision::Capsule> fitTorso(const mjModel& model, int mesh,
                                             const std::vector<Eigen::Vector3d>& points) {
    // 学校模型的装配尺寸 [m]：机柜顶面、锥形底座中段、锥顶、肩架下沿和立柱前壁。
    constexpr double kCabinetTop = 0.475;
    constexpr double kTaperSplit = 0.610;
    constexpr double kColumnStart = 0.795;
    constexpr double kShoulderStart = 1.075;
    constexpr double kColumnFront = 0.0601;
    constexpr double kMeshTolerance = 1e-6;  // 编译后单精度网格坐标的判面容差 [m]。
    std::vector<Triangle> torso;
    for (int i = 0; i < model.mesh_facenum[mesh]; ++i) {
        const int* idx = model.mesh_face + 3 * (model.mesh_faceadr[mesh] + i);
        const Triangle face{points[idx[0]], points[idx[1]], points[idx[2]]};
        const double lo = std::min({face[0].z(), face[1].z(), face[2].z()});
        const double hi = std::max({face[0].z(), face[1].z(), face[2].z()});
        if (lo < kCabinetTop - kMeshTolerance) {
            continue;
        }
        // 安装法兰底面和机柜顶面共面，用 STL 面法向保留朝下的法兰，排除朝上的机柜盖。
        if (hi > kCabinetTop + kMeshTolerance ||
            (face[1] - face[0]).cross(face[2] - face[0]).z() < 0) {
            torso.push_back(face);
        }
    }

    std::vector<self_collision::Capsule> capsules;
    // 功能：包住分区的整个表面；spine 为分区内立柱中心线的端点 [m]，补足实心截面。
    // 输出写入 capsules；空分区跳过。已按结构分区，每区只需一个凸胶囊。
    const auto append = [&](const std::vector<Triangle>& part,
                            std::initializer_list<Eigen::Vector3d> spine = {}) {
        if (part.empty()) {
            return;
        }
        std::vector<Eigen::Vector3d> vertices(spine);
        for (const auto& face : part) {
            vertices.insert(vertices.end(), face.begin(), face.end());
        }
        const auto fit = self_collision::fitCapsules(vertices, {0.0});
        capsules.push_back(fit.front());
    };
    // 功能：按 x、y 中面将柱段分为四个截面象限；lo、hi 是该段中心线的世界高度 [m]。
    // 四个较细胶囊一起包住实心柱段，减小单个粗胶囊超出立柱侧壁和底面的距离。
    const auto appendColumn = [&](const std::vector<Triangle>& band, double lo, double hi) {
        for (bool front : {false, true}) {
            const auto half = clipTorso(band, 0, 0.0, front);
            for (bool left : {false, true}) {
                append(clipTorso(half, 1, 0.0, left), {{0, 0, lo}, {0, 0, hi}});
            }
        }
    };
    const auto taper = clipTorso(torso, 2, kColumnStart, false);
    appendColumn(clipTorso(taper, 2, kTaperSplit, false), kCabinetTop, kTaperSplit);
    appendColumn(clipTorso(taper, 2, kTaperSplit, true), kTaperSplit, kColumnStart);
    const auto column = clipTorso(clipTorso(torso, 2, kColumnStart, true), 2, kShoulderStart, false);
    appendColumn(clipTorso(column, 0, kColumnFront, false), kColumnStart, kShoulderStart);
    append(clipTorso(column, 0, kColumnFront, true));  // 前置支架单独包络，保持主立柱纤细。
    const auto shoulder = clipTorso(torso, 2, kShoulderStart, true);
    // 肩部左右方向与一号连杆间隙最小。沿前后和高度分区，让胶囊贴着肩侧安装面收口。
    constexpr double kShoulderAxis = 1.1763;  // 肩座中心的世界高度 [m]。
    for (bool front : {false, true}) {
        const auto half = clipTorso(shoulder, 0, 0.0, front);
        for (bool upper : {false, true}) {
            append(clipTorso(half, 2, kShoulderAxis, upper), {{0, 0, kShoulderAxis}});
        }
    }
    return capsules;
}

// 功能：按表面距离选择胶囊显示颜色（正常/警告/停机，含透明度）。
void capsuleColor(double distance, float rgba[4]) {
    if (distance < kStopDistance) {
        rgba[0] = 1.0f;
        rgba[1] = 0.18f;
        rgba[2] = 0.12f;
        rgba[3] = 0.48f;
    } else if (distance < kWarnDistance) {
        rgba[0] = 1.0f;
        rgba[1] = 0.72f;
        rgba[2] = 0.1f;
        rgba[3] = 0.38f;
    } else {
        rgba[0] = 0.1f;
        rgba[1] = 0.72f;
        rgba[2] = 0.86f;
        rgba[3] = 0.28f;
    }
}

// 功能：向渲染场景追加一个仅用于显示的胶囊（端点重合时退化为球）。
void appendCapsuleGeom(mjvScene& scene, const self_collision::Capsule& capsule, const float rgba[4]) {
    if (scene.ngeom >= scene.maxgeom) {
        return;
    }
    mjvGeom& geom = scene.geoms[scene.ngeom++];
    if ((capsule.b - capsule.a).squaredNorm() == 0.0) {
        const mjtNum size[3] = {capsule.radius, capsule.radius, capsule.radius};
        mjv_initGeom(&geom, mjGEOM_SPHERE, size, capsule.a.data(), nullptr, rgba);
    } else {
        // 官方推荐用法：初始化后由 mjv_connector 依据两端点填充位姿与尺寸。
        mjv_initGeom(&geom, mjGEOM_CAPSULE, nullptr, nullptr, nullptr, rgba);
        mjv_connector(&geom, mjGEOM_CAPSULE, capsule.radius, capsule.a.data(), capsule.b.data());
    }
    geom.category = mjCAT_DECOR;  // 仅显示用途，不参与物理。
}

}  // namespace

void Monitor::build(const mjModel& model) {
    struct Group {
        std::string name;                 // 监控刚体名称。
        int body_id;                      // MuJoCo body id；静态网格组取 0（world）。
        std::vector<std::string> meshes;  // 非空时仅收录名称命中的网格几何（静态部件）。
        bool fixed;                       // 相对世界固定（焊死或静态），不参与固定-固定对。
    };
    std::vector<Group> groups;
    for (const char* mesh : kStaticMeshes) {
        groups.push_back({std::string(mesh) == "body_plate" ? "torso" : mesh, 0, {mesh}, true});
    }
    for (const char* name : kLinkBodies) {
        const int id = mj_name2id(&model, mjOBJ_BODY, name);
        if (id < 0) {
            std::fprintf(stderr, "警告: 场景中缺少刚体 %s，已跳过\n", name);
            continue;
        }
        groups.push_back({name, id, {}, model.body_jntnum[id] == 0});
    }

    std::vector<self_collision::Body> bodies;
    std::vector<int> body_ids;
    std::vector<bool> fixed;
    std::printf("\n[胶囊包络] 拟合结果（局部坐标，单位 m）：\n");
    for (const auto& group : groups) {
        std::vector<self_collision::Capsule> capsules;
        std::size_t point_count = 0;  // 该刚体所有纳入监控的几何顶点总数。
        for (int geom = 0; geom < model.ngeom; ++geom) {
            if (model.geom_bodyid[geom] != group.body_id) {
                continue;
            }
            if (!group.meshes.empty()) {
                const char* name = model.geom_type[geom] == mjGEOM_MESH
                    ? mj_id2name(&model, mjOBJ_MESH, model.geom_dataid[geom]) : nullptr;
                if (!name || std::find(group.meshes.begin(), group.meshes.end(), name) == group.meshes.end()) {
                    continue;
                }
            }
            // 夹指、法兰等各自拟合，再挂到同一运动刚体；保留夹爪开口中的自由空间。
            const bool torso = group.name == "torso";
            const auto surface = collectSurface(model, geom, !torso);
            const auto fitted = torso ? fitTorso(model, model.geom_dataid[geom], surface.points)
                                      : self_collision::fitCapsules(surface.points, {}, surface.edges);
            capsules.insert(capsules.end(), fitted.begin(), fitted.end());
            point_count += surface.points.size();
        }
        if (capsules.empty()) {
            std::fprintf(stderr, "警告: 刚体 %s 无可用碰撞几何，已跳过\n", group.name.c_str());
            continue;
        }
        bodies.push_back({group.name, capsules});
        body_ids.push_back(group.body_id == 0 ? -1 : group.body_id);
        fixed.push_back(group.fixed);
        std::printf("  %-18s 网格输入点 %6zu  包络 %zu:", group.name.c_str(), point_count, capsules.size());
        for (const auto& capsule : capsules) {
            const double length = (capsule.b - capsule.a).norm();
            const bool is_sphere = length < 1e-6;
            std::printf(" [%s r=%.3f L=%.3f]", is_sphere ? "球" : "胶囊", capsule.radius, length);
        }
        if (group.fixed) {
            std::printf("（固定）");
        }
        std::printf("\n");
    }
    if (bodies.size() < 2) {
        std::fprintf(stderr, "错误: 可用刚体不足，无法建立胶囊监控\n");
        return;
    }

    // 排除对：
    //   1. 双方都相对世界固定（焊死/静态）的刚体：距离恒定，无监控意义；
    //   2. MuJoCo 父子刚体（关节直接相连）之间必然相互包裹的胶囊对；静态机身部件按实际安装关系筛选；
    //   3. 同一条臂上关节序号差 ≤3 的连杆对：中间隔着多个关节，胶囊包络在关节附近的必然重叠
    //      会掩盖真实接近（工程惯例）；重点监控跨臂与臂-机身对。
    struct ArmLinkId {
        int side = -1;  // 0=左臂，1=右臂，-1=非臂连杆。
        int index = 0;  // 关节序号 1..7。
    };
    const auto parseArmLink = [](const std::string& name) {
        ArmLinkId id;
        const char* left = "left_arm_link";
        const char* right = "right_arm_link";
        if (name.rfind(left, 0) == 0) {
            id.side = 0;
        } else if (name.rfind(right, 0) == 0) {
            id.side = 1;
        } else {
            return id;
        }
        id.index = name.back() - '0';
        return id;
    };
    // 肩部安装座属于静态机身，与同侧 1、2 号连杆在关节处结构上必然贴合，按相邻杆处理。
    const auto parseArmBase = [](const std::string& name) {
        if (name == "arm_left_base") {
            return 0;
        }
        if (name == "arm_right_base") {
            return 1;
        }
        return -1;
    };
    std::vector<std::pair<int, int>> excluded;
    const auto mjId = [&](std::size_t index) {
        return body_ids[index] < 0 ? 0 : body_ids[index];
    };
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        for (std::size_t j = i + 1; j < bodies.size(); ++j) {
            if (fixed[i] && fixed[j]) {
                excluded.emplace_back(static_cast<int>(i), static_cast<int>(j));
                continue;
            }
            const int id_i = mjId(i);
            const int id_j = mjId(j);
            const bool tree_adjacent =
                id_i > 0 && id_j > 0 && (model.body_parentid[id_i] == id_j || model.body_parentid[id_j] == id_i);
            const ArmLinkId arm_i = parseArmLink(bodies[i].name);
            const ArmLinkId arm_j = parseArmLink(bodies[j].name);
            const int index_delta = arm_i.index > arm_j.index ? arm_i.index - arm_j.index
                                                              : arm_j.index - arm_i.index;
            const bool same_arm_neighbor =
                arm_i.side >= 0 && arm_i.side == arm_j.side && index_delta <= 3;
            const int base_i = parseArmBase(bodies[i].name);
            const int base_j = parseArmBase(bodies[j].name);
            const bool base_neighbor = (base_i >= 0 && arm_j.side == base_i && arm_j.index <= 2) ||
                                       (base_j >= 0 && arm_i.side == base_j && arm_i.index <= 2);
            if (tree_adjacent || same_arm_neighbor || base_neighbor) {
                excluded.emplace_back(static_cast<int>(i), static_cast<int>(j));
            }
        }
    }

    self_collision::Monitor monitor(bodies, std::move(excluded));
    std::printf("[胶囊包络] 刚体 %zu 个，胶囊 %zu 个，有效胶囊对 %zu 对（已排除同刚体与父子连杆）\n",
                monitor.bodies().size(), monitor.worldCapsules().size(), monitor.pairCount());

    mujoco_body_ = std::move(body_ids);
    monitor_.emplace(std::move(monitor));
    ready_ = true;
}

void Monitor::update(const school::SchoolArm& arm) {
    if (!ready_) {
        build(*arm.model());
    }
    if (!ready_) {
        return;
    }
    stats_.control_dt = arm.dt();
    const mjData& data = *arm.data();
    std::vector<Eigen::Isometry3d> poses(mujoco_body_.size());
    for (std::size_t i = 0; i < mujoco_body_.size(); ++i) {
        const int id = mujoco_body_[i];
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
        if (id >= 0) {
            pose.translation() = Eigen::Vector3d(data.xpos[3 * id], data.xpos[3 * id + 1],
                                                 data.xpos[3 * id + 2]);
            pose.linear() =
                Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(data.xmat + 9 * id);
        }
        poses[i] = pose;
    }

    const auto stats = monitor_->update(poses);
    ++stats_.ticks;
    stats_.total_us += stats.update_us;
    stats_.max_us = std::max(stats_.max_us, stats.update_us);
    stats_.last_min = stats.min;
    stats_.last_us = stats.update_us;

    if (stats.min.capsule_a >= 0 && stats.min.distance < stats_.run_min.distance) {
        stats_.run_min = stats.min;
        const auto& bodies = monitor_->bodies();
        const auto& capsule_body = monitor_->capsuleBody();
        stats_.run_min_pair = bodies[capsule_body[stats.min.capsule_a]].name + " <-> " +
                              bodies[capsule_body[stats.min.capsule_b]].name;
    }
}

void Monitor::overlay(mjvScene& scene, std::string& hud) const {
    if (!ready_) {
        return;
    }
    const auto& capsules = monitor_->worldCapsules();
    const auto& distances = monitor_->capsuleDistance();
    for (std::size_t i = 0; i < capsules.size(); ++i) {
        float rgba[4];
        capsuleColor(distances[i], rgba);
        appendCapsuleGeom(scene, capsules[i], rgba);
    }

    char line[320];
    if (stats_.last_min.capsule_a >= 0) {
        std::snprintf(line, sizeof(line), "self-collision min d = %.4f m  (%s)",
                      stats_.last_min.distance, lastMinPairText().c_str());
    } else {
        std::snprintf(line, sizeof(line), "self-collision: no active capsule pairs");
    }
    hud += line;
    std::snprintf(line, sizeof(line),
                  "\ncapsules %zu | pairs %zu | tick %.1f us | max %.1f us | threshold %.0f/%.0f mm",
                  capsules.size(), monitor_->pairCount(), stats_.last_us, stats_.max_us,
                  1000.0 * kStopDistance, 1000.0 * kWarnDistance);
    hud += line;
}

std::size_t Monitor::bodyCount() const {
    return monitor_ ? monitor_->bodies().size() : 0;
}

std::size_t Monitor::capsuleCount() const {
    return monitor_ ? monitor_->worldCapsules().size() : 0;
}

std::size_t Monitor::pairCount() const {
    return monitor_ ? monitor_->pairCount() : 0;
}

std::string Monitor::lastMinPairText() const {
    if (!ready_ || stats_.last_min.capsule_a < 0) {
        return "-";
    }
    const auto& bodies = monitor_->bodies();
    const auto& capsule_body = monitor_->capsuleBody();
    return bodies[capsule_body[stats_.last_min.capsule_a]].name + " <-> " +
           bodies[capsule_body[stats_.last_min.capsule_b]].name;
}

}  // namespace school_collision
