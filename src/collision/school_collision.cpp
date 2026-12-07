// 学校双臂自碰撞胶囊监控模块实现：网格提取、胶囊包络拟合、逐拍距离统计与视图叠加。
#include "collision/school_collision.hpp"

#include "collision/school_capsule_profile.hpp"
#include "school_arm.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <string_view>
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

// 功能：读取学校两臂本体的分段胶囊，区分第七连杆本体与装在同一刚体上的末端工具。
// 输入：body、mesh - 本体名称和网格名称，左右臂 STL 使用相同的连杆局部尺寸。
// 输出：按连杆局部坐标返回圆柱轴线两端点和半径 [m]；其它几何返回空列表，沿用自动拟合。
std::vector<self_collision::Capsule> armCapsules(std::string_view body, std::string_view mesh) {
    const bool left = body.size() == 14 && body.substr(0, 13) == "left_arm_link" &&
                      mesh.size() == 14 && mesh.substr(0, 13) == "arm_left_link";
    const bool right = body.size() == 15 && body.substr(0, 14) == "right_arm_link" &&
                       mesh.size() == 15 && mesh.substr(0, 14) == "arm_right_link";
    if ((!left && !right) || body.back() != mesh.back() || body.back() < '1' || body.back() > '7') {
        return {};
    }
    const int link = body.back() - '0';  // 本体对应第 1–7 号运动连杆。
    std::vector<self_collision::Capsule> result;
    for (const auto& piece : detail::kArmCapsules) {
        if (piece.link == link) {
            constexpr double mm_to_m = 0.001;  // 将模型表中的毫米转换为仿真米制。
            result.push_back({mm_to_m * Eigen::Vector3d(piece.start.data()),
                              mm_to_m * Eigen::Vector3d(piece.end.data()), mm_to_m * piece.radius});
        }
    }
    return result;
}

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
            const char* mesh_name = model.geom_type[geom] == mjGEOM_MESH
                ? mj_id2name(&model, mjOBJ_MESH, model.geom_dataid[geom]) : nullptr;
            if (!group.meshes.empty()) {
                if (!mesh_name || std::find(group.meshes.begin(), group.meshes.end(), mesh_name) == group.meshes.end()) {
                    continue;
                }
            }
            if (mesh_name) {
                const auto pieces = armCapsules(group.name, mesh_name);
                if (!pieces.empty()) {
                    capsules.insert(capsules.end(), pieces.begin(), pieces.end());
                    point_count += model.mesh_vertnum[model.geom_dataid[geom]];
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

    // 固定体之间的距离恒定。直接连接的两段通过关节运动范围管理，其余同臂、跨臂和臂与机身组合均参与检查。
    // 功能：识别折叠到 MuJoCo 世界刚体的肩座与同侧第一运动连杆。
    // 输入：base、link - 两个监控组名称；输出：若两组由第一转动关节直接连接则返回 true。
    const auto isBaseNeighbor = [](const std::string& base, const std::string& link) {
        return (base == "arm_left_base" && link == "left_arm_link1") ||
               (base == "arm_right_base" && link == "right_arm_link1");
    };
    std::vector<std::pair<int, int>> excluded;
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        for (std::size_t j = i + 1; j < bodies.size(); ++j) {
            if (fixed[i] && fixed[j]) {
                excluded.emplace_back(static_cast<int>(i), static_cast<int>(j));
                continue;
            }
            const int id_i = body_ids[i];  // 静态网格组标记为 -1。
            const int id_j = body_ids[j];
            const bool tree_adjacent =
                id_i > 0 && id_j > 0 && (model.body_parentid[id_i] == id_j || model.body_parentid[id_j] == id_i);
            const bool base_neighbor = isBaseNeighbor(bodies[i].name, bodies[j].name) ||
                                       isBaseNeighbor(bodies[j].name, bodies[i].name);
            if (tree_adjacent || base_neighbor) {
                excluded.emplace_back(static_cast<int>(i), static_cast<int>(j));
            }
        }
    }

    self_collision::Monitor monitor(bodies, std::move(excluded));
    std::printf("[胶囊包络] 刚体 %zu 个，胶囊 %zu 个，有效胶囊对 %zu 对（排除同刚体、固定组合与直接相邻段）\n",
                monitor.bodies().size(), monitor.worldCapsules().size(), monitor.pairCount());

    arm_group_.assign(model.nbody, -1);
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        const int id = body_ids[i];
        const auto& name = bodies[i].name;
        if (id > 0 && (name.rfind("left_arm_link", 0) == 0 || name.rfind("right_arm_link", 0) == 0)) {
            arm_group_[id] = static_cast<int>(i);
        }
    }
    mujoco_body_ = std::move(body_ids);
    monitor_.emplace(std::move(monitor));
    ready_ = true;
}

// 功能：用当前刚体世界位姿更新胶囊距离，并按需计入控制步统计。
// 输入：arm - 已完成前向计算的双臂对象；record_step - 是否将本次更新计入运行统计。
// 输出：刷新最近距离与着色；构建失败时直接返回。
void Monitor::update(const school::SchoolArm& arm, bool record_step) {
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
    stats_.last_min = stats.min;
    stats_.last_us = stats.update_us;

    // 薄胶囊用于提前预警。若两个不直接相连的臂段已经产生物理接触，同时报告 MuJoCo 接触。
    const mjModel& model = *arm.model();
    stats_.arm_contact_distance = std::numeric_limits<double>::infinity();
    stats_.arm_contact_a = -1;
    stats_.arm_contact_b = -1;
    for (int i = 0; i < data.ncon; ++i) {
        const auto& contact = data.contact[i];
        if (contact.geom[0] < 0 || contact.geom[1] < 0 || contact.dist > 0 ||
            contact.dist >= stats_.arm_contact_distance) {
            continue;
        }
        const int a = model.geom_bodyid[contact.geom[0]];  // 接触几何体所属 MuJoCo 刚体。
        const int b = model.geom_bodyid[contact.geom[1]];
        if (arm_group_[a] < 0 || arm_group_[b] < 0 || a == b ||
            model.body_parentid[a] == b || model.body_parentid[b] == a) {
            continue;
        }
        stats_.arm_contact_distance = contact.dist;
        stats_.arm_contact_a = arm_group_[a];
        stats_.arm_contact_b = arm_group_[b];
    }
    if (!record_step) {
        return;
    }
    ++stats_.ticks;
    stats_.total_us += stats.update_us;
    stats_.max_us = std::max(stats_.max_us, stats.update_us);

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
    const auto& owners = monitor_->capsuleBody();  // 当前每个胶囊所属监控组下标。
    for (std::size_t i = 0; i < capsules.size(); ++i) {
        float rgba[4];
        const bool touching = owners[i] == stats_.arm_contact_a || owners[i] == stats_.arm_contact_b;
        capsuleColor(touching ? stats_.arm_contact_distance : distances[i], rgba);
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
    if (stats_.arm_contact_a >= 0) {
        const auto& groups = monitor_->bodies();
        std::snprintf(line, sizeof(line), "\nMuJoCo arm contact %.1f mm (%s <-> %s)",
                      1000.0 * stats_.arm_contact_distance,
                      groups[stats_.arm_contact_a].name.c_str(), groups[stats_.arm_contact_b].name.c_str());
        hud += line;
    }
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
