// PC 自碰撞原型演示（机身 + 双臂，外部障碍交给上位机）：
//   1. 从 MuJoCo 模型提取安装座、躯干、头部与双臂各连杆的碰撞网格，按几何体拟合球/胶囊包络；
//   2. 每个仿真步（dt = 2 ms）计算全部有效胶囊对的表面距离，统计最小值与耗时；
//   3. 按最近间距绘制半透明胶囊，HUD 显示最近距离与计算耗时。
// 坐标系与单位：世界系（= base_link 系）；长度 [m]、角度 [rad]、耗时 [us]。
// 说明：胶囊几何仅用于显示与监控，不参与 MuJoCo 物理碰撞；演示轨迹沿用主程序的位置/力矩圆周控制。
#include "collision/self_collision.hpp"
#include "support/school_viewer.hpp"
#include "school_arm.hpp"
#include "urdf_arm.hpp"

#include <arm_ctrl/inverse_kinematics.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace {

// 左臂 7 轴关节向量类型别名（单位：[rad]）。
using LeftJoints = arm_ctrl::JointVecFor<7>;

// 接近距离着色阈值（表面距离）：低于停机距离显示红色，低于警告距离显示黄色。
constexpr double kStopDistance = 0.02;  // 停机距离 [m]。
constexpr double kWarnDistance = 0.05;  // 警告距离 [m]。

// ---- 演示轨迹与控制：原型阶段复制自 src/main.cpp（位置/力矩两种模式），后续稳定后再抽取公共模块 ----

// 笛卡尔空间参考状态：目标末端位姿与前馈速度。
struct CartesianReference {
    arm_ctrl::Pose pose;       // 期望末端位姿（相对 base_link/世界系，平移 [m]）。
    arm_ctrl::TwistVec twist;  // 期望世界系六维速度旋量：[线速度 m/s, 角速度 rad/s]。
};

// 控制循环跨步持久化状态。
struct ControlState {
    LeftJoints position_reference;       // 位置模式下每拍积分更新的关节参考角 [rad]。
    LeftJoints last_torque_ik_solution;  // 力矩模式下上一拍收敛的 IK 解 [rad]。
    bool position_active = false;        // 位置模式激活标志。
};

// 功能：懒加载左臂 URDF 运动学参数（线程局部静态单例）。
const arm_urdf::KinematicsParams<7>& leftKinematics() {
    static const auto kinematics =
        arm_urdf::loadUrdfKinematics<7>(ARM_URDF_PATH, "base_link", "left_eef");
    return kinematics;
}

// 功能：懒加载左臂 7 轴 ArmControl 运动学模型单例。
const arm_ctrl::RobotModelFor<7>& leftModel() {
    static const arm_ctrl::RobotModelFor<7> model(leftKinematics().params);
    return model;
}

// 功能：生成左臂末端圆周参考轨迹（位置 + 前馈速度），保持初始姿态，在 YZ 平面画圆。
// 输入：time - 当前仿真时间 [s]。
// 输出：t 时刻的笛卡尔参考（半径 50 mm、角速度 1 rad/s、圆心沿 Y 内移 100 mm）。
CartesianReference circleReference(double time) {
    constexpr double radius = 0.05;         // 圆周轨迹半径 [m]。
    constexpr double inward_offset = 0.1;   // 圆心相对 home 位姿沿 Y 向内偏移 [m]。
    const auto& model = leftModel();
    static const auto home_pose = model.kinematics(model.home()).T_world_tool;
    const double cos_phase = std::cos(time);
    const double sin_phase = std::sin(time);
    CartesianReference reference{home_pose, arm_ctrl::TwistVec::Zero()};
    reference.pose.translation().y() += radius * cos_phase - inward_offset;
    reference.pose.translation().z() -= radius * sin_phase;
    reference.twist[1] = -radius * sin_phase;
    reference.twist[2] = -radius * cos_phase;
    return reference;
}

// 功能：局部微分位置步进规划器（与主程序一致）：单步阻尼最小二乘求关节速度并限速积分。
LeftJoints localPositionStep(const CartesianReference& reference, const LeftJoints& q_ref, double dt) {
    constexpr double max_joint_rpm = 10.0;  // 允许的最大关节转速上限 [rpm]。
    constexpr double max_reference_speed = 0.9 * max_joint_rpm * 6.283185307179586 / 60.0;  // [rad/s]
    constexpr double pose_gain = 8.0;       // 笛卡尔位姿误差反馈增益 [1/s]。

    const arm_ctrl::IKParamsFor<7> params;
    const auto& model = leftModel();
    const auto kin = model.kinematics(q_ref);
    const auto pose_error = arm_ctrl::detail::poseError(reference.pose, kin.T_world_tool);
    const arm_ctrl::TwistVec desired_twist = reference.twist + pose_gain * pose_error;
    const auto weighted_twist = arm_ctrl::detail::weightedError(desired_twist, params.rot_weight);
    auto jacobian = model.toolJacobian(kin);
    jacobian.bottomRows<3>() *= params.rot_weight;

    LeftJoints dq;
    if (!arm_ctrl::detail::solveIncrement(jacobian, weighted_twist, arm_ctrl::IKMode::FixedDLS, params, dq)) {
        return q_ref;
    }

    const double peak_speed = dq.cwiseAbs().maxCoeff();
    const double scale = peak_speed > max_reference_speed ? max_reference_speed / peak_speed : 1.0;
    const double max_step = max_reference_speed * dt;
    LeftJoints next = q_ref + (scale * dt) * dq;
    const auto& joints = leftKinematics().joints;
    for (int j = 0; j < next.size(); ++j) {
        const double bounded = std::clamp(next[j], joints[j].lower_rad, joints[j].upper_rad);
        next[j] = std::clamp(bounded, q_ref[j] - max_step, q_ref[j] + max_step);
    }
    return next;
}

// 功能：执行一拍位置控制并下发 14 轴位置指令（右臂保持 home）。
void stepPositionControl(school::SchoolArm& arm, const CartesianReference& reference, ControlState& state) {
    if (!state.position_active) {
        state.position_reference = arm.q().head<7>();
        state.position_active = true;
    }
    state.position_reference = localPositionStep(reference, state.position_reference, arm.dt());
    auto q_ref = arm.home();
    q_ref.head<7>() = state.position_reference;
    arm.stepPosition(q_ref);
}

// 功能：执行一拍力矩控制：带限位投影与时间预算的 IK 求目标关节角，再偏置力补偿 + 关节 PD 下发。
void stepTorqueControl(school::SchoolArm& arm, const arm_ctrl::Pose& target, LeftJoints& last_solution) {
    arm_ctrl::IKParamsFor<7> ik_params;
    ik_params.enforce_limits = true;
    ik_params.time_budget_us = 2000.0;
    LeftJoints candidate;
    const auto ik_status = arm_ctrl::inverseKinematics(
        leftModel(), target, last_solution, candidate, arm_ctrl::IKMode::FixedDLS, ik_params);
    if (ik_status == arm_ctrl::IKStatus::Converged) {
        last_solution = candidate;
    }

    auto q_ref = arm.home();
    q_ref.head<7>() = last_solution;
    const auto q = arm.q();
    const auto dq = arm.dq();
    const auto bias = arm.bias();
    constexpr double kp = 60.0;  // 关节位置比例增益 [N·m/rad]。
    constexpr double kd = 6.0;   // 关节速度阻尼增益 [N·m·s/rad]。
    school::Vector tau = bias + kp * (q_ref - q) - kd * dq;
    const auto& torque_limit = arm.torqueLimit();
    for (int i = 0; i < school::kDof; ++i) {
        tau[i] = std::clamp(tau[i], -torque_limit[i], torque_limit[i]);
    }
    arm.stepTorque(tau);
}

// ---- 自碰撞胶囊原型：状态、几何提取、监控更新与可视化 ----

// 自碰撞原型全局状态（单实例演示程序）。
struct Prototype {
    bool ready = false;                                  // 几何与监控器是否已构建。
    std::optional<self_collision::Monitor> monitor;      // 胶囊距离监控器。
    std::vector<int> mujoco_body;                        // 各监控刚体对应的 MuJoCo body id；静态组为 -1。
    double control_dt = 0.0;                             // 仿真控制周期 [s]（用于换算更新频率）。
    long ticks = 0;                                      // 已执行的距离更新次数。
    double total_us = 0.0;                               // 距离计算累计耗时 [us]。
    double max_us = 0.0;                                 // 单拍最大耗时 [us]。
    self_collision::MinDistance run_min;                 // 全程最小距离记录。
    std::string run_min_pair;                            // 全程最小距离对应的刚体对名称。
    self_collision::MinDistance last_min;                // 最近一拍的接近对。
    double last_us = 0.0;                                // 最近一拍的耗时 [us]。
};

Prototype g_proto;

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
// collect_edges 指定是否提取网格边；按三角面裁剪躯干时直接使用模型面索引。盒体 size 为半边长。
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
// model、mesh 给出面索引；points 为对应的世界系顶点 [m]。返回世界系胶囊列表。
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

// 功能：构造胶囊监控原型：提取机身+双臂几何、拟合包络、生成合法胶囊对并打印模型表。
// 输入：arm - 已加载场景的双臂仿真对象（提供 mjModel）。
// 输出：无（更新 g_proto；失败时保持未初始化并打印错误）。
void buildPrototype(const school::SchoolArm& arm) {
    const mjModel& model = *arm.model();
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

    g_proto.mujoco_body = std::move(body_ids);
    g_proto.monitor.emplace(std::move(monitor));
    g_proto.ready = true;
}

// 功能：按当前仿真状态更新胶囊监控：采集各刚体世界位姿并计算全部胶囊对距离与耗时。
// 输入：arm - 当前仿真对象（data 须已完成前向计算）。
// 输出：无（更新 g_proto 的最近距离与耗时统计）。
void updateSelfCollision(const school::SchoolArm& arm) {
    if (!g_proto.ready) {
        buildPrototype(arm);
    }
    if (!g_proto.ready) {
        return;
    }
    g_proto.control_dt = arm.dt();
    const mjData& data = *arm.data();
    std::vector<Eigen::Isometry3d> poses(g_proto.mujoco_body.size());
    for (std::size_t i = 0; i < g_proto.mujoco_body.size(); ++i) {
        const int id = g_proto.mujoco_body[i];
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
        if (id >= 0) {
            pose.translation() = Eigen::Vector3d(data.xpos[3 * id], data.xpos[3 * id + 1],
                                                 data.xpos[3 * id + 2]);
            pose.linear() =
                Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(data.xmat + 9 * id);
        }
        poses[i] = pose;
    }

    const auto stats = g_proto.monitor->update(poses);
    ++g_proto.ticks;
    g_proto.total_us += stats.update_us;
    g_proto.max_us = std::max(g_proto.max_us, stats.update_us);
    g_proto.last_min = stats.min;
    g_proto.last_us = stats.update_us;

    if (stats.min.capsule_a >= 0 && stats.min.distance < g_proto.run_min.distance) {
        g_proto.run_min = stats.min;
        const auto& bodies = g_proto.monitor->bodies();
        const auto& capsule_body = g_proto.monitor->capsuleBody();
        g_proto.run_min_pair = bodies[capsule_body[stats.min.capsule_a]].name + " <-> " +
                               bodies[capsule_body[stats.min.capsule_b]].name;
    }
}

// 功能：生成包含“刚体名 <-> 刚体名”的接近对描述。
std::string minDistancePairText(const self_collision::MinDistance& min) {
    if (!g_proto.ready || min.capsule_a < 0) {
        return "-";
    }
    const auto& bodies = g_proto.monitor->bodies();
    const auto& capsule_body = g_proto.monitor->capsuleBody();
    return bodies[capsule_body[min.capsule_a]].name + " <-> " +
           bodies[capsule_body[min.capsule_b]].name;
}

// 功能：在 scene 中画出距离监控所用的世界系胶囊，并向 hud 追加本拍最小间距。
// 输入：仿真对象由回调接口提供，胶囊位姿取自最近一拍；输出写入场景和文本，无返回值。
void overlayCapsules(const school::SchoolArm&, mjvScene& scene, std::string& hud) {
    if (!g_proto.ready) {
        return;
    }
    const auto& monitor = *g_proto.monitor;
    const auto& capsules = monitor.worldCapsules();
    // 颜色按每个胶囊到有效对的最小表面距离选取；透明度用于同时观察原始连杆轮廓。
    constexpr float normal[4] = {0.1f, 0.72f, 0.86f, 0.28f};
    constexpr float warning[4] = {1.0f, 0.72f, 0.1f, 0.38f};
    constexpr float stop[4] = {1.0f, 0.18f, 0.12f, 0.48f};
    for (std::size_t i = 0; i < capsules.size() && scene.ngeom < scene.maxgeom; ++i) {
        const auto& c = capsules[i];
        const double distance = monitor.capsuleDistance()[i];
        const float* color = distance < kStopDistance ? stop : (distance < kWarnDistance ? warning : normal);
        mjvGeom& geom = scene.geoms[scene.ngeom++];
        const mjtNum size[3] = {c.radius, c.radius, c.radius};
        if ((c.b - c.a).squaredNorm() == 0.0) {
            mjv_initGeom(&geom, mjGEOM_SPHERE, size, c.a.data(), nullptr, color);
        } else {
            mjv_initGeom(&geom, mjGEOM_CAPSULE, nullptr, nullptr, nullptr, color);
            mjv_connector(&geom, mjGEOM_CAPSULE, c.radius, c.a.data(), c.b.data());
        }
        geom.category = mjCAT_DECOR;
    }

    char line[320];
    if (g_proto.last_min.capsule_a >= 0) {
        std::snprintf(line, sizeof(line), "self-collision min d = %.4f m  (%s)",
                      g_proto.last_min.distance, minDistancePairText(g_proto.last_min).c_str());
    } else {
        std::snprintf(line, sizeof(line), "self-collision: no active capsule pairs");
    }
    hud += line;
    std::snprintf(line, sizeof(line),
                  "\ncapsules %zu | pairs %zu | tick %.1f us | max %.1f us | threshold %.0f/%.0f mm",
                  capsules.size(), monitor.pairCount(), g_proto.last_us, g_proto.max_us,
                  1000.0 * kStopDistance, 1000.0 * kWarnDistance);
    hud += line;
}

// 功能：控制回调：推进一拍位置/力矩控制，并执行一次自碰撞距离更新。
// 输入：arm - 双臂仿真对象；mode - 当前控制模式。
// 输出：无。
void control(school::SchoolArm& arm, Mode mode) {
    const auto& home = leftModel().home();
    static ControlState state{home, home};
    const double time = arm.time();
    if (time == 0.0) {
        state.position_active = false;
        state.last_torque_ik_solution = home;
    }

    const auto reference = circleReference(time);
    if (mode == Mode::Position) {
        stepPositionControl(arm, reference, state);
    } else {
        state.position_active = false;
        stepTorqueControl(arm, reference.pose, state.last_torque_ik_solution);
    }
    updateSelfCollision(arm);
}

// 功能：程序结束前打印自碰撞统计汇总。
void printSummary() {
    std::printf("\n[自碰撞统计]\n");
    if (!g_proto.ready) {
        std::printf("  原型未初始化（未运行仿真步）\n");
        return;
    }
    const auto& monitor = *g_proto.monitor;
    const double mean_us = g_proto.ticks > 0 ? g_proto.total_us / static_cast<double>(g_proto.ticks) : 0.0;
    const double rate_hz = g_proto.control_dt > 0.0 ? 1.0 / g_proto.control_dt : 0.0;
    std::printf("  刚体 %zu / 胶囊 %zu / 有效胶囊对 %zu；距离更新 %ld 拍（%.0f Hz）\n",
                monitor.bodies().size(), monitor.worldCapsules().size(), monitor.pairCount(),
                g_proto.ticks, rate_hz);
    std::printf("  单拍距离计算耗时: mean %.2f us, max %.2f us\n", mean_us, g_proto.max_us);
    if (g_proto.run_min.capsule_a >= 0) {
        std::printf("  全程最小表面距离 %.4f m（%s）\n", g_proto.run_min.distance,
                    g_proto.run_min_pair.c_str());
    }
    std::printf("  着色阈值: 红 < %.0f mm, 黄 < %.0f mm\n", 1000.0 * kStopDistance,
                1000.0 * kWarnDistance);
}

}  // namespace

// 功能：程序入口：启动带胶囊自碰撞可视化的双臂仿真。
// 输入：argc/argv - 命令行参数（可选 [scene.xml] [--info | --preview out.ppm]）。
// 输出：正常退出返回 0；加载或运行异常返回 1。
int main(int argc, char** argv) {
    const int result = showSchool(argc, argv, control, overlayCapsules);
    printSummary();
    return result;
}
