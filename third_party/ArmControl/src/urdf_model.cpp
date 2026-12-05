// 解析 URDF 的连杆、刚体惯性与关节，按树结构提取指定的串联链。
// 固定关节保留坐标变换并将刚性固连子树的惯性合并到上游转动连杆，不占用关节角索引；
// 力矩、速度和运动范围直接取自 URDF。该实现属于可选的 arm_ctrl::urdf 组件。
#include "arm_ctrl/io/urdf_model.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <tinyxml2.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <limits>
#include <locale>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace arm_ctrl::urdf::detail {
namespace {

using tinyxml2::XMLElement;

// 单个 URDF 连杆的原始刚体惯性（已变换到该连杆自身局部坐标系下，但仍绕自身质心表达）。
struct LinkInertial {
    double mass_kg = 0.0;                                  // 连杆质量 [kg]。
    Eigen::Vector3d com_m = Eigen::Vector3d::Zero();       // 质心在连杆局部坐标系中的位置 [m]。
    Eigen::Matrix3d inertia_com = Eigen::Matrix3d::Zero(); // 绕质心且在连杆局部坐标系中表达的 3x3 对称惯性张量 [kg·m²]。
};

// 内部辅助结构体：表示通过固定（fixed）关节连接的下游子连杆及其相对位姿。
struct FixedChildEdge {
    std::string_view child_link;   // 下游子连杆名。
    Eigen::Isometry3d origin;      // 子连杆相对父连杆的固定刚体变换 [m]。
};

// 内部辅助结构体：保存从子连杆回溯到父连杆所需的入边信息，字符串视图借用已解析的 XML 文档。
struct ParentJoint {
    std::string_view parent_link;  // 父连杆名称。
    std::string_view name;         // 连接父子连杆的关节名称。
    const XMLElement* xml;         // 指向对应 <joint> 节点的非空指针。
};

// 功能：从 XML 元素读取必填属性的值，缺失或为空时抛出带上下文信息的异常。
// 输入：
//   element   - 目标 XML 元素指针；
//   attribute - 必填属性名；
//   context   - 出错提示上下文名称（如关节名或标签名）。
// 输出：指向 XML 文档内部字符串的只读视图（有效期与所属 XMLDocument 一致）。
std::string_view requireAttribute(const XMLElement* element, const char* attribute,
                                  std::string_view context) {
    const char* value = element ? element->Attribute(attribute) : nullptr;
    if (!value || !*value) {
        throw std::runtime_error(std::string(context) + " is missing " + attribute);
    }
    return value;
}

// 功能：将空白分隔的文本解析为固定长度的有限实数向量（固定使用 C locale 小数点规则）。
// 输入：
//   text    - 待解析的数值文本；
//   context - 出错定位上下文字符串；
//   模板参数 Size - 期望读取的数值个数。
// 输出：包含 Size 个有限 double 值的定长 Eigen 列向量；格式错误、数值非有限或存在多余数据时抛出异常。
template <int Size>
Eigen::Matrix<double, Size, 1> readNumbers(std::string_view text, const std::string& context) {
    std::istringstream input{std::string(text)};
    input.imbue(std::locale::classic());
    Eigen::Matrix<double, Size, 1> values;
    for (int i = 0; i < Size; ++i) {
        if (!(input >> values[i]) || !std::isfinite(values[i])) {
            throw std::runtime_error("Invalid numeric values in " + context);
        }
    }
    if (!(input >> std::ws).eof()) {
        throw std::runtime_error("Extra numeric data in " + context);
    }
    return values;
}

// 功能：读取父节点（<joint> 或 <inertial>）下的 <origin> 位姿变换。
// 输入：
//   parent  - 包含可选 <origin> 子节点的 XML 元素；
//   context - 出错提示上下文（如 "joint xxx" 或 "link xxx inertial"）。
// 输出：子坐标系相对父坐标系的刚体变换（平移 [m]，旋转按 Rz*Ry*Rx 或 quat_xyzw）；缺省返回单位阵。
Eigen::Isometry3d readOrigin(const XMLElement& parent, const std::string& context) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    const auto* origin = parent.FirstChildElement("origin");
    if (!origin) {
        return pose;
    }
    if (const char* xyz = origin->Attribute("xyz")) {
        pose.translation() = readNumbers<3>(xyz, context + " origin xyz");
    }
    const char* rpy = origin->Attribute("rpy");
    const char* quat = origin->Attribute("quat_xyzw");
    if (rpy && quat) {
        throw std::runtime_error("Both rpy and quat_xyzw specified in " + context);
    }
    // xyz 用米，rpy 用弧度。按 URDF 的固定轴约定组合旋转 Rz(yaw) * Ry(pitch) * Rx(roll)。
    if (rpy) {
        const Eigen::Vector3d angles = readNumbers<3>(rpy, context + " origin rpy");
        pose.linear() = (Eigen::AngleAxisd(angles.z(), Eigen::Vector3d::UnitZ()) *
                         Eigen::AngleAxisd(angles.y(), Eigen::Vector3d::UnitY()) *
                         Eigen::AngleAxisd(angles.x(), Eigen::Vector3d::UnitX())).toRotationMatrix();
    }
    // URDF 四元数按 XYZW 输入，构造 Eigen 四元数时改按 WXYZ 传参。
    if (quat) {
        Eigen::Vector4d xyzw = readNumbers<4>(quat, context + " origin quat_xyzw");
        const double norm = xyzw.stableNorm();
        if (!std::isfinite(norm) || norm == 0.0) {
            throw std::runtime_error("Invalid origin quaternion in " + context);
        }
        xyzw /= norm;
        pose.linear() = Eigen::Quaterniond(xyzw.w(), xyzw.x(), xyzw.y(), xyzw.z()).toRotationMatrix();
    }
    return pose;
}

// 功能：读取单个 <link> 节点下的 <inertial> 质量、质心与惯性张量，并转换到该连杆局部坐标系。
// 输入：
//   link - URDF <link> XML 节点；
//   name - 连杆名称（用于错误提示）。
// 输出：LinkInertial 结构体（未声明 <inertial> 时返回零质量与零惯量）；数值非法或惯性张量显著负定时抛出异常。
LinkInertial readLinkInertial(const XMLElement& link, std::string_view name) {
    const auto* inertial = link.FirstChildElement("inertial");
    if (!inertial) {
        return {};
    }

    const std::string context = "link " + std::string(name) + " inertial";
    const Eigen::Isometry3d T_link_inertial = readOrigin(*inertial, context);

    // 1. 解析质量（必填且非负）。
    const auto* mass_elem = inertial->FirstChildElement("mass");
    if (!mass_elem) {
        throw std::runtime_error(context + " is missing <mass>");
    }
    const double mass = readNumbers<1>(requireAttribute(mass_elem, "value", context + " mass"),
                                       context + " mass")[0];
    if (mass < 0.0) {
        throw std::runtime_error("Negative mass in " + context);
    }

    // 2. 解析惯性张量六个独立分量（均在 <inertial> 局部系、绕质心表达）。
    const auto* inertia_elem = inertial->FirstChildElement("inertia");
    if (!inertia_elem) {
        throw std::runtime_error(context + " is missing <inertia>");
    }
    const double ixx = readNumbers<1>(requireAttribute(inertia_elem, "ixx", context + " inertia"), context + " ixx")[0];
    const double ixy = readNumbers<1>(requireAttribute(inertia_elem, "ixy", context + " inertia"), context + " ixy")[0];
    const double ixz = readNumbers<1>(requireAttribute(inertia_elem, "ixz", context + " inertia"), context + " ixz")[0];
    const double iyy = readNumbers<1>(requireAttribute(inertia_elem, "iyy", context + " inertia"), context + " iyy")[0];
    const double iyz = readNumbers<1>(requireAttribute(inertia_elem, "iyz", context + " inertia"), context + " iyz")[0];
    const double izz = readNumbers<1>(requireAttribute(inertia_elem, "izz", context + " inertia"), context + " izz")[0];

    Eigen::Matrix3d I_local;
    I_local << ixx, ixy, ixz,
               ixy, iyy, iyz,
               ixz, iyz, izz;

    // 校验惯性矩阵半正定性（允许极小数值误差，显著负特征值则视为非法 URDF）。
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(I_local);
    if (eig.info() != Eigen::Success || eig.eigenvalues().minCoeff() < -1e-12) {
        throw std::runtime_error("Non-positive-semidefinite inertia tensor in " + context);
    }

    // 3. 将质心系惯性矩阵旋回当前连杆局部坐标系：I_link = R * I_local * R^T。
    const Eigen::Matrix3d& R = T_link_inertial.linear();
    Eigen::Matrix3d I_link = R * I_local * R.transpose();
    I_link = 0.5 * (I_link + I_link.transpose());  // 消除浮点对称误差。
    return {mass, T_link_inertial.translation(), I_link};
}

// 功能：递归累加通过固定关节刚性固连到目标连杆坐标系 F_root 的整棵子树总质量、一阶矩及关于 F_root 原点的二阶惯性。
// 输入：
//   link_name      - 当前遍历到的连杆名；
//   T_root_link    - 当前连杆相对目标转动连杆（F_root）的固定变换 [m]；
//   link_inertials - 各连杆原始惯性表；
//   fixed_children - 仅包含 fixed 关节的邻接表；
//   visited        - 已访问连杆集合（防止异常环路）；
//   total_mass     - 累计总质量 [kg]（输入/输出）；
//   first_moment   - 累计质量加权质心矩 Σ m_k * r_k [kg·m]（输入/输出）；
//   entries        - 收集所有非零质量或非零惯量刚体的变换后惯性数据，用于后续平行轴合并（输入/输出）。
// 输出：无。
struct TransformedBody {
    double mass_kg;                // 刚体质量 [kg]。
    Eigen::Vector3d com_in_root;   // 刚体质心在 F_root 坐标系中的位置 [m]。
    Eigen::Matrix3d I_com_in_root; // 刚体绕自身质心、在 F_root 坐标系下表达的惯性矩阵 [kg·m²]。
};

void collectFixedSubtree(
    std::string_view link_name,
    const Eigen::Isometry3d& T_root_link,
    const std::unordered_map<std::string_view, LinkInertial>& link_inertials,
    const std::unordered_map<std::string_view, std::vector<FixedChildEdge>>& fixed_children,
    std::unordered_set<std::string_view>& visited,
    double& total_mass,
    Eigen::Vector3d& first_moment,
    std::vector<TransformedBody>& entries) {
    if (!visited.insert(link_name).second) {
        throw std::runtime_error("Cycle detected in fixed-joint subtree at link " + std::string(link_name));
    }

    const auto it_inertia = link_inertials.find(link_name);
    if (it_inertia != link_inertials.end()) {
        const auto& src = it_inertia->second;
        if (src.mass_kg > 0.0 || !src.inertia_com.isZero(0.0)) {
            const Eigen::Vector3d r = T_root_link * src.com_m;
            const Eigen::Matrix3d& R = T_root_link.linear();
            const Eigen::Matrix3d I_rot = R * src.inertia_com * R.transpose();
            total_mass += src.mass_kg;
            first_moment += src.mass_kg * r;
            entries.push_back({src.mass_kg, r, I_rot});
        }
    }

    const auto it_children = fixed_children.find(link_name);
    if (it_children != fixed_children.end()) {
        for (const auto& edge : it_children->second) {
            collectFixedSubtree(edge.child_link, T_root_link * edge.origin, link_inertials,
                                fixed_children, visited, total_mass, first_moment, entries);
        }
    }
}

// 功能：合并指定转动连杆及其全部固定连接下游子连杆的刚体惯性，并特征分解为 ArmControl 主惯量格式 LinkInertiaSpec。
// 输入：
//   root_link      - 转动关节的子连杆名（作为合并后的参考连杆坐标系）；
//   link_inertials - 各连杆局部惯性查找表；
//   fixed_children - 仅包含 fixed 关节的邻接表。
// 输出：在 root_link 坐标系中表达的等价组合刚体 LinkInertiaSpec（质量、质心、主惯量与 WXYZ 主轴四元数）。
arm_ctrl::LinkInertiaSpec mergeFixedSubtreeInertia(
    std::string_view root_link,
    const std::unordered_map<std::string_view, LinkInertial>& link_inertials,
    const std::unordered_map<std::string_view, std::vector<FixedChildEdge>>& fixed_children) {
    double total_mass = 0.0;
    Eigen::Vector3d first_moment = Eigen::Vector3d::Zero();
    std::vector<TransformedBody> entries;
    std::unordered_set<std::string_view> visited;

    // 1. 收集当前连杆及所有焊接（fixed）在它上面的下游刚体。
    collectFixedSubtree(root_link, Eigen::Isometry3d::Identity(), link_inertials,
                        fixed_children, visited, total_mass, first_moment, entries);

    if (entries.empty()) {
        return {0.0, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, arm_ctrl::ur5e_params::identity_quat};
    }

    // 2. 计算组合质心，并用平行轴定理将各刚体惯性叠加到组合质心处。
    const Eigen::Vector3d merged_com =
        total_mass > 0.0 ? Eigen::Vector3d(first_moment / total_mass) : Eigen::Vector3d::Zero();
    Eigen::Matrix3d I_merged = Eigen::Matrix3d::Zero();
    for (const auto& body : entries) {
        I_merged += body.I_com_in_root;
        if (body.mass_kg > 0.0) {
            const Eigen::Vector3d d = body.com_in_root - merged_com;
            // 平行轴定理：I += m * ((d·d) I_3 - d d^T)
            I_merged += body.mass_kg * (d.squaredNorm() * Eigen::Matrix3d::Identity() - d * d.transpose());
        }
    }
    I_merged = 0.5 * (I_merged + I_merged.transpose());

    if (I_merged.isZero(0.0)) {
        return {
            total_mass,
            {merged_com.x(), merged_com.y(), merged_com.z()},
            {0.0, 0.0, 0.0},
            arm_ctrl::ur5e_params::identity_quat
        };
    }

    // 3. 对组合惯性张量做特征分解，得到主转动惯量与主轴右手正交旋转矩阵 R ∈ SO(3)。
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(I_merged);
    if (solver.info() != Eigen::Success) {
        throw std::runtime_error("Failed to diagonalize merged inertia tensor for link " +
                                 std::string(root_link));
    }
    Eigen::Vector3d principal = solver.eigenvalues();
    if (principal.minCoeff() < -1e-11) {
        throw std::runtime_error("Merged inertia tensor is not positive semidefinite for link " +
                                 std::string(root_link));
    }
    for (int i = 0; i < 3; ++i) {
        principal[i] = std::max(0.0, principal[i]);
    }

    Eigen::Matrix3d R = solver.eigenvectors();
    if (R.determinant() < 0.0) {
        // 将左手正交基翻转一列保证 det(R) == +1，满足旋转矩阵定义而不改变 R*diag(λ)*R^T。
        R.col(2) = -R.col(2);
    }
    Eigen::Quaterniond q(R);
    q.normalize();

    return {
        total_mass,
        {merged_com.x(), merged_com.y(), merged_com.z()},
        {principal.x(), principal.y(), principal.z()},
        {q.w(), q.x(), q.y(), q.z()}
    };
}

// 功能：将 Eigen 刚体变换转成 ArmControl 位姿规格结构体，保持原有参考坐标系不变。
// 输入：
//   pose - Eigen 刚体位姿变换（平移单位 [m]）。
// 输出：ArmControl 使用的 PoseSpec（平移 [m] 与按 WXYZ 排列的单位四元数）。
arm_ctrl::PoseSpec toPoseSpec(const Eigen::Isometry3d& pose) {
    const auto& p = pose.translation();
    const Eigen::Quaterniond q(pose.linear());
    return {{p.x(), p.y(), p.z()}, {q.w(), q.x(), q.y(), q.z()}};
}

// 功能：读取单个独立转动关节（revolute / continuous）的转轴、零位位姿、位置/力矩/速度限位与合并后刚体惯性。
// 输入：
//   joint     - URDF 关节 XML 节点；
//   name      - 关节名称；
//   type      - URDF 关节类型字符串（仅允许 revolute 或 continuous，且不能含 mimic）；
//   zero_pose - 已合并上游连续固定关节变换后的零位刚体位姿；
//   inertia   - 已合并下游固定子树后的子连杆刚体惯性。
// 输出：填充完整的 JointGeometry。
JointGeometry readRotationalJoint(const XMLElement& joint, std::string_view name,
                                  std::string_view type, const Eigen::Isometry3d& zero_pose,
                                  const arm_ctrl::LinkInertiaSpec& inertia) {
    const std::string context = "joint " + std::string(name);
    if ((type != "revolute" && type != "continuous") || joint.FirstChildElement("mimic")) {
        throw std::runtime_error("Expected an independent rotational " + context);
    }

    // 1. 解析并归一化转轴矢量；URDF 未声明 axis 时默认绕局部 X 轴转动。
    Eigen::Vector3d axis = Eigen::Vector3d::UnitX();
    if (const auto* axis_element = joint.FirstChildElement("axis")) {
        axis = readNumbers<3>(requireAttribute(axis_element, "xyz", context + " axis"), context + " axis");
    }
    const double norm = axis.stableNorm();
    if (!std::isfinite(norm) || norm == 0.0) {
        throw std::runtime_error("Invalid rotation axis in " + context);
    }
    axis /= norm;

    // 2. 解析限位标签：revolute 必须提供 lower/upper，continuous 默认无界；effort/velocity 可选。
    const auto* limit = joint.FirstChildElement("limit");
    double lower = -std::numeric_limits<double>::infinity();
    double upper = std::numeric_limits<double>::infinity();
    double effort = 0.0;
    double velocity = 0.0;
    if (type == "revolute") {
        lower = readNumbers<1>(requireAttribute(limit, "lower", context + " limit"), context + " lower")[0];
        upper = readNumbers<1>(requireAttribute(limit, "upper", context + " limit"), context + " upper")[0];
        if (lower >= upper) {
            throw std::runtime_error("Invalid position limits in " + context);
        }
    }
    if (const char* effort_value = limit ? limit->Attribute("effort") : nullptr) {
        effort = readNumbers<1>(effort_value, context + " effort")[0];
        if (effort < 0.0) {
            throw std::runtime_error("Invalid effort limit in " + context);
        }
    }
    if (const char* velocity_value = limit ? limit->Attribute("velocity") : nullptr) {
        velocity = readNumbers<1>(velocity_value, context + " velocity")[0];
        if (velocity < 0.0) {
            throw std::runtime_error("Invalid velocity limit in " + context);
        }
    }

    JointInfo info;
    info.name = std::string(name);
    info.type = type == "continuous" ? JointType::Continuous : JointType::Revolute;
    info.lower_rad = lower;
    info.upper_rad = upper;
    info.effort_nm = effort;
    info.velocity_rad_s = velocity;
    return {std::move(info), toPoseSpec(zero_pose), {axis.x(), axis.y(), axis.z()}, inertia};
}

}  // namespace

// 功能：从 URDF 文件读取连杆、惯性与关节拓扑，提取 base_link 到 tip_link 的串联运动学与惯性链。
// 输入：
//   file      - URDF 模型文件路径；
//   base_link - 起始基准连杆名；
//   tip_link  - 终止末端连杆名。
// 输出：按底座到末端顺序整理好的 ChainGeometry（合并了固定关节变换及焊接子树的刚体惯性）。
ChainGeometry readChain(const std::filesystem::path& file, std::string_view base_link,
                        std::string_view tip_link) {
    // 1. 读取文件并解析 XML 根节点（必须为 <robot>）。
    std::ifstream input(file, std::ios::binary);
    if (!input) {
        throw std::runtime_error("Cannot open URDF: " + file.string());
    }
    const std::string xml{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
    tinyxml2::XMLDocument document;
    if (document.Parse(xml.data(), xml.size()) != tinyxml2::XML_SUCCESS) {
        throw std::runtime_error("Invalid URDF XML in " + file.string() + ": " + document.ErrorStr());
    }
    const auto* robot = document.RootElement();
    if (!robot || std::string_view(robot->Name()) != "robot") {
        throw std::runtime_error("URDF root element must be <robot>");
    }

    // 2. 收集全部连杆名称、解析每个连杆的 <inertial> 惯性，并校验起止连杆存在且无重名。
    std::unordered_set<std::string_view> links;
    std::unordered_map<std::string_view, LinkInertial> link_inertials;
    for (auto* link = robot->FirstChildElement("link"); link; link = link->NextSiblingElement("link")) {
        const auto name = requireAttribute(link, "name", "URDF link");
        if (!links.insert(name).second) {
            throw std::runtime_error("Duplicate URDF link " + std::string(name));
        }
        link_inertials.emplace(name, readLinkInertial(*link, name));
    }
    for (const auto link : {base_link, tip_link}) {
        if (links.count(link) == 0) {
            throw std::runtime_error("Unknown URDF link " + std::string(link));
        }
    }

    // 3. 记录子连杆到父关节的入边，同时建立固定（fixed）关节的父到子邻接表以供惯性合并。
    std::unordered_map<std::string_view, ParentJoint> parents;
    std::unordered_map<std::string_view, std::vector<FixedChildEdge>> fixed_children;
    for (auto* joint = robot->FirstChildElement("joint"); joint; joint = joint->NextSiblingElement("joint")) {
        const auto name = requireAttribute(joint, "name", "URDF joint");
        const auto parent = requireAttribute(joint->FirstChildElement("parent"), "link", "URDF joint parent");
        const auto child = requireAttribute(joint->FirstChildElement("child"), "link", "URDF joint child");
        if (links.count(parent) == 0 || links.count(child) == 0) {
            throw std::runtime_error("Unknown parent or child link in joint " + std::string(name));
        }
        if (!parents.emplace(child, ParentJoint{parent, name, joint}).second) {
            throw std::runtime_error("Multiple URDF parents for link " + std::string(child));
        }
        if (requireAttribute(joint, "type", name) == "fixed") {
            const auto origin = readOrigin(*joint, "joint " + std::string(name));
            fixed_children[parent].push_back({child, origin});
        }
    }

    // 4. 从 tip_link 回溯到 base_link，检测环路并得到末端到基座的边序列。
    std::vector<const ParentJoint*> path;
    std::unordered_set<std::string_view> visited;
    for (auto link = tip_link; link != base_link;) {
        if (!visited.insert(link).second) {
            throw std::runtime_error("Cycle in URDF chain at link " + std::string(link));
        }
        const auto entry = parents.find(link);
        if (entry == parents.end()) {
            throw std::runtime_error("URDF base link " + std::string(base_link) +
                                     " is not an ancestor of " + std::string(tip_link));
        }
        path.push_back(&entry->second);
        link = entry->second.parent_link;
    }

    // 5. 反向遍历（父到子顺序），累积固定关节变换：首轴前归入底座，两轴之间归入下一轴，末轴后归入工具；
    //    同时对每个独立转动关节合并其子连杆及全部固定子树刚体的惯性参数。
    ChainGeometry chain;
    Eigen::Isometry3d fixed_offset = Eigen::Isometry3d::Identity();
    for (auto edge = path.rbegin(); edge != path.rend(); ++edge) {
        const auto& joint = **edge;
        const auto type = requireAttribute(joint.xml, "type", joint.name);
        const auto origin = readOrigin(*joint.xml, "joint " + std::string(joint.name));
        if (type == "fixed") {
            fixed_offset = fixed_offset * origin;
            continue;
        }
        if (chain.joints.empty()) {
            chain.base_pose = toPoseSpec(fixed_offset);
            fixed_offset.setIdentity();
        }
        const auto child_link = requireAttribute(joint.xml->FirstChildElement("child"), "link", joint.name);
        const auto merged_inertia = mergeFixedSubtreeInertia(child_link, link_inertials, fixed_children);
        chain.joints.push_back(
            readRotationalJoint(*joint.xml, joint.name, type, fixed_offset * origin, merged_inertia));
        fixed_offset.setIdentity();
    }
    chain.tool_pose = toPoseSpec(fixed_offset);
    return chain;
}

}  // namespace arm_ctrl::urdf::detail
