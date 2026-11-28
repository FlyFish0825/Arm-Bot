// 解析 URDF 的连杆和关节，按树结构提取指定的串联链。
// 固定关节保留坐标变换，不占用关节角索引；力矩和运动范围直接取自 URDF。
#include "urdf_arm.hpp"

#include <Eigen/Geometry>
#include <tinyxml2.h>

#include <fstream>
#include <iterator>
#include <locale>
#include <sstream>
#include <unordered_map>
#include <unordered_set>

namespace arm_urdf::detail {
namespace {

using tinyxml2::XMLElement;

// 从 element 读取必填属性 attribute，context 标明出错位置。
// 返回指向 XML 文档内部字符串的视图，其有效期与文档一致。
std::string_view requireAttribute(const XMLElement* element, const char* attribute,
                                  std::string_view context) {
    const char* value = element ? element->Attribute(attribute) : nullptr;
    if (!value || !*value) {
        throw std::runtime_error(std::string(context) + " is missing " + attribute);
    }
    return value;
}

// 将 text 中以空白分隔的 Size 个有限数值读成定长向量。context 用于定位格式错误。
// 返回值保留输入顺序和单位，固定使用小数点解析，不受系统区域设置影响。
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

// 读取 joint 的 origin，context 用于报告出错关节。
// 返回关节零位时子坐标系相对父坐标系的刚体变换，缺省时返回单位变换。
Eigen::Isometry3d readOrigin(const XMLElement& joint, const std::string& context) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    const auto* origin = joint.FirstChildElement("origin");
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

// 将 Eigen 刚体变换 pose 转成 ArmControl 位姿，保持原有参考坐标系。
// 返回以米为单位的平移和按 WXYZ 排列的四元数。
arm_ctrl::PoseSpec toPoseSpec(const Eigen::Isometry3d& pose) {
    const auto& p = pose.translation();
    const Eigen::Quaterniond q(pose.linear());
    return {{p.x(), p.y(), p.z()}, {q.w(), q.x(), q.y(), q.z()}};
}

// 读取 joint 的转轴和限位。name 和 type 是关节名及 URDF 类型，zero_pose 已合并上游固定变换。
// 返回子连杆坐标系中的单位转轴、零位位姿、弧度限位和以牛·米为单位的力矩上限。
JointGeometry readRotationalJoint(const XMLElement& joint, std::string_view name,
                                  std::string_view type, const Eigen::Isometry3d& zero_pose) {
    const std::string context = "joint " + std::string(name);
    if ((type != "revolute" && type != "continuous") || joint.FirstChildElement("mimic")) {
        throw std::runtime_error("Expected an independent rotational " + context);
    }

    // URDF 未声明 axis 时默认绕关节坐标系的 X 轴转动。
    Eigen::Vector3d axis = Eigen::Vector3d::UnitX();
    if (const auto* axis_element = joint.FirstChildElement("axis")) {
        axis = readNumbers<3>(requireAttribute(axis_element, "xyz", context + " axis"), context + " axis");
    }
    const double norm = axis.stableNorm();
    if (!std::isfinite(norm) || norm == 0.0) {
        throw std::runtime_error("Invalid rotation axis in " + context);
    }
    axis /= norm;

    const auto* limit = joint.FirstChildElement("limit");
    double lower = -std::numeric_limits<double>::infinity();
    double upper = std::numeric_limits<double>::infinity();
    double effort = 0.0;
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
    return {{std::string(name), lower, upper}, toPoseSpec(zero_pose), {axis.x(), axis.y(), axis.z()}, effort};
}

// 保存从子连杆回溯到父连杆所需的信息，字段借用已解析的 XML 文档。
struct ParentJoint {
    std::string_view parent_link;
    std::string_view name;
    const XMLElement* xml;
};

}

// 从 file 读取 URDF，按连杆名定位 base_link 和 tip_link。
// 返回按底座到末端顺序整理的转动关节及两端固定变换，不受 XML 中的声明顺序影响。
ChainGeometry readChain(const std::filesystem::path& file, std::string_view base_link,
                        std::string_view tip_link) {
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

    std::unordered_set<std::string_view> links;
    for (auto* link = robot->FirstChildElement("link"); link; link = link->NextSiblingElement("link")) {
        const auto name = requireAttribute(link, "name", "URDF link");
        if (!links.insert(name).second) {
            throw std::runtime_error("Duplicate URDF link " + std::string(name));
        }
    }
    for (const auto link : {base_link, tip_link}) {
        if (links.count(link) == 0) {
            throw std::runtime_error("Unknown URDF link " + std::string(link));
        }
    }

    // 以子连杆名为键记录入边，直接沿父节点回溯，不必扫描整棵关节树。
    std::unordered_map<std::string_view, ParentJoint> parents;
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
    }

    // 回溯得到末端到基座的顺序，后续反向遍历才能按父到子的顺序连乘变换。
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

    ChainGeometry chain;
    // 累积连续固定关节的变换。首轴前归入底座，两轴之间归入下一轴，末轴后归入工具。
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
        chain.joints.push_back(readRotationalJoint(*joint.xml, joint.name, type, fixed_offset * origin));
        fixed_offset.setIdentity();
    }
    chain.tool_pose = toPoseSpec(fixed_offset);
    return chain;
}

}
