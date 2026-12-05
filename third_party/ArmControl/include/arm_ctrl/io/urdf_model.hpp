#pragma once

// ============================================================================
// URDF 串联链导入与模型头文件导出（可选组件 arm_ctrl::urdf）。
//
// 本文件依赖 TinyXML2，只在初始化/构建阶段使用；生成的模型头文件只依赖
// arm_ctrl/model/model_data.hpp，可在只链接 arm_ctrl::core 的工程中直接编译。
// ============================================================================

#include "arm_ctrl/model/model_data.hpp"
#include "arm_ctrl/model/robot_params.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace arm_ctrl::urdf {

// URDF 中允许导入的关节类型。fixed 关节会被合并，不单独出现。
enum class JointType { Revolute, Continuous };

// 单个关节的 URDF 原始信息，保留非对称限位和可选的力/速度上限。
struct JointInfo {
    std::string name;                              // 关节名称。
    JointType type = JointType::Revolute;          // revolute 或 continuous。
    double lower_rad = 0.0;                        // 位置下限 [rad]；continuous 为 -inf。
    double upper_rad = 0.0;                        // 位置上限 [rad]；continuous 为 +inf。
    double effort_nm = 0.0;                        // 力矩上限 [N·m]；0 表示未提供。
    double velocity_rad_s = 0.0;                   // 速度上限 [rad/s]；0 表示未提供。
};

// 先探测链结构，供调用方在编译期轴数未知时选择 importUrdfModel<N>()。
struct UrdfChainInfo {
    std::size_t joint_count = 0;                   // 独立转动关节数。
    std::vector<JointInfo> joints;                 // 按底座到末端排列的关节信息。
};

namespace detail {

// 解析得到的单个转动关节几何、惯性与限制参数。固定关节的变换已合并。
struct JointGeometry {
    JointInfo info;                                // 关节名、类型和原始限位。
    arm_ctrl::PoseSpec zero_pose;                  // q = 0 时子连杆相对上游运动连杆（或底座）的位姿。
    arm_ctrl::ur5e_params::Vec3 axis;              // 子连杆局部坐标系中的单位转轴。
    arm_ctrl::LinkInertiaSpec inertia;             // 合并下游固定子树后的子连杆刚体惯性。
};

// 与模板关节数无关的解析结果，用于核对实际轴数后再生成定长数据。
struct ChainGeometry {
    arm_ctrl::PoseSpec base_pose = arm_ctrl::ur5e_params::identity_pose;
    arm_ctrl::PoseSpec tool_pose = arm_ctrl::ur5e_params::identity_pose;
    std::vector<JointGeometry> joints;             // 按底座到末端排列的转动关节。
};

// 从 URDF 文件提取 base_link -> tip_link 的串联链，合并固定关节与固定子树惯性。
// 失败时抛出 std::runtime_error。
ChainGeometry readChain(const std::filesystem::path& file, std::string_view base_link,
                        std::string_view tip_link);

// 转义为 C++ 字符串字面量内容（不包含两侧引号）。
inline std::string escapeCppString(std::string_view text) {
    std::string out;
    out.reserve(text.size() + 8);
    for (const unsigned char ch : text) {
        switch (ch) {
        case '\\':
            out += "\\\\";
            break;
        case '"':
            out += "\\\"";
            break;
        case '\n':
            out += "\\n";
            break;
        case '\r':
            out += "\\r";
            break;
        case '\t':
            out += "\\t";
            break;
        default:
            if (ch < 0x20 || ch == 0x7f) {
                out += '\\';
                out += static_cast<char>('0' + ((ch >> 6) & 7));
                out += static_cast<char>('0' + ((ch >> 3) & 7));
                out += static_cast<char>('0' + (ch & 7));
            } else {
                out += static_cast<char>(ch);
            }
            break;
        }
    }
    return out;
}

// 将 double 写成可编译的 C++ 字面量；非有限值只在允许时生成 infinity 表达式。
inline std::string formatDouble(double value, bool allow_infinite) {
    if (std::isinf(value)) {
        if (!allow_infinite) {
            throw std::runtime_error("Infinite value is not allowed in this model field");
        }
        return value > 0.0 ? "std::numeric_limits<double>::infinity()"
                           : "-std::numeric_limits<double>::infinity()";
    }
    if (!std::isfinite(value)) {
        throw std::runtime_error("NaN value is not allowed in model data");
    }
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(17) << value;
    std::string text = out.str();
    if (text == "-0") {
        text = "0";
    }
    return text;
}

inline bool isIdentifierStart(char ch) {
    return (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || ch == '_';
}

inline bool isIdentifierChar(char ch) {
    return isIdentifierStart(ch) || (ch >= '0' && ch <= '9');
}

inline void validateIdentifier(std::string_view name, std::string_view what) {
    if (name.empty() || !isIdentifierStart(name.front())) {
        throw std::runtime_error(std::string(what) + " must be a valid C++ identifier");
    }
    for (const char ch : name) {
        if (!isIdentifierChar(ch)) {
            throw std::runtime_error(std::string(what) + " must be a valid C++ identifier");
        }
    }
}

inline void validateNamespace(std::string_view name_space) {
    if (name_space.empty()) {
        return;
    }
    std::size_t begin = 0;
    while (begin <= name_space.size()) {
        const std::size_t end = name_space.find("::", begin);
        const std::size_t segment_end = end == std::string_view::npos ? name_space.size() : end;
        validateIdentifier(name_space.substr(begin, segment_end - begin), "namespace");
        if (end == std::string_view::npos) {
            return;
        }
        begin = end + 2;
        if (begin == name_space.size()) {
            throw std::runtime_error("namespace must not end with '::'");
        }
    }
}

inline void validatePose(const arm_ctrl::PoseSpec& pose, const char* what) {
    for (const double value : pose.xyz_m) {
        if (!std::isfinite(value)) {
            throw std::runtime_error(std::string(what) + " has non-finite translation");
        }
    }
    const double norm = std::sqrt(pose.quat_wxyz[0] * pose.quat_wxyz[0] +
                                  pose.quat_wxyz[1] * pose.quat_wxyz[1] +
                                  pose.quat_wxyz[2] * pose.quat_wxyz[2] +
                                  pose.quat_wxyz[3] * pose.quat_wxyz[3]);
    if (!std::isfinite(norm) || norm == 0.0) {
        throw std::runtime_error(std::string(what) + " has invalid quaternion");
    }
}

template <int JointCount>
void validateModelData(const arm_ctrl::RobotModelData<JointCount>& model) {
    if (!std::isfinite(model.params.timestep_s) || model.params.timestep_s <= 0.0) {
        throw std::runtime_error("Model timestep must be finite and positive");
    }
    if (!std::isfinite(model.params.joint_armature_kg_m2) ||
        model.params.joint_armature_kg_m2 < 0.0) {
        throw std::runtime_error("Model joint armature must be finite and non-negative");
    }
    validatePose(model.params.base_pose_in_world, "base_pose_in_world");
    validatePose(model.params.tool_pose_in_flange, "tool_pose_in_flange");
    for (const double value : model.params.home_rad) {
        if (!std::isfinite(value)) {
            throw std::runtime_error("Model home position contains non-finite value");
        }
    }
    for (const double value : model.params.gravity_world_m_s2) {
        if (!std::isfinite(value)) {
            throw std::runtime_error("Model gravity contains non-finite value");
        }
    }
    for (int i = 0; i < JointCount; ++i) {
        const auto& joint = model.params.joints[i];
        const double axis_norm = std::sqrt(joint.axis_in_link[0] * joint.axis_in_link[0] +
                                           joint.axis_in_link[1] * joint.axis_in_link[1] +
                                           joint.axis_in_link[2] * joint.axis_in_link[2]);
        if (!std::isfinite(axis_norm) || axis_norm == 0.0) {
            throw std::runtime_error("Joint " + std::to_string(i) + " has invalid axis");
        }
        if (!std::isfinite(joint.link.mass_kg) || joint.link.mass_kg < 0.0) {
            throw std::runtime_error("Joint " + std::to_string(i) + " has invalid mass");
        }
        for (const double value : joint.link.com_m) {
            if (!std::isfinite(value)) {
                throw std::runtime_error("Joint " + std::to_string(i) + " has non-finite COM");
            }
        }
        for (const double value : joint.link.principal_inertia_kg_m2) {
            if (!std::isfinite(value) || value < 0.0) {
                throw std::runtime_error("Joint " + std::to_string(i) +
                                         " has invalid principal inertia");
            }
        }
        const auto& q = joint.link.inertia_quat_wxyz;
        const double q_norm = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        if (!std::isfinite(q_norm) || q_norm == 0.0) {
            throw std::runtime_error("Joint " + std::to_string(i) + " has invalid inertia quaternion");
        }
        if (!std::isfinite(joint.angle_limit_rad) || joint.angle_limit_rad <= 0.0) {
            throw std::runtime_error("Joint " + std::to_string(i) + " has invalid angle limit");
        }
        if (!std::isfinite(joint.torque_limit_nm) || joint.torque_limit_nm < 0.0) {
            throw std::runtime_error("Joint " + std::to_string(i) + " has invalid torque limit");
        }
        const double lower = model.lower_rad[i];
        const double upper = model.upper_rad[i];
        if (std::isnan(lower) || std::isnan(upper) || !(lower < upper)) {
            throw std::runtime_error("Joint " + std::to_string(i) + " has invalid position range");
        }
        if (!std::isfinite(model.effort_nm[i]) || model.effort_nm[i] < 0.0) {
            throw std::runtime_error("Joint " + std::to_string(i) + " has invalid effort limit");
        }
        if (!std::isfinite(model.velocity_rad_s[i]) || model.velocity_rad_s[i] < 0.0) {
            throw std::runtime_error("Joint " + std::to_string(i) + " has invalid velocity limit");
        }
    }
}

}  // namespace detail

// 功能：读取 URDF 并检查 base_link -> tip_link 链上的独立转动关节数与信息。
// 输入：file 为 URDF 路径；base_link / tip_link 为链的起止连杆名。
// 输出：关节数及按底座到末端排列的 JointInfo；解析失败抛出 std::runtime_error。
inline UrdfChainInfo inspectUrdfChain(const std::filesystem::path& file, std::string_view base_link,
                                      std::string_view tip_link) {
    const auto chain = detail::readChain(file, base_link, tip_link);
    UrdfChainInfo result;
    result.joint_count = chain.joints.size();
    result.joints.reserve(chain.joints.size());
    for (const auto& joint : chain.joints) {
        result.joints.push_back(joint.info);
    }
    return result;
}

// 功能：从 URDF 导入一条串联链，生成 core 可直接使用的定长模型数据。
// 输入：file、base_link、tip_link；模板参数 JointCount 必须等于链上的独立转动关节数。
// 输出：RobotModelData<JointCount>；params.joints[i].name 为 nullptr，名称在 joint_names[i]。
//       轴数不匹配或解析失败时抛出 std::runtime_error。
template <int JointCount>
arm_ctrl::RobotModelData<JointCount> importUrdfModel(const std::filesystem::path& file,
                                                     std::string_view base_link,
                                                     std::string_view tip_link) {
    const auto chain = detail::readChain(file, base_link, tip_link);
    if (chain.joints.size() != static_cast<std::size_t>(JointCount)) {
        throw std::runtime_error("URDF chain " + std::string(base_link) + " -> " +
                                 std::string(tip_link) + " has " +
                                 std::to_string(chain.joints.size()) +
                                 " rotational joints, expected " + std::to_string(JointCount));
    }

    arm_ctrl::RobotModelData<JointCount> result;
    result.params.base_pose_in_world = chain.base_pose;
    result.params.tool_pose_in_flange = chain.tool_pose;
    result.params.joint_armature_kg_m2 = 0.0;
    for (int i = 0; i < JointCount; ++i) {
        const auto& joint = chain.joints[i];
        const auto& info = joint.info;
        result.joint_names[i] = info.name;
        result.lower_rad[i] = info.lower_rad;
        result.upper_rad[i] = info.upper_rad;
        result.effort_nm[i] = info.effort_nm;
        result.velocity_rad_s[i] = info.velocity_rad_s;

        // 默认姿态优先取零角；零角在区间外时取最近的合法角度。
        result.params.home_rad[i] = std::clamp(0.0, info.lower_rad, info.upper_rad);

        // ArmControl 要求有限的对称限位：双侧区间取以零为中心的最大内接范围；
        // 单侧或连续关节取有限幅值，精确非对称限位保留在 lower_rad/upper_rad。
        const double inner_bound = std::min(-info.lower_rad, info.upper_rad);
        const double symmetric_bound = std::min(
            inner_bound > 0.0 ? inner_bound : std::max(-info.lower_rad, info.upper_rad),
            std::numeric_limits<double>::max());
        result.params.joints[i] = {nullptr,
                                   joint.zero_pose,
                                   joint.axis,
                                   joint.inertia,
                                   symmetric_bound,
                                   info.effort_nm};
    }
    return result;
}

// 功能：把模型数据生成自包含的 C++ 头文件源码。
// 输入：model 为导入或手工构造的数据；name_space 可为空或形如 a::b；
//       symbol 为生成的函数名，函数返回 const RobotModelData<N>&。
// 输出：头文件文本；数据非法或命名非法时抛出 std::runtime_error。
template <int JointCount>
std::string makeModelHeaderSource(const arm_ctrl::RobotModelData<JointCount>& model,
                                  std::string_view name_space, std::string_view symbol) {
    detail::validateNamespace(name_space);
    detail::validateIdentifier(symbol, "symbol");
    detail::validateModelData(model);

    using detail::formatDouble;
    std::ostringstream out;
    out.imbue(std::locale::classic());

    out << "#pragma once\n\n"
        << "// 本文件由 ArmControl urdf_to_header 自动生成，请勿手工修改。\n"
        << "#include <arm_ctrl/model/model_data.hpp>\n"
        << "#include <limits>\n\n";
    if (!name_space.empty()) {
        out << "namespace " << name_space << " {\n\n";
    }
    out << "inline const arm_ctrl::RobotModelData<" << JointCount << ">& " << symbol << "() {\n"
        << "    static const arm_ctrl::RobotModelData<" << JointCount << "> data = [] {\n"
        << "        arm_ctrl::RobotModelData<" << JointCount << "> m{};\n";

    const auto& params = model.params;
    out << "        m.params.timestep_s = " << formatDouble(params.timestep_s, false) << ";\n";
    out << "        m.params.joint_armature_kg_m2 = "
        << formatDouble(params.joint_armature_kg_m2, false) << ";\n";
    out << "        m.params.gravity_world_m_s2 = {" << formatDouble(params.gravity_world_m_s2[0], false)
        << ", " << formatDouble(params.gravity_world_m_s2[1], false) << ", "
        << formatDouble(params.gravity_world_m_s2[2], false) << "};\n";
    out << "        m.params.home_rad = {";
    for (int i = 0; i < JointCount; ++i) {
        out << (i == 0 ? "" : ", ") << formatDouble(params.home_rad[i], false);
    }
    out << "};\n";
    out << "        m.params.base_pose_in_world = {{"
        << formatDouble(params.base_pose_in_world.xyz_m[0], false) << ", "
        << formatDouble(params.base_pose_in_world.xyz_m[1], false) << ", "
        << formatDouble(params.base_pose_in_world.xyz_m[2], false) << "}, {"
        << formatDouble(params.base_pose_in_world.quat_wxyz[0], false) << ", "
        << formatDouble(params.base_pose_in_world.quat_wxyz[1], false) << ", "
        << formatDouble(params.base_pose_in_world.quat_wxyz[2], false) << ", "
        << formatDouble(params.base_pose_in_world.quat_wxyz[3], false) << "}};\n";
    out << "        m.params.tool_pose_in_flange = {{"
        << formatDouble(params.tool_pose_in_flange.xyz_m[0], false) << ", "
        << formatDouble(params.tool_pose_in_flange.xyz_m[1], false) << ", "
        << formatDouble(params.tool_pose_in_flange.xyz_m[2], false) << "}, {"
        << formatDouble(params.tool_pose_in_flange.quat_wxyz[0], false) << ", "
        << formatDouble(params.tool_pose_in_flange.quat_wxyz[1], false) << ", "
        << formatDouble(params.tool_pose_in_flange.quat_wxyz[2], false) << ", "
        << formatDouble(params.tool_pose_in_flange.quat_wxyz[3], false) << "}};\n";

    for (int i = 0; i < JointCount; ++i) {
        const auto& joint = params.joints[i];
        out << "        m.params.joints[" << i << "] = {nullptr, {{"
            << formatDouble(joint.link_pose_at_zero.xyz_m[0], false) << ", "
            << formatDouble(joint.link_pose_at_zero.xyz_m[1], false) << ", "
            << formatDouble(joint.link_pose_at_zero.xyz_m[2], false) << "}, {"
            << formatDouble(joint.link_pose_at_zero.quat_wxyz[0], false) << ", "
            << formatDouble(joint.link_pose_at_zero.quat_wxyz[1], false) << ", "
            << formatDouble(joint.link_pose_at_zero.quat_wxyz[2], false) << ", "
            << formatDouble(joint.link_pose_at_zero.quat_wxyz[3], false) << "}}, {"
            << formatDouble(joint.axis_in_link[0], false) << ", "
            << formatDouble(joint.axis_in_link[1], false) << ", "
            << formatDouble(joint.axis_in_link[2], false) << "}, {"
            << formatDouble(joint.link.mass_kg, false) << ", {"
            << formatDouble(joint.link.com_m[0], false) << ", "
            << formatDouble(joint.link.com_m[1], false) << ", "
            << formatDouble(joint.link.com_m[2], false) << "}, {"
            << formatDouble(joint.link.principal_inertia_kg_m2[0], false) << ", "
            << formatDouble(joint.link.principal_inertia_kg_m2[1], false) << ", "
            << formatDouble(joint.link.principal_inertia_kg_m2[2], false) << "}, {"
            << formatDouble(joint.link.inertia_quat_wxyz[0], false) << ", "
            << formatDouble(joint.link.inertia_quat_wxyz[1], false) << ", "
            << formatDouble(joint.link.inertia_quat_wxyz[2], false) << ", "
            << formatDouble(joint.link.inertia_quat_wxyz[3], false) << "}}, "
            << formatDouble(joint.angle_limit_rad, false) << ", "
            << formatDouble(joint.torque_limit_nm, false) << "};\n";
        out << "        m.joint_names[" << i << "] = \""
            << detail::escapeCppString(model.joint_names[i]) << "\";\n";
        out << "        m.lower_rad[" << i << "] = " << formatDouble(model.lower_rad[i], true) << ";\n";
        out << "        m.upper_rad[" << i << "] = " << formatDouble(model.upper_rad[i], true) << ";\n";
        out << "        m.effort_nm[" << i << "] = " << formatDouble(model.effort_nm[i], false) << ";\n";
        out << "        m.velocity_rad_s[" << i << "] = "
            << formatDouble(model.velocity_rad_s[i], false) << ";\n";
    }

    out << "        return m;\n"
        << "    }();\n"
        << "    return data;\n"
        << "}\n";
    if (!name_space.empty()) {
        out << "\n}  // namespace " << name_space << "\n";
    }
    return out.str();
}

// 功能：把模型数据写成 C++ 头文件。
// 输入：model、输出路径、命名空间、函数符号名。
// 输出：无；写入失败或数据非法时抛出 std::runtime_error。
template <int JointCount>
void exportModelHeader(const arm_ctrl::RobotModelData<JointCount>& model,
                       const std::filesystem::path& out_header, std::string_view name_space,
                       std::string_view symbol) {
    const std::string source = makeModelHeaderSource(model, name_space, symbol);
    std::ofstream output(out_header, std::ios::binary | std::ios::trunc);
    if (!output) {
        throw std::runtime_error("Cannot open model header for writing: " + out_header.string());
    }
    output.write(source.data(), static_cast<std::streamsize>(source.size()));
    if (!output) {
        throw std::runtime_error("Failed to write model header: " + out_header.string());
    }
}

}  // namespace arm_ctrl::urdf
