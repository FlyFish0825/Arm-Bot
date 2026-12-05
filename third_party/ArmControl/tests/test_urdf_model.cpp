// URDF 导入与模型头文件导出单元测试：
// 覆盖固定关节/固定子树惯性合并、非对称限位、continuous 关节、缺失惯性、错误输入，
// 并验证导出的 C++ 头文件只依赖 core 数据类型且包含完整模型参数。
#include "arm_ctrl/io/urdf_model.hpp"

#include "arm_ctrl/model/robot_model.hpp"
#include "test_support.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <string_view>

namespace {

namespace fs = std::filesystem;

// 功能：把文本写入临时文件并返回路径。
// 输入：name 为文件名标识；content 为文件内容。
// 输出：临时目录中的文件路径。
fs::path writeTempFile(std::string_view name, std::string_view content) {
    const fs::path path = fs::temp_directory_path() / std::string(name);
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    require(static_cast<bool>(output), "failed to open temporary URDF file");
    output.write(content.data(), static_cast<std::streamsize>(content.size()));
    require(static_cast<bool>(output), "failed to write temporary URDF file");
    return path;
}

// 两轴测试链：base -> fixed -> base_mount -> j1(revolute) -> link1 -> fixed -> link1_tip
//             -> j2(continuous) -> link2 -> fixed -> tool。
// j1 的固定子树 link1_tip 带 0.5 kg 惯性，用于校验惯性合并；link2 不声明 inertial。
constexpr std::string_view kTwoJointUrdf = R"URDF(<?xml version="1.0"?>
<robot name="test_robot">
  <link name="base"/>
  <link name="base_mount"/>
  <joint name="base_fixed" type="fixed">
    <parent link="base"/>
    <child link="base_mount"/>
    <origin xyz="0 0 0.1"/>
  </joint>

  <link name="link1">
    <inertial>
      <origin xyz="0.01 0.02 0.03"/>
      <mass value="2.0"/>
      <inertia ixx="0.1" ixy="0" ixz="0" iyy="0.2" iyz="0" izz="0.3"/>
    </inertial>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base_mount"/>
    <child link="link1"/>
    <origin xyz="0 0 0.2"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.0" upper="2.0" effort="50" velocity="3.0"/>
  </joint>

  <link name="link1_tip">
    <inertial>
      <origin xyz="0.05 0 0"/>
      <mass value="0.5"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <joint name="link1_fixed" type="fixed">
    <parent link="link1"/>
    <child link="link1_tip"/>
    <origin xyz="0.05 0 0"/>
  </joint>

  <link name="link2"/>
  <joint name="j2" type="continuous">
    <parent link="link1_tip"/>
    <child link="link2"/>
    <origin xyz="0.1 0 0"/>
    <axis xyz="0 1 0"/>
    <limit effort="20" velocity="5.0"/>
  </joint>

  <link name="tool"/>
  <joint name="tool_fixed" type="fixed">
    <parent link="link2"/>
    <child link="tool"/>
    <origin xyz="0 0 0.15" rpy="0 0 1.5708"/>
  </joint>
</robot>
)URDF";

// 功能：校验两轴 URDF 的导入结果与固定子树惯性合并。
// 输入：无。
// 输出：无；校验失败时终止测试。
void testTwoJointImport() {
    const fs::path file = writeTempFile("arm_ctrl_test_two_joint.urdf", kTwoJointUrdf);
    const auto info = arm_ctrl::urdf::inspectUrdfChain(file, "base", "tool");
    require(info.joint_count == 2, "unexpected joint count");
    require(info.joints.size() == 2, "unexpected joint info size");
    require(info.joints[0].name == "j1", "unexpected first joint name");
    require(info.joints[0].type == arm_ctrl::urdf::JointType::Revolute, "j1 should be revolute");
    require(info.joints[1].type == arm_ctrl::urdf::JointType::Continuous, "j2 should be continuous");
    require(info.joints[0].lower_rad == -1.0 && info.joints[0].upper_rad == 2.0,
            "asymmetric limits were not preserved");
    require(info.joints[1].lower_rad == -std::numeric_limits<double>::infinity() &&
                info.joints[1].upper_rad == std::numeric_limits<double>::infinity(),
            "continuous limits should be unbounded");
    require(info.joints[0].effort_nm == 50.0 && info.joints[0].velocity_rad_s == 3.0,
            "limit effort/velocity were not parsed");

    const auto model = arm_ctrl::urdf::importUrdfModel<2>(file, "base", "tool");
    require(model.joint_names[0] == "j1" && model.joint_names[1] == "j2",
            "joint names were not preserved");
    require(model.params.joints[0].name == nullptr, "params joint names must stay null");

    // 底座与工具固定变换：首轴前 0.1 m，末轴后 0.15 m。
    require(std::abs(model.params.base_pose_in_world.xyz_m[2] - 0.1) < 1e-12,
            "base fixed offset was not merged");
    require(std::abs(model.params.tool_pose_in_flange.xyz_m[2] - 0.15) < 1e-12,
            "tool fixed offset was not merged");

    // 固定子树惯性合并：link1 (2.0 kg) + link1_tip (0.5 kg)。
    require(std::abs(model.params.joints[0].link.mass_kg - 2.5) < 1e-12,
            "fixed subtree inertia merge failed");
    // link2 与其下游 tool 都没有惯性。
    require(model.params.joints[1].link.mass_kg == 0.0, "missing inertial should become zero");

    // 对称限位：j1 取 [-1, 2] 的最大对称内接范围 1.0；j2 连续关节取有限大值。
    require(std::abs(model.params.joints[0].angle_limit_rad - 1.0) < 1e-12,
            "symmetric angle limit conversion failed");
    require(std::isfinite(model.params.joints[1].angle_limit_rad) &&
                model.params.joints[1].angle_limit_rad > 0.0,
            "continuous joint must have a finite positive model limit");
    require(model.params.home_rad[0] == 0.0 && model.params.home_rad[1] == 0.0,
            "home should clamp zero into the real limits");

    // 导入结果必须能直接构造 core 模型并计算有限位姿。
    const arm_ctrl::RobotModelFor<2> robot(model.params);
    const auto kin = robot.kinematics(robot.home());
    require(kin.T_world_tool.matrix().allFinite(), "imported model produced non-finite FK");

    // 生成的模型头文件只依赖 core 头文件，并包含完整数据。
    const std::string header =
        arm_ctrl::urdf::makeModelHeaderSource(model, "test_model", "test_robot");
    require(header.find("#include <arm_ctrl/model/model_data.hpp>") != std::string::npos,
            "generated header must include model_data.hpp");
    require(header.find("namespace test_model") != std::string::npos,
            "generated namespace missing");
    require(header.find("RobotModelData<2>& test_robot()") != std::string::npos,
            "generated symbol missing");
    require(header.find("m.params.joints[0]") != std::string::npos,
            "generated joint data missing");
    require(header.find("std::numeric_limits<double>::infinity()") != std::string::npos,
            "continuous limit must be exported as infinity expression");

    fs::remove(file);
}

// 功能：校验明显非法的 URDF 输入会被拒绝。
// 输入：无。
// 输出：无；校验失败时终止测试。
void testRejectedInputs() {
    // 1. 轴数与模板参数不一致。
    {
        const fs::path file = writeTempFile("arm_ctrl_test_count.urdf", kTwoJointUrdf);
        bool threw = false;
        try {
            (void)arm_ctrl::urdf::importUrdfModel<3>(file, "base", "tool");
        } catch (const std::runtime_error&) {
            threw = true;
        }
        require(threw, "joint count mismatch must throw");
        fs::remove(file);
    }

    // 2. 移动关节（prismatic）不在支持范围内。
    {
        constexpr std::string_view urdf = R"URDF(<robot name="bad">
  <link name="base"/><link name="tool"/>
  <joint name="j1" type="prismatic">
    <parent link="base"/><child link="tool"/>
    <axis xyz="0 0 1"/><limit lower="0" upper="1" effort="1" velocity="1"/>
  </joint>
</robot>)URDF";
        const fs::path file = writeTempFile("arm_ctrl_test_prismatic.urdf", urdf);
        bool threw = false;
        try {
            (void)arm_ctrl::urdf::importUrdfModel<1>(file, "base", "tool");
        } catch (const std::runtime_error&) {
            threw = true;
        }
        require(threw, "prismatic joint must be rejected");
        fs::remove(file);
    }

    // 3. mimic 关节不能作为独立关节导入。
    {
        constexpr std::string_view urdf = R"URDF(<robot name="bad">
  <link name="base"/><link name="tool"/>
  <joint name="j0" type="revolute">
    <parent link="base"/><child link="mid"/>
    <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/>
  </joint>
  <link name="mid"/>
  <joint name="j1" type="revolute">
    <parent link="mid"/><child link="tool"/>
    <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/>
    <mimic joint="j0"/>
  </joint>
</robot>)URDF";
        const fs::path file = writeTempFile("arm_ctrl_test_mimic.urdf", urdf);
        bool threw = false;
        try {
            (void)arm_ctrl::urdf::importUrdfModel<2>(file, "base", "tool");
        } catch (const std::runtime_error&) {
            threw = true;
        }
        require(threw, "mimic joint must be rejected");
        fs::remove(file);
    }
}

}  // namespace

int main() {
    testTwoJointImport();
    testRejectedInputs();
    return 0;
}
