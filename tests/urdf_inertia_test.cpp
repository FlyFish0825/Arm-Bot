// 独立测试程序：验证 URDF 刚体惯性解析、固定子树平行轴合并、主轴特征分解及 ArmControl 动力学一致性。
#include <arm_ctrl/io/urdf_model.hpp>

#include <arm_ctrl/model/robot_model.hpp>

#include <Eigen/Geometry>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

// 功能：校验条件是否为真；失败时输出错误消息并立即退出测试。
// 输入：condition - 待验证条件；message - 失败描述字符串。
// 输出：无。
void require(bool condition, const char* message) {
    if (!condition) {
        std::cerr << "FAILED: " << message << '\n';
        std::exit(EXIT_FAILURE);
    }
}

// 临时 URDF 测试文件 RAII 封装：在系统临时目录写出测试 XML，析构时自动删除。
struct TempUrdfFile {
    std::filesystem::path path;  // 临时文件完整路径。

    // 功能：将 URDF XML 内容写入临时目录中的指定文件名。
    // 输入：filename - 临时文件名；content - 完整 URDF XML 文本。
    TempUrdfFile(const char* filename, const std::string& content)
        : path(std::filesystem::temp_directory_path() / filename) {
        std::ofstream out(path, std::ios::binary);
        out << content;
        require(static_cast<bool>(out), "failed to write temporary URDF test file");
    }

    // 功能：析构时清理临时文件（忽略删除错误）。
    ~TempUrdfFile() {
        std::error_code ec;
        std::filesystem::remove(path, ec);
    }
};

// 功能：根据 LinkInertiaSpec 重建连杆局部坐标系下绕合并质心的 3x3 惯性张量，用于与解析公式对比。
// 输入：spec - ArmControl 主惯量格式描述。
// 输出：在连杆局部坐标系中表达、绕合并质心的 3x3 对称惯性张量 [kg·m²]。
Eigen::Matrix3d reconstructInertia(const arm_ctrl::LinkInertiaSpec& spec) {
    const Eigen::Quaterniond q(spec.inertia_quat_wxyz[0], spec.inertia_quat_wxyz[1],
                               spec.inertia_quat_wxyz[2], spec.inertia_quat_wxyz[3]);
    const Eigen::Matrix3d R = q.normalized().toRotationMatrix();
    const Eigen::Vector3d d(spec.principal_inertia_kg_m2[0], spec.principal_inertia_kg_m2[1],
                            spec.principal_inertia_kg_m2[2]);
    return R * d.asDiagonal() * R.transpose();
}

// 功能：验证带旋转偏移、非对角惯性张量及固定子树（含侧支与末端工具）的 URDF 导入与平行轴合并正确性。
// 输入：无。
// 输出：无（失败时由 require 终止）。
void testInertiaMergeAndDynamics() {
    // 构造一个 2 轴平面臂（均绕 Z 轴转动）：
    // - joint1 子连杆 link1：mass=2.0，质心=(0.1, 0, 0)，绕质心惯性 diag(0.01, 0.02, 0.03) 绕 Z 转 90° 后仍对齐，
    //   另加一个固定在 link1 上的侧支传感器 sensor_link（位姿 (0, 0.2, 0)，mass=1.0，惯性对角 (0.005, 0.006, 0.007)）。
    // - joint2 子连杆 link2：mass=1.5，质心=(0.2, 0, 0)，局部惯性含非对角项 ixy=0.004。
    // - 末端工具 tool_link 固定在 link2 上（位姿 (0.3, 0, 0)，mass=0.5，惯性 diag(0.002, 0.003, 0.004)）。
    const std::string urdf = R"(<?xml version="1.0"?>
<robot name="inertia_test">
  <link name="base_link"/>
  <link name="mount_link">
    <inertial>
      <mass value="10.0"/>
      <inertia ixx="1.0" ixy="0" ixz="0" iyy="1.0" iyz="0" izz="1.0"/>
    </inertial>
  </link>
  <joint name="base_fixed" type="fixed">
    <origin xyz="0 0 0.5" rpy="0 0 0"/>
    <parent link="base_link"/>
    <child link="mount_link"/>
  </joint>

  <link name="link1">
    <inertial>
      <origin xyz="0.1 0 0" rpy="0 0 1.5707963267948966"/>
      <mass value="2.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.03"/>
    </inertial>
  </link>
  <joint name="joint1" type="revolute">
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <parent link="mount_link"/>
    <child link="link1"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.0" upper="3.0" effort="50"/>
  </joint>

  <link name="sensor_link">
    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <mass value="1.0"/>
      <inertia ixx="0.005" ixy="0" ixz="0" iyy="0.006" iyz="0" izz="0.007"/>
    </inertial>
  </link>
  <joint name="sensor_fixed" type="fixed">
    <origin xyz="0 0.2 0" rpy="0 0 0"/>
    <parent link="link1"/>
    <child link="sensor_link"/>
  </joint>

  <link name="link2">
    <inertial>
      <origin xyz="0.2 0 0" rpy="0 0 0"/>
      <mass value="1.5"/>
      <inertia ixx="0.04" ixy="0.004" ixz="0" iyy="0.05" iyz="0" izz="0.06"/>
    </inertial>
  </link>
  <joint name="joint2" type="revolute">
    <origin xyz="0.4 0 0" rpy="1.5707963267948966 0 0"/>
    <parent link="link1"/>
    <child link="link2"/>
    <axis xyz="0 0 1"/>
    <limit lower="-2.5" upper="2.5" effort="30"/>
  </joint>

  <link name="tool_link">
    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <mass value="0.5"/>
      <inertia ixx="0.002" ixy="0" ixz="0" iyy="0.003" iyz="0" izz="0.004"/>
    </inertial>
  </link>
  <joint name="tool_fixed" type="fixed">
    <origin xyz="0.3 0 0" rpy="0 0 0"/>
    <parent link="link2"/>
    <child link="tool_link"/>
  </joint>
</robot>)";

    TempUrdfFile file("arm_robot_urdf_inertia_test.urdf", urdf);
    const auto imported = arm_ctrl::urdf::importUrdfModel<2>(file.path, "base_link", "tool_link");

    // 1. 核对 link1 + sensor_link 合并质量、质心与平行轴惯性张量：
    //    link1(m=2, c=(0.1,0,0), I_link=diag(0.02, 0.01, 0.03) [因绕Z转90°将ixx与iyy互换])
    //    sensor(m=1, c=(0,0.2,0), I_link=diag(0.005, 0.006, 0.007))
    //    合并总质量 = 3.0，组合质心 = (0.2/3, 0.2/3, 0)
    const auto& l1 = imported.params.joints[0].link;
    require(std::abs(l1.mass_kg - 3.0) < 1e-12, "merged link1 mass mismatch");
    const Eigen::Vector3d c1_actual(l1.com_m[0], l1.com_m[1], l1.com_m[2]);
    const Eigen::Vector3d c1_expected(0.2 / 3.0, 0.2 / 3.0, 0.0);
    require(c1_actual.isApprox(c1_expected, 1e-12), "merged link1 COM mismatch");

    Eigen::Matrix3d I1_expected = Eigen::Matrix3d::Zero();
    I1_expected.diagonal() << 0.02 + 0.005, 0.01 + 0.006, 0.03 + 0.007;
    const Eigen::Vector3d d1a = Eigen::Vector3d(0.1, 0.0, 0.0) - c1_expected;
    const Eigen::Vector3d d1b = Eigen::Vector3d(0.0, 0.2, 0.0) - c1_expected;
    I1_expected += 2.0 * (d1a.squaredNorm() * Eigen::Matrix3d::Identity() - d1a * d1a.transpose());
    I1_expected += 1.0 * (d1b.squaredNorm() * Eigen::Matrix3d::Identity() - d1b * d1b.transpose());
    require(reconstructInertia(l1).isApprox(I1_expected, 1e-11), "merged link1 inertia tensor mismatch");

    // 2. 核对 link2 + tool_link 合并质量、质心与含非对角项的惯性张量。
    const auto& l2 = imported.params.joints[1].link;
    require(std::abs(l2.mass_kg - 2.0) < 1e-12, "merged link2 mass mismatch");
    const Eigen::Vector3d c2_actual(l2.com_m[0], l2.com_m[1], l2.com_m[2]);
    const Eigen::Vector3d c2_expected((1.5 * 0.2 + 0.5 * 0.3) / 2.0, 0.0, 0.0);  // 0.225 m
    require(c2_actual.isApprox(c2_expected, 1e-12), "merged link2 COM mismatch");

    Eigen::Matrix3d I2_expected;
    I2_expected << 0.042, 0.004, 0.0,
                   0.004, 0.053, 0.0,
                   0.0,   0.0,   0.064;
    const Eigen::Vector3d d2a = Eigen::Vector3d(0.2, 0.0, 0.0) - c2_expected;
    const Eigen::Vector3d d2b = Eigen::Vector3d(0.3, 0.0, 0.0) - c2_expected;
    I2_expected += 1.5 * (d2a.squaredNorm() * Eigen::Matrix3d::Identity() - d2a * d2a.transpose());
    I2_expected += 0.5 * (d2b.squaredNorm() * Eigen::Matrix3d::Identity() - d2b * d2b.transpose());
    require(reconstructInertia(l2).isApprox(I2_expected, 1e-11), "merged link2 inertia tensor mismatch");

    // 3. 用 ArmControl 构造 RobotModelFor<2>，校验重力项与力矩平衡关系：
    //    joint1 绕世界 Z 轴转动，不承受重力；joint2 绕水平 X/Y 平面轴转动，在 q=(0, 0) 时承受全部 link2+tool 重力矩！
    //    g = -9.81 m/s²，link2 组合质心水平距离 0.225 m，mass = 2.0 kg => τ_g2 = m * 9.81 * 0.225 = 4.4145 N·m。
    const arm_ctrl::RobotModelFor<2> model(imported.params);
    const auto kin0 = model.kinematics(arm_ctrl::JointVecFor<2>::Zero());
    const auto g0 = model.gravity(kin0);
    require(std::abs(g0[0]) < 1e-12, "vertical joint1 must have zero gravity torque");
    require(std::abs(g0[1] - 2.0 * 9.81 * 0.225) < 1e-10, "joint2 gravity torque mismatch");
    const auto M0 = model.massMatrix(kin0);
    require(M0(1, 1) > 0.0 && std::abs(M0(1, 1) - (I2_expected(2, 2) + 2.0 * 0.225 * 0.225)) < 1e-10,
            "joint2 effective rotational inertia mismatch");
}

// 功能：验证不含 <inertial> 标签的学校 URDF 仍能正常导入（惯性安全置零）。
// 输入：无。
// 输出：无。
void testKinematicOnlySchoolUrdf() {
    const auto school = arm_ctrl::urdf::importUrdfModel<7>(ARM_URDF_PATH, "base_link", "left_eef");
    for (const auto& j : school.params.joints) {
        require(j.link.mass_kg == 0.0, "school URDF without <inertial> should have zero mass");
    }
    const arm_ctrl::RobotModelFor<7> model(school.params);
    const auto g = model.gravity(model.kinematics(model.home()));
    require(g.isZero(0.0), "massless URDF should produce zero gravity torque");
}

// 功能：验证非法惯性参数（负质量、非半正定惯性矩阵）能触发异常拒绝。
// 输入：无。
// 输出：无。
void testInvalidInertialRejected() {
    const std::string bad_inertia = R"(<?xml version="1.0"?>
<robot name="bad_inertia">
  <link name="base_link"/>
  <link name="link1">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="-0.1" ixy="0" ixz="0" iyy="0.1" iyz="0" izz="0.1"/>
    </inertial>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base_link"/>
    <child link="link1"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1" upper="1"/>
  </joint>
</robot>)";
    TempUrdfFile file("arm_robot_bad_inertia.urdf", bad_inertia);
    bool threw = false;
    try {
        (void)arm_ctrl::urdf::importUrdfModel<1>(file.path, "base_link", "link1");
    } catch (const std::runtime_error&) {
        threw = true;
    }
    require(threw, "non-PSD inertia tensor was not rejected");
}

}  // namespace

// 功能：运行 URDF 惯性导入全部回归测试。
// 输入：无。
// 输出：全部通过返回 0，任一断言失败退出非零码。
int main() {
    testInertiaMergeAndDynamics();
    testKinematicOnlySchoolUrdf();
    testInvalidInertialRejected();
    std::cout << "URDF inertial import, fixed-subtree merging and dynamics tests passed\n";
    return 0;
}
