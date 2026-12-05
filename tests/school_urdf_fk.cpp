// 独立测试程序：从 URDF 创建左右臂 ArmControl 实例并运行正运动学，可用于核对关节顺序和末端坐标系。
// 两臂共用指定的底座参考，输出角度用弧度，位置用米，四元数按 WXYZ 排列。
#include <arm_ctrl/model/robot_model.hpp>
#include <arm_ctrl/io/urdf_model.hpp>

#include <exception>
#include <iomanip>
#include <iostream>

namespace {

// 学校模型左右臂均为七轴。更换机器人时按各自关节链的独立转动关节数修改。
constexpr int kLeftJoints = 7;
constexpr int kRightJoints = 7;

// 功能：从 URDF 导入单条机械臂的运动学模型并打印零位（home）下的正运动学结果。
// 输入：
//   file      - URDF 模型文件路径；
//   base_link - 运动链基准连杆名称（参考坐标系）；
//   tip_link  - 运动链末端连杆名称（工具坐标系）。
// 输出：无返回值；向标准输出打印关节顺序、零位关节角 [rad]、末端位置 [m] 与 WXYZ 四元数；解析失败时抛出异常。
template <int JointCount>
void printForwardKinematics(const std::filesystem::path& file, std::string_view base_link,
                            std::string_view tip_link) {
    // 1. 解析 URDF 指定串联链并生成定长模型参数。
    const auto imported =
        arm_ctrl::urdf::importUrdfModel<JointCount>(file, base_link, tip_link);
    // 2. 构造 ArmControl 运动学模型并计算 home 姿态下的末端位姿。
    const arm_ctrl::RobotModelFor<JointCount> model(imported.params);
    const auto pose = model.kinematics(model.home()).T_world_tool;
    const Eigen::Quaterniond orientation(pose.linear());  // 将旋转矩阵转为 WXYZ 四元数以便核对。

    // 3. 打印按底座到末端排序的关节名及正运动学结果。
    std::cout << base_link << " -> " << tip_link << "\n  Joint order:";
    for (const auto& name : imported.joint_names) {
        std::cout << ' ' << name;
    }
    std::cout << "\n  q [rad]        " << model.home().transpose()
              << "\n  Position [m]   " << pose.translation().transpose()
              << "\n  Quaternion     " << orientation.w() << ' ' << orientation.x() << ' '
              << orientation.y() << ' ' << orientation.z() << " (WXYZ)\n";
}

}  // namespace

// 默认学校模型路径由 CMake 注入的 ARM_URDF_PATH 指定，也可通过命令行参数覆盖。
constexpr const char* kDefaultUrdfPath = ARM_URDF_PATH;

// 功能：正运动学校验程序入口，依次校验左臂与右臂的 URDF 导入及正运动学。
// 输入：
//   argc - 命令行参数个数，仅允许 1（使用默认学校模型）或 5；
//   argv - 可选参数依次为 [file.urdf base_link left_tip_link right_tip_link]。
// 输出：两条机械臂均计算成功时返回 0；参数错误、文件读取失败或关节数不匹配时返回 1。
int main(int argc, char** argv) {
    if (argc != 1 && argc != 5) {
        std::cerr << "Usage: school_urdf_fk [file.urdf base_link left_tip_link right_tip_link]\n";
        return 1;
    }
    try {
        // 解析模型路径及底座/左右末端连杆名。
        const std::filesystem::path file = argc == 5 ? argv[1] : kDefaultUrdfPath;
        const char* base_link = argc == 5 ? argv[2] : "base_link";
        const char* left_tip = argc == 5 ? argv[3] : "left_eef";
        const char* right_tip = argc == 5 ? argv[4] : "right_eef";

        std::cout << std::fixed << std::setprecision(6);
        printForwardKinematics<kLeftJoints>(file, base_link, left_tip);
        printForwardKinematics<kRightJoints>(file, base_link, right_tip);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
