// 从 URDF 创建左右臂 ArmControl 实例并运行正运动学，可用于核对关节顺序和末端坐标系。
// 两臂共用指定的底座参考，输出角度用弧度，位置用米，四元数按 WXYZ 排列。
#include "urdf_arm.hpp"

#include <arm_ctrl/robot_model.hpp>

#include <exception>
#include <iomanip>
#include <iostream>

namespace {

// 学校模型左右臂均为七轴。更换机器人时按各自关节链的独立转动关节数修改。
constexpr int kLeftJoints = 7;
constexpr int kRightJoints = 7;

// 用 file 中从 base_link 到 tip_link 的 JointCount 轴关节链构造一条机械臂。
// 打印默认姿态下的关节角和相对底座的末端位姿，无返回值。
template <int JointCount>
void printForwardKinematics(const std::filesystem::path& file, std::string_view base_link,
                            std::string_view tip_link) {
    const auto imported = arm_urdf::loadUrdfKinematics<JointCount>(file, base_link, tip_link);
    const arm_ctrl::RobotModelFor<JointCount> model(imported.params);
    const auto pose = model.kinematics(model.home()).T_world_tool;
    const Eigen::Quaterniond orientation(pose.linear());

    std::cout << base_link << " -> " << tip_link << "\n  Joint order:";
    for (const auto& joint : imported.joints) {
        std::cout << ' ' << joint.name;
    }
    std::cout << "\n  q [rad]        " << model.home().transpose()
              << "\n  Position [m]   " << pose.translation().transpose()
              << "\n  Quaternion     " << orientation.w() << ' ' << orientation.x() << ' '
              << orientation.y() << ' ' << orientation.z() << " (WXYZ)\n";
}

}

// 默认学校模型路径。换模型时改这一行，或通过命令行参数覆盖。
constexpr const char* kDefaultUrdfPath = "C:/coding/Arm-robot/models/school/school.urdf";

// 读取 argc 和 argv。无参数时使用学校模型，也可依次传入 URDF 路径、底座和左右末端连杆名。
// 两条机械臂均计算成功时返回 0，参数错误或导入失败时返回 1。
int main(int argc, char** argv) {
    if (argc != 1 && argc != 5) {
        std::cerr << "Usage: school_urdf_fk [file.urdf base_link left_tip_link right_tip_link]\n";
        return 1;
    }
    try {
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
}
