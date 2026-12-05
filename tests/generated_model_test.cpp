// 验证由 urdf_to_header 生成的模型头文件可以在只链接 arm_ctrl::core 的工程中直接使用。
// 本程序不包含 TinyXML2、不读取 URDF 文件，只依赖编译进二进制文件的模型数据。
#include "generated/left_arm_model.hpp"
#include "generated/right_arm_model.hpp"

#include <arm_ctrl/model/robot_model.hpp>

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {

// 功能：用生成数据构造模型并校验基本一致性与有限正运动学结果。
// 输入：data - 生成的模型数据；name - 打印用名称。
// 输出：无；校验失败时以非零状态退出。
template <int JointCount>
void verifyModel(const arm_ctrl::RobotModelData<JointCount>& data, const char* name) {
    const arm_ctrl::RobotModelFor<JointCount> model(data.params);
    if (!model.home().allFinite() || !model.angleLimits().allFinite()) {
        std::cerr << name << ": generated model has non-finite home or limits\n";
        std::exit(EXIT_FAILURE);
    }
    const auto kin = model.kinematics(model.home());
    if (!kin.T_world_tool.matrix().allFinite()) {
        std::cerr << name << ": generated model produced non-finite FK\n";
        std::exit(EXIT_FAILURE);
    }
    std::cout << name << ": home tool position [m] "
              << kin.T_world_tool.translation().transpose() << '\n';
}

}  // namespace

int main() {
    verifyModel(school_model::left_arm(), "left_arm");
    verifyModel(school_model::right_arm(), "right_arm");
    std::cout << "generated model headers are usable with core-only build\n";
    return 0;
}
