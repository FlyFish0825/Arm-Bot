// urdf_to_header：把 URDF 串联链导出为只依赖 arm_ctrl/model/model_data.hpp 的 C++ 头文件。
// 生成结果可直接编译进只链接 arm_ctrl::core 的下位机工程，运行时不再读取 URDF。
#include <arm_ctrl/io/urdf_model.hpp>

#include <cstdlib>
#include <exception>
#include <filesystem>
#include <iostream>
#include <string>
#include <string_view>

namespace {

struct Options {
    std::filesystem::path urdf;
    std::string base_link;
    std::string tip_link;
    std::filesystem::path out_header;
    std::string name_space = "robot_model";
    std::string symbol = "robot";
    int joint_count = 0;
};

void printUsage() {
    std::cout <<
        "Usage: urdf_to_header --urdf <file> --base <link> --tip <link> --dof <N>\n"
        "                      --out <header.hpp> [--namespace <ns>] [--symbol <name>]\n"
        "\n"
        "  --dof       独立转动关节数，当前工具支持 1..16\n"
        "  --namespace 生成的 C++ 命名空间，默认 robot_model；空字符串表示全局命名空间\n"
        "  --symbol    生成的函数名，默认 robot；函数返回 const RobotModelData<N>&\n";
}

bool takeValue(int argc, char** argv, int& index, std::string& out) {
    if (index + 1 >= argc) {
        return false;
    }
    out = argv[++index];
    return true;
}

// 按编译期轴数执行导入和导出。运行时轴数由 --dof 决定。
template <int JointCount>
void generate(const Options& options) {
    const auto model = arm_ctrl::urdf::importUrdfModel<JointCount>(
        options.urdf, options.base_link, options.tip_link);
    arm_ctrl::urdf::exportModelHeader(model, options.out_header, options.name_space, options.symbol);
    std::cout << "wrote " << options.out_header.string() << " (" << JointCount << " joints)\n";
}

bool parseOptions(int argc, char** argv, Options& options) {
    for (int i = 1; i < argc; ++i) {
        const std::string_view argument = argv[i];
        std::string value;
        if (argument == "--help" || argument == "-h") {
            printUsage();
            return false;
        }
        if (argument == "--urdf") {
            if (!takeValue(argc, argv, i, value)) return false;
            options.urdf = value;
        } else if (argument == "--base") {
            if (!takeValue(argc, argv, i, options.base_link)) return false;
        } else if (argument == "--tip") {
            if (!takeValue(argc, argv, i, options.tip_link)) return false;
        } else if (argument == "--out") {
            if (!takeValue(argc, argv, i, value)) return false;
            options.out_header = value;
        } else if (argument == "--namespace") {
            if (!takeValue(argc, argv, i, options.name_space)) return false;
        } else if (argument == "--symbol") {
            if (!takeValue(argc, argv, i, options.symbol)) return false;
        } else if (argument == "--dof") {
            if (!takeValue(argc, argv, i, value)) return false;
            try {
                options.joint_count = std::stoi(value);
            } catch (const std::exception&) {
                std::cerr << "invalid --dof: " << value << '\n';
                return false;
            }
        } else {
            std::cerr << "unknown argument: " << argument << '\n';
            return false;
        }
    }
    if (options.urdf.empty() || options.base_link.empty() || options.tip_link.empty() ||
        options.out_header.empty() || options.joint_count <= 0) {
        std::cerr << "missing required arguments\n";
        return false;
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    Options options;
    if (!parseOptions(argc, argv, options)) {
        printUsage();
        return 1;
    }
    try {
        switch (options.joint_count) {
        case 1: generate<1>(options); break;
        case 2: generate<2>(options); break;
        case 3: generate<3>(options); break;
        case 4: generate<4>(options); break;
        case 5: generate<5>(options); break;
        case 6: generate<6>(options); break;
        case 7: generate<7>(options); break;
        case 8: generate<8>(options); break;
        case 9: generate<9>(options); break;
        case 10: generate<10>(options); break;
        case 11: generate<11>(options); break;
        case 12: generate<12>(options); break;
        case 13: generate<13>(options); break;
        case 14: generate<14>(options); break;
        case 15: generate<15>(options); break;
        case 16: generate<16>(options); break;
        default:
            std::cerr << "--dof must be in 1..16 for this tool\n";
            return 1;
        }
    } catch (const std::exception& error) {
        std::cerr << "error: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
