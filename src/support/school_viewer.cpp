// 学校双臂 MuJoCo + GLFW 可视化外壳实现：
// 负责命令行解析、离屏截图导出、交互窗口事件处理与固定步长仿真推进。
#include "school_viewer.hpp"

#ifndef GLFW_INCLUDE_NONE
#define GLFW_INCLUDE_NONE
#endif
#include <GLFW/glfw3.h>

#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

// 功能：按指定标签向标准输出打印定长数组中的所有数值（以空格分隔）。
// 输入：
//   label  - 行首打印的标题文字（如变量名与单位）；
//   values - 定长 std::array 数值数组。
// 输出：无（直接输出到 std::cout）。
template <std::size_t N>
void printArray(const char* label, const std::array<double, N>& values) {
    std::cout << label;
    for (const auto v : values) {
        std::cout << ' ' << v;
    }
    std::cout << '\n';
}

}  // namespace

// 功能：向终端打印当前双臂仿真状态，包括时间、关节位置/速度/加速度、执行器输入、偏置力及左右末端位置。
// 输入：
//   arm - 双臂仿真对象引用。
// 输出：无（打印结果到 std::cout）。
void printSchoolState(const school::SchoolArm& arm) {
    const auto state = arm.state();
    const auto bias = arm.bias();
    std::cout << std::fixed << std::setprecision(6) << "\nt = " << state.time << " s\n";
    printArray("q [rad]", state.q);
    printArray("dq [rad/s]", state.dq);
    printArray("ddq [rad/s^2]", state.ddq);
    std::cout << "motor input [N m]";
    for (int i = 0; i < school::kDof; ++i) {
        const int motor = mj_name2id(arm.model(), mjOBJ_ACTUATOR, school::kMotorNames[i]);
        std::cout << ' ' << arm.data()->ctrl[motor];
    }
    std::cout << "\nbias C*dq+G [N m]";
    for (int i = 0; i < school::kDof; ++i) {
        std::cout << ' ' << bias[i];
    }
    const Eigen::Vector3d left = arm.leftToolPose().translation();
    const Eigen::Vector3d right = arm.rightToolPose().translation();
    std::cout << "\nleft  end XYZ [m] " << left.x() << ' ' << left.y() << ' ' << left.z();
    std::cout << "\nright end XYZ [m] " << right.x() << ' ' << right.y() << ' ' << right.z() << '\n';
}

namespace {

// 功能：打印 MuJoCo 版本、仿真步长、14 轴关节名称/角度范围/力矩上限及初始状态（对应 --info 模式）。
// 输入：
//   arm - 双臂仿真对象引用。
// 输出：无（打印结果到 std::cout）。
void printModel(school::SchoolArm& arm) {
    const auto* model = arm.model();
    std::cout << "MuJoCo " << mj_versionString() << ", dt " << arm.dt() << " s\n";
    for (int i = 0; i < school::kDof; ++i) {
        const int joint = mj_name2id(model, mjOBJ_JOINT, school::kJointNames[i]);
        std::cout << std::setw(2) << i << ' ' << school::kJointNames[i]
                  << "  q range [" << model->jnt_range[2 * joint] << ", "
                  << model->jnt_range[2 * joint + 1] << "] rad"
                  << "  torque limit +/-" << arm.torqueLimit()[i] << " N m\n";
    }
    printSchoolState(arm);
}

// GLFW 窗口回调共享的交互上下文结构体，绑定在 window user pointer 上。
struct ViewerInput {
    school::SchoolArm& arm;          // 被控双臂仿真对象引用。
    mjvCamera camera{};              // MuJoCo 三维视角相机状态。
    Mode mode{Mode::Position};       // 当前激活的控制模式（默认位置模式）。
    bool paused{};                   // 仿真暂停标志（空格键切换）。
    double x{}, y{};                 // 上一帧鼠标光标屏幕坐标 [px]，用于计算拖拽增量。
    void (*keys)(int) = nullptr;     // 可选的应用按键回调，窗口线程独占。
};

// 功能：GLFW 键盘事件回调，处理退出、暂停、复位、控制模式切换与状态打印。
// 输入：
//   window - GLFW 窗口指针；
//   key    - 按键编码；
//   action - 按键动作（仅响应 GLFW_PRESS）。
// 输出：无（直接修改 ViewerInput 或触发窗口关闭）。
void onKey(GLFWwindow* window, int key, int, int action, int) {
    if (action != GLFW_PRESS) {
        return;
    }
    auto& input = *static_cast<ViewerInput*>(glfwGetWindowUserPointer(window));
    if (input.keys) {
        input.keys(key);
        if (key >= GLFW_KEY_1 && key <= GLFW_KEY_3) {
            input.arm.reset();
            return;
        }
    }
    switch (key) {
        case GLFW_KEY_ESCAPE: glfwSetWindowShouldClose(window, true); break;
        case GLFW_KEY_SPACE: input.paused = !input.paused; break;
        case GLFW_KEY_R: input.arm.reset(); break;
        case GLFW_KEY_1: input.mode = Mode::Position; break;
        case GLFW_KEY_2: input.mode = Mode::Torque; break;
        case GLFW_KEY_P: printSchoolState(input.arm); break;
        default: break;
    }
}

// 功能：GLFW 鼠标移动回调，左键拖拽旋转视角，右键拖拽平移视角。
// 输入：
//   window - GLFW 窗口指针；
//   x, y   - 当前鼠标屏幕坐标 [px]。
// 输出：无（更新 input.x/y 及 MuJoCo 相机位姿）。
void onMouseMove(GLFWwindow* window, double x, double y) {
    auto& input = *static_cast<ViewerInput*>(glfwGetWindowUserPointer(window));
    const double dx = x - input.x;
    const double dy = y - input.y;
    input.x = x;
    input.y = y;
    int action = mjMOUSE_NONE;
    if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS) {
        action = mjMOUSE_ROTATE_V;
    } else if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS) {
        action = mjMOUSE_MOVE_V;
    }
    int width, height;
    glfwGetWindowSize(window, &width, &height);
    if (action != mjMOUSE_NONE && height > 0) {
        mjv_moveCamera(input.arm.model(), action, dx / height, dy / height, &input.camera);
    }
}

// 功能：GLFW 鼠标滚轮回调，控制三维相机缩放拉近/拉远。
// 输入：
//   window - GLFW 窗口指针；
//   offset - 纵向滚轮滚动量。
// 输出：无。
void onScroll(GLFWwindow* window, double, double offset) {
    auto& input = *static_cast<ViewerInput*>(glfwGetWindowUserPointer(window));
    mjv_moveCamera(input.arm.model(), mjMOUSE_ZOOM, 0, -0.05 * offset, &input.camera);
}

// 功能：从当前 OpenGL 帧缓冲读取 RGB 像素并按二进制 P6 格式写入 PPM 图像文件。
// 输入：
//   path     - 输出 PPM 文件路径；
//   viewport - 当前帧缓冲视口尺寸（宽、高）；
//   context  - MuJoCo 渲染上下文。
// 输出：无返回值；文件写入失败时抛出 std::runtime_error。
void saveFrame(const char* path, mjrRect viewport, const mjrContext& context) {
    const auto row_bytes = 3 * viewport.width;
    std::vector<unsigned char> pixels(row_bytes * viewport.height);
    mjr_readPixels(pixels.data(), nullptr, viewport, &context);
    std::ofstream out(path, std::ios::binary);
    out << "P6\n" << viewport.width << ' ' << viewport.height << "\n255\n";
    // OpenGL 帧缓冲原点在左下角，而 PPM 图像按从上到下的行序存储，因此需逆序写出各行。
    for (int row = viewport.height - 1; row >= 0; --row) {
        out.write(reinterpret_cast<const char*>(pixels.data() + row * row_bytes), row_bytes);
    }
    if (!out) {
        throw std::runtime_error("Cannot save frame.");
    }
}

// 功能：初始化 GLFW/OpenGL 窗口与 MuJoCo 渲染场景，并运行实时交互仿真或离屏预览导出。
// 输入：
//   arm     - 双臂仿真对象引用；
//   preview - 若非空，表示离屏运行 1.6 s 后保存一帧图像到该路径并退出；为 nullptr 时打开实时窗口；
//   control - 用户控制回调，每个仿真步调用一次；
//   overlay - 可选的渲染叠加回调（空则不追加显示内容）。
// 输出：无返回值；窗口/OpenGL 初始化或文件保存失败时抛出 std::runtime_error。
// keys 为应用按键回调，help 为底栏说明；两者为空时保留原有控制模式。
void runViewer(school::SchoolArm& arm, const char* preview, ControlStep control, SceneOverlay overlay,
               void (*keys)(int), const char* help) {
    // 1. 创建 OpenGL 上下文（预览模式下隐藏窗口离屏渲染）。
    if (!glfwInit()) {
        throw std::runtime_error("GLFW initialization failed.");
    }
    glfwWindowHint(GLFW_VISIBLE, preview ? GLFW_FALSE : GLFW_TRUE);
    const bool omnibot = mj_name2id(arm.model(), mjOBJ_BODY, "chassis_base") >= 0;
    const char* title = omnibot ? "OmniBot | MuJoCo" : "School dual-arm | MuJoCo C++";
    auto* window = glfwCreateWindow(1120, 740, title, nullptr, nullptr);
    if (!window) {
        glfwTerminate();
        throw std::runtime_error("Cannot create OpenGL window.");
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    // 2. 配置默认相机视角与键鼠交互回调。
    ViewerInput input{arm};
    input.keys = keys;
    mjv_defaultCamera(&input.camera);
    input.camera.azimuth = omnibot ? 152 : 135;
    input.camera.elevation = omnibot ? -14 : -20;
    input.camera.distance = omnibot ? 2.75 : 2.6;
    input.camera.lookat[0] = 0.0;
    input.camera.lookat[1] = 0.0;
    input.camera.lookat[2] = omnibot ? 0.79 : 0.9;
    glfwSetWindowUserPointer(window, &input);
    glfwGetCursorPos(window, &input.x, &input.y);
    glfwSetKeyCallback(window, onKey);
    glfwSetCursorPosCallback(window, onMouseMove);
    glfwSetScrollCallback(window, onScroll);

    // 3. 创建 MuJoCo 可视化场景与渲染上下文。
    mjvOption options;
    mjv_defaultOption(&options);
    mjvScene scene;
    mjv_defaultScene(&scene);
    mjv_makeScene(arm.model(), &scene, 1000);
    mjrContext context;
    mjr_defaultContext(&context);
    mjr_makeContext(arm.model(), &context, mjFONTSCALE_150);

    // 4. 主循环：按真实墙钟时间累积固定仿真步，渲染场景并叠加状态文字。
    auto wall_time = glfwGetTime();
    mjtNum remaining = 0;  // 尚未推进的累积物理时间 [s]。
    while (!glfwWindowShouldClose(window)) {
        const auto now = glfwGetTime();
        if (!input.paused) {
            // 窗口拖动/卡顿后将单帧追赶上限截断为 0.05 s，避免仿真雪崩。
            remaining += preview ? 1.6 : std::min(now - wall_time, 0.05);
            while (remaining >= arm.dt()) {
                control(arm, input.mode, false);
                remaining -= arm.dt();
            }
        }
        wall_time = now;

        mjrRect viewport{};
        glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
        if (viewport.width > 0 && viewport.height > 0) {
            mjv_updateScene(arm.model(), arm.data(), &options, nullptr,
                            &input.camera, mjCAT_ALL, &scene);
            // 先执行叠加回调（可向场景追加仅用于显示的几何体），再渲染并拼接 HUD 文本。
            std::string overlay_hud;
            if (overlay) {
                overlay(arm, scene, overlay_hud, input.paused || arm.time() == 0.0);
            }
            mjr_render(viewport, &scene, &context);

            // 拼接左上角状态 HUD（当前模式、仿真时间、左右末端坐标、左右关节角度 [deg]）。
            const auto state = arm.state();
            const Eigen::Vector3d left = arm.leftToolPose().translation();
            const Eigen::Vector3d right = arm.rightToolPose().translation();
            std::ostringstream status;
            status << std::fixed << std::setprecision(2)
                   << (help ? "MuJoCo | Virtual HAL" :
                       (input.mode == Mode::Position ? "Joint position (PD)" : "Joint torque"))
                   << (input.paused ? " / paused" : "") << "   t = " << state.time << " s";
            status << "\nL end [m] " << left.x() << ' ' << left.y() << ' ' << left.z()
                   << "    R end [m] " << right.x() << ' ' << right.y() << ' ' << right.z();
            status << (help ? "\nModel L [deg] " : "\nL q [deg] ");
            for (int i = 0; i < 7; ++i) {
                status << std::setprecision(0) << state.q[i] * 180 / mjPI << ' ';
            }
            status << (help ? "\nModel R [deg] " : "\nR q [deg] ");
            for (int i = 7; i < school::kDof; ++i) {
                status << std::setprecision(0) << state.q[i] * 180 / mjPI << ' ';
            }
            if (!overlay_hud.empty()) {
                status << '\n' << overlay_hud;
            }
            mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, status.str().c_str(),
                        nullptr, &context);
            mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, viewport,
                        help ? help : "1  Position   2  Torque   Space  Pause   R  Reset   P  Print state",
                        nullptr, &context);
            if (preview) {
                saveFrame(preview, viewport, context);
                break;
            }
            glfwSwapBuffers(window);
        }
        glfwPollEvents();
    }

    // 5. 释放渲染资源与 GLFW 窗口。
    mjr_freeContext(&context);
    mjv_freeScene(&scene);
    glfwDestroyWindow(window);
    glfwTerminate();
}

}  // namespace

// 功能：解析命令行参数并调度执行信息打印、离屏截图预览或实时三维仿真窗口。
// 输入：
//   argc    - 命令行参数个数；
//   argv    - 命令行参数数组：[scene.xml] [--info | --preview out.ppm | --simple]；
//   control - 每步仿真的用户控制回调；
//   overlay - 可选的渲染叠加回调。
// 输出：正常退出返回 0，出现错误或用法不合法时向 std::cerr 输出错误并返回 1。
// keys 与 help 为简易窗口的可选按键处理和使用说明。
int showSchool(int argc, char** argv, ControlStep control, SceneOverlay overlay,
               void (*keys)(int), const char* help) {
    try {
        int next = 1;  // 下一个待解析参数的位置，场景路径可以省略。
        const char* scene = next < argc && argv[next][0] != '-' ? argv[next++] : ARM_SCENE_PATH;
        const std::string mode = next < argc ? argv[next++] : "";
        school::SchoolArm arm(scene);
        if (mode == "--info" && next == argc) {
            printModel(arm);
        } else if (mode == "--preview" && next == argc - 1) {
            runViewer(arm, argv[next], control, overlay, keys, help);
        } else if (mode == "--simple" && next == argc) {
            runViewer(arm, nullptr, control, overlay, keys, help);
        } else if (mode.empty() && next == argc) {
#ifdef ARM_MUJOCO_NATIVE_VIEWER
            runNativeSchoolViewer(arm, scene, control, overlay, keys);
#else
            runViewer(arm, nullptr, control, overlay, keys, help);
#endif
        } else {
            throw std::runtime_error("Usage: arm_demo [scene.xml] [--info | --preview out.ppm | --simple]");
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
