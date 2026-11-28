#include "school_viewer.hpp"

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

template <std::size_t N>
void printArray(const char* label, const std::array<double, N>& values) {
    std::cout << label;
    for (const auto v : values) {
        std::cout << ' ' << v;
    }
    std::cout << '\n';
}

void printState(school::SchoolArm& arm) {
    const auto state = arm.state();
    const auto bias = arm.bias();
    std::cout << std::fixed << std::setprecision(6) << "\nt = " << state.time << " s\n";
    printArray("q [rad]", state.q);
    printArray("dq [rad/s]", state.dq);
    printArray("ddq [rad/s^2]", state.ddq);
    std::cout << "last torque [N m]";
    for (int i = 0; i < school::kDof; ++i) {
        std::cout << ' ' << arm.lastTorque()[i];
    }
    std::cout << "\nbias C*dq+G [N m]";
    for (int i = 0; i < school::kDof; ++i) {
        std::cout << ' ' << bias[i];
    }
    const auto left = arm.leftToolPose().translation();
    const auto right = arm.rightToolPose().translation();
    std::cout << "\nleft  end XYZ [m] " << left.x() << ' ' << left.y() << ' ' << left.z();
    std::cout << "\nright end XYZ [m] " << right.x() << ' ' << right.y() << ' ' << right.z() << '\n';
}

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
    printState(arm);
}

void checkMotion(school::SchoolArm& arm, Mode mode, ControlStep control) {
    arm.reset();
    const auto initial = arm.state();
    const auto initial_left = arm.leftToolPose().translation();
    const auto initial_right = arm.rightToolPose().translation();
    double left_max = 0.0;
    double right_max = 0.0;
    while (arm.time() < 1.6) {
        control(arm, mode);
        left_max = std::max(left_max, (arm.leftToolPose().translation() - initial_left).norm());
        right_max = std::max(right_max, (arm.rightToolPose().translation() - initial_right).norm());
    }
    const auto current = arm.state();
    std::cout << (mode == Mode::Position ? "Position" : "Torque")
              << " mode: left J2 moved " << current.q[1] - initial.q[1]
              << " rad, max end travel left " << left_max
              << " m, right " << right_max << " m\n";
    if (!std::isfinite(left_max) || (left_max < 0.02 && right_max < 0.02)) {
        throw std::runtime_error("The example did not move the arm as expected.");
    }
}

struct ViewerInput {
    school::SchoolArm& arm;
    mjvCamera camera{};
    Mode mode{Mode::Position};
    bool paused{};
    double x{}, y{};
};

void onKey(GLFWwindow* window, int key, int, int action, int) {
    if (action != GLFW_PRESS) {
        return;
    }
    auto& input = *static_cast<ViewerInput*>(glfwGetWindowUserPointer(window));
    switch (key) {
        case GLFW_KEY_ESCAPE: glfwSetWindowShouldClose(window, true); break;
        case GLFW_KEY_SPACE: input.paused = !input.paused; break;
        case GLFW_KEY_R: input.arm.reset(); break;
        case GLFW_KEY_1: input.mode = Mode::Position; break;
        case GLFW_KEY_2: input.mode = Mode::Torque; break;
        case GLFW_KEY_P: printState(input.arm); break;
        default: break;
    }
}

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

void onScroll(GLFWwindow* window, double, double offset) {
    auto& input = *static_cast<ViewerInput*>(glfwGetWindowUserPointer(window));
    mjv_moveCamera(input.arm.model(), mjMOUSE_ZOOM, 0, -0.05 * offset, &input.camera);
}

void saveFrame(const char* path, mjrRect viewport, const mjrContext& context) {
    const auto row_bytes = 3 * viewport.width;
    std::vector<unsigned char> pixels(row_bytes * viewport.height);
    mjr_readPixels(pixels.data(), nullptr, viewport, &context);
    std::ofstream out(path, std::ios::binary);
    out << "P6\n" << viewport.width << ' ' << viewport.height << "\n255\n";
    for (int row = viewport.height - 1; row >= 0; --row) {
        out.write(reinterpret_cast<const char*>(pixels.data() + row * row_bytes), row_bytes);
    }
    if (!out) {
        throw std::runtime_error("Cannot save frame.");
    }
}

void runViewer(school::SchoolArm& arm, const char* preview, ControlStep control) {
    if (!glfwInit()) {
        throw std::runtime_error("GLFW initialization failed.");
    }
    glfwWindowHint(GLFW_VISIBLE, preview ? GLFW_FALSE : GLFW_TRUE);
    auto* window = glfwCreateWindow(1120, 740, "School dual-arm | MuJoCo C++", nullptr, nullptr);
    if (!window) {
        glfwTerminate();
        throw std::runtime_error("Cannot create OpenGL window.");
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    ViewerInput input{arm};
    mjv_defaultCamera(&input.camera);
    input.camera.azimuth = 135;
    input.camera.elevation = -20;
    input.camera.distance = 2.6;
    input.camera.lookat[0] = 0.0;
    input.camera.lookat[1] = 0.0;
    input.camera.lookat[2] = 0.9;
    glfwSetWindowUserPointer(window, &input);
    glfwGetCursorPos(window, &input.x, &input.y);
    glfwSetKeyCallback(window, onKey);
    glfwSetCursorPosCallback(window, onMouseMove);
    glfwSetScrollCallback(window, onScroll);

    mjvOption options;
    mjv_defaultOption(&options);
    mjvScene scene;
    mjv_defaultScene(&scene);
    mjv_makeScene(arm.model(), &scene, 1000);
    mjrContext context;
    mjr_defaultContext(&context);
    mjr_makeContext(arm.model(), &context, mjFONTSCALE_150);

    auto wall_time = glfwGetTime();
    mjtNum remaining = 0;
    while (!glfwWindowShouldClose(window)) {
        const auto now = glfwGetTime();
        if (!input.paused) {
            remaining += preview ? 1.6 : std::min(now - wall_time, 0.05);
            while (remaining >= arm.dt()) {
                control(arm, input.mode);
                remaining -= arm.dt();
            }
        }
        wall_time = now;

        mjrRect viewport{};
        glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
        if (viewport.width > 0 && viewport.height > 0) {
            mjv_updateScene(arm.model(), arm.data(), &options, nullptr,
                            &input.camera, mjCAT_ALL, &scene);
            mjr_render(viewport, &scene, &context);
            const auto state = arm.state();
            const auto left = arm.leftToolPose().translation();
            const auto right = arm.rightToolPose().translation();
            std::ostringstream status;
            status << std::fixed << std::setprecision(2)
                   << (input.mode == Mode::Position ? "Joint position (PD)" : "Joint torque")
                   << (input.paused ? " / paused" : "") << "   t = " << state.time << " s";
            status << "\nL end [m] " << left.x() << ' ' << left.y() << ' ' << left.z()
                   << "    R end [m] " << right.x() << ' ' << right.y() << ' ' << right.z();
            status << "\nL q [deg] ";
            for (int i = 0; i < 7; ++i) {
                status << std::setprecision(0) << state.q[i] * 180 / mjPI << ' ';
            }
            status << "\nR q [deg] ";
            for (int i = 7; i < school::kDof; ++i) {
                status << std::setprecision(0) << state.q[i] * 180 / mjPI << ' ';
            }
            mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, status.str().c_str(),
                        nullptr, &context);
            mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, viewport,
                        "1  Position   2  Torque   Space  Pause   R  Reset   P  Print state",
                        nullptr, &context);
            if (preview) {
                saveFrame(preview, viewport, context);
                break;
            }
            glfwSwapBuffers(window);
        }
        glfwPollEvents();
    }

    mjr_freeContext(&context);
    mjv_freeScene(&scene);
    glfwDestroyWindow(window);
    glfwTerminate();
}

}  // namespace

int showSchool(int argc, char** argv, ControlStep control) {
    try {
        const char* scene = argc > 1 ? argv[1] : ARM_SCENE_PATH;
        const std::string mode = argc > 2 ? argv[2] : "";
        school::SchoolArm arm(scene);
        if (mode == "--info") {
            printModel(arm);
        } else if (mode == "--check") {
            checkMotion(arm, Mode::Position, control);
            checkMotion(arm, Mode::Torque, control);
        } else if (mode == "--preview" && argc == 4) {
            runViewer(arm, argv[3], control);
        } else if (mode.empty()) {
            runViewer(arm, nullptr, control);
        } else {
            throw std::runtime_error("Usage: arm_demo [scene.xml] [--info | --check | --preview out.ppm]");
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}