#include "viewer.hpp"

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

template <std::size_t N>
void printVector(const char* label, const std::array<mjtNum, N>& values) {
    std::cout << label;
    for (const auto v : values) {
        std::cout << ' ' << v;
    }
    std::cout << '\n';
}

void printState(Ur5e& arm) {
    const auto state = arm.state();
    const auto dynamics = arm.dynamics();
    std::cout << std::fixed << std::setprecision(6) << "\nt = " << state.time << " s\n";
    printVector("q [rad]", state.q);
    printVector("dq [rad/s]", state.dq);
    printVector("ddq [rad/s^2]", state.ddq);
    printVector("drive torque [N m]", state.torque);
    printVector("TCP XYZ [m]", state.tcp_xyz);
    printVector("TCP rotation (row-major)", state.tcp_rotation);
    printVector("G [N m]", dynamics.gravity);
    printVector("C*dq [N m]", dynamics.velocity_bias);
    printVector("passive torque [N m]", dynamics.passive);
    std::cout << "M [kg m^2], one row per line\n";
    for (int row = 0; row < 6; ++row) {
        Joints values{};
        std::copy_n(dynamics.mass_matrix.data() + 6 * row, 6, values.begin());
        printVector("", values);
    }
}

void printModel(Ur5e& arm) {
    const auto* model = arm.model();
    std::cout << "MuJoCo " << mj_versionString() << ", dt " << arm.dt() << " s\n";
    printVector("gravity vector [m/s^2]", Vec3{
        model->opt.gravity[0], model->opt.gravity[1], model->opt.gravity[2]});
    for (int i = 0; i < 6; ++i) {
        std::cout << i + 1 << ' ' << mj_id2name(model, mjOBJ_JOINT, i)
                  << "  q range [" << model->jnt_range[2 * i] << ", "
                  << model->jnt_range[2 * i + 1] << "] rad"
                  << "  drive torque range [" << model->actuator_forcerange[2 * i] << ", "
                  << model->actuator_forcerange[2 * i + 1] << "] N m\n";
    }
    for (int i = 1; i < model->nbody; ++i) {
        std::cout << mj_id2name(model, mjOBJ_BODY, i) << " mass [kg] " << model->body_mass[i];
        const auto* com = model->body_ipos + 3 * i;
        const auto* inertia = model->body_inertia + 3 * i;
        printVector("  COM in body [m]", Vec3{com[0], com[1], com[2]});
        printVector("  COM principal inertia [kg m^2]", Vec3{inertia[0], inertia[1], inertia[2]});
    }
    printState(arm);
}

void checkMotion(Ur5e& arm, Mode mode, ControlStep control) {
    arm.reset();
    const auto initial = arm.state();
    while (arm.data()->time < 1.6) {
        control(arm, mode);
    }
    const auto current = arm.state();
    const auto distance = mju_dist3(initial.tcp_xyz.data(), current.tcp_xyz.data());
    std::cout << (mode == Mode::Position ? "Position" : "Torque")
              << " mode: J2 moved " << current.q[1] - initial.q[1]
              << " rad, TCP moved " << distance << " m\n";
    if (!std::isfinite(distance) || distance < 0.05) {
        throw std::runtime_error("The example did not move the arm as expected.");
    }
}

struct ViewerInput {
    Ur5e& arm;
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

void runViewer(Ur5e& arm, const char* preview, ControlStep control) {
    if (!glfwInit()) {
        throw std::runtime_error("GLFW initialization failed.");
    }
    glfwWindowHint(GLFW_VISIBLE, preview ? GLFW_FALSE : GLFW_TRUE);
    auto* window = glfwCreateWindow(1120, 740, "UR5e | MuJoCo C++", nullptr, nullptr);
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
    input.camera.distance = 1.8;
    input.camera.lookat[0] = 0.1;
    input.camera.lookat[1] = -0.25;
    input.camera.lookat[2] = 0.43;
    glfwSetWindowUserPointer(window, &input);
    glfwGetCursorPos(window, &input.x, &input.y);
    glfwSetKeyCallback(window, onKey);
    glfwSetCursorPosCallback(window, onMouseMove);
    glfwSetScrollCallback(window, onScroll);

    mjvOption options;
    mjv_defaultOption(&options);
    options.geomgroup[3] = 0;  // Hide the collision proxies without disabling collisions.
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
            std::ostringstream status;
            status << std::fixed << std::setprecision(2)
                   << (input.mode == Mode::Position ? "Joint position" : "Joint torque (PD + G)")
                   << (input.paused ? " / paused" : "") << "   t = " << state.time << " s"
                   << "\nTCP [m]    " << state.tcp_xyz[0] << "   " << state.tcp_xyz[1]
                   << "   " << state.tcp_xyz[2] << "\nq [deg]    ";
            for (const auto angle : state.q) {
                status << std::setprecision(1) << angle * 180 / mjPI << "   ";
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

int showUr5e(int argc, char** argv, ControlStep control) {
    try {
        const char* scene = argc > 1 ? argv[1] : "universal_robots_ur5e/scene.xml";
        const std::string mode = argc > 2 ? argv[2] : "";
        Ur5e arm(scene);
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
            throw std::runtime_error("Usage: ur5e_demo [scene.xml] [--info | --check | --preview out.ppm]");
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
