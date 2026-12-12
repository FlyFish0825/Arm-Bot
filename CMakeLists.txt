# 构建 ArmControl 算法库、可选 URDF 组件与验证程序，并按选项构建 MuJoCo 仿真程序。
cmake_minimum_required(VERSION 3.20)
project(Arm_Robot LANGUAGES C CXX)

# 给 VS Code 的 clangd 导出真实编译参数，生成在 build/compile_commands.json。
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 关闭此选项即可在没有仿真 SDK 的环境中配置和构建。
option(ARM_BUILD_SIMULATION "Build the MuJoCo viewer and simulation demo" ON)
option(ARM_MUJOCO_NATIVE_VIEWER "Use the official MuJoCo Simulate interface" ON)

# 第三方库统一安装在 C:\coding\env，各包都从这些前缀目录查找。
set(ARM_ENV_ROOT "C:/coding/env" CACHE PATH
    "Shared toolchain and library root")
list(APPEND CMAKE_PREFIX_PATH
    "${ARM_ENV_ROOT}/prefixes/eigen"
    "${ARM_ENV_ROOT}/prefixes/armcontrol"
    "${ARM_ENV_ROOT}/prefixes/tinyxml2"
    "${ARM_ENV_ROOT}/prefixes/rbdl"
    "${ARM_ENV_ROOT}/prefixes/ruckig"
    "${ARM_ENV_ROOT}/prefixes/daqp"
)
set(CUSTOM_RBDL_PATH "${ARM_ENV_ROOT}/prefixes/rbdl" CACHE PATH
    "RBDL install root")

find_package(Eigen3 CONFIG REQUIRED)

# 内置 ArmControl 直接从源码构建：头文件位于工程内，clangd 可正常解析和跳转。
# URDF 导入是可选的 arm_ctrl::urdf 组件，只在本工程开发/仿真时需要。
set(ARM_CTRL_BUILD_URDF ON CACHE BOOL "Build the optional URDF importer" FORCE)
add_subdirectory(third_party/ArmControl)

# 独立的 URDF 正运动学验证/测试程序位于 tests/ 目录。
add_executable(school_urdf_fk tests/school_urdf_fk.cpp)
target_compile_definitions(school_urdf_fk PRIVATE
    ARM_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/models/school/school.urdf"
)
target_link_libraries(school_urdf_fk PRIVATE arm_ctrl::urdf)

# URDF 惯性导入与平行轴合并单元测试。
add_executable(urdf_inertia_test tests/urdf_inertia_test.cpp)
target_compile_definitions(urdf_inertia_test PRIVATE
    ARM_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/models/school/school.urdf"
)
target_link_libraries(urdf_inertia_test PRIVATE arm_ctrl::urdf)

# 生成头文件验证：只链接 arm_ctrl::core，不依赖 TinyXML2 或 URDF 文件。
add_executable(generated_model_test tests/generated_model_test.cpp)
target_compile_features(generated_model_test PRIVATE cxx_std_17)
target_include_directories(generated_model_test PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/models/school"
)
target_link_libraries(generated_model_test PRIVATE arm_ctrl::core)

# URDF 变更后手动执行一次，重新生成学校双臂模型头文件。
if(TARGET urdf_to_header)
    add_custom_target(regenerate_school_models
        COMMAND urdf_to_header
                --urdf "${CMAKE_CURRENT_SOURCE_DIR}/models/school/school.urdf"
                --base base_link --tip left_eef --dof 7
                --out "${CMAKE_CURRENT_SOURCE_DIR}/models/school/generated/left_arm_model.hpp"
                --namespace school_model --symbol left_arm
        COMMAND urdf_to_header
                --urdf "${CMAKE_CURRENT_SOURCE_DIR}/models/school/school.urdf"
                --base base_link --tip right_eef --dof 7
                --out "${CMAKE_CURRENT_SOURCE_DIR}/models/school/generated/right_arm_model.hpp"
                --namespace school_model --symbol right_arm
        DEPENDS urdf_to_header
        COMMENT "Regenerating school arm model headers"
        VERBATIM
    )
endif()

# 硬件抽象层（HAL）基础：统一状态/指令、CANFD 传输抽象与睿尔曼单关节驱动，只依赖 C++17 标准库。
find_package(Threads REQUIRED)
add_library(arm_hal STATIC
    src/hal/hal_types.cpp
    src/hal/can_transport.cpp
    src/hal/realman_joint_driver.cpp
    src/hal/realtime_loop.cpp
    src/hal/arm_hal.cpp
    src/hal/socketcan_transport.cpp
)
target_include_directories(arm_hal PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_compile_features(arm_hal PUBLIC cxx_std_17)
target_link_libraries(arm_hal PUBLIC Threads::Threads)
if(MSVC)
    target_compile_options(arm_hal PRIVATE /W4 /utf-8)
else()
    target_compile_options(arm_hal PRIVATE -Wall -Wextra -Wpedantic)
endif()

# HAL 验证测试：在环回模拟总线上核对协议打包解析、单位换算与实时循环行为。
add_executable(hal_test
    tests/hal_test.cpp
    tests/realman_loopback_transport.cpp
)
target_include_directories(hal_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/tests")
target_compile_features(hal_test PRIVATE cxx_std_17)
target_link_libraries(hal_test PRIVATE arm_hal)
if(MSVC)
    target_compile_options(hal_test PRIVATE /W4 /utf-8)
else()
    target_compile_options(hal_test PRIVATE -Wall -Wextra -Wpedantic)
endif()

# 实时线程零堆分配验证：链接器拦截分配函数，统计实时循环运行期间的分配次数。
if(MINGW AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_SIZEOF_VOID_P EQUAL 8)
    add_executable(hal_no_heap_test
        tests/hal_no_heap_test.cpp
        tests/realman_loopback_transport.cpp
    )
    target_include_directories(hal_no_heap_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/tests")
    target_compile_features(hal_no_heap_test PRIVATE cxx_std_17)
    target_link_libraries(hal_no_heap_test PRIVATE arm_hal)
    target_compile_options(hal_no_heap_test PRIVATE -Wall -Wextra -Wpedantic)
    target_link_options(hal_no_heap_test PRIVATE
        "-Wl,--wrap=malloc,--wrap=calloc,--wrap=realloc,--wrap=_Znwy,--wrap=_Znay"
    )
endif()

# 差分逆运动学 + HAL + 驱动整链集成验证：IK 输出经 HAL 约束后实际下发的偏差与闭环稳定性。
add_executable(ik_hal_integration_test
    tests/ik_hal_integration_test.cpp
    tests/realman_loopback_transport.cpp
)
target_include_directories(ik_hal_integration_test PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/tests"
    "${CMAKE_CURRENT_SOURCE_DIR}/models/school"
)
target_compile_features(ik_hal_integration_test PRIVATE cxx_std_17)
target_link_libraries(ik_hal_integration_test PRIVATE arm_hal arm_ctrl::core)
if(MSVC)
    target_compile_options(ik_hal_integration_test PRIVATE /W4 /utf-8)
else()
    target_compile_options(ik_hal_integration_test PRIVATE -Wall -Wextra -Wpedantic)
endif()

# L2 最小实时控制层：单臂位置参考生成与双 7 轴统一回调（C++17，不依赖 Ruckig）。
add_executable(dual_arm_control_test
    tests/dual_arm_control_test.cpp
    tests/realman_loopback_transport.cpp
)
target_include_directories(dual_arm_control_test PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_SOURCE_DIR}/tests"
)
target_compile_features(dual_arm_control_test PRIVATE cxx_std_17)
target_link_libraries(dual_arm_control_test PRIVATE arm_hal)
if(MSVC)
    target_compile_options(dual_arm_control_test PRIVATE /W4 /utf-8)
else()
    target_compile_options(dual_arm_control_test PRIVATE -Wall -Wextra -Wpedantic)
endif()

# L2 固定关节轨迹执行：五次 Hermite 插值、轨迹播放器与双臂同步执行。
add_executable(fixed_trajectory_test
    tests/fixed_trajectory_test.cpp
    tests/realman_loopback_transport.cpp
)
target_include_directories(fixed_trajectory_test PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_SOURCE_DIR}/tests"
)
target_compile_features(fixed_trajectory_test PRIVATE cxx_std_17)
target_link_libraries(fixed_trajectory_test PRIVATE arm_hal)
if(MSVC)
    target_compile_options(fixed_trajectory_test PRIVATE /W4 /utf-8)
else()
    target_compile_options(fixed_trajectory_test PRIVATE -Wall -Wextra -Wpedantic)
endif()

# 板上只读探针：通过 SocketCAN 初始化单关节并读取状态（不使能、不发运动指令）。
add_executable(board_probe tools/board_probe.cpp)
target_include_directories(board_probe PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_compile_features(board_probe PRIVATE cxx_std_17)
target_link_libraries(board_probe PRIVATE arm_hal)
if(MSVC)
    target_compile_options(board_probe PRIVATE /W4 /utf-8)
else()
    target_compile_options(board_probe PRIVATE -Wall -Wextra -Wpedantic)
endif()

# 板上小范围移动测试：单关节小幅往返，验证位置伺服与反馈链路。
add_executable(board_move_test tools/board_move_test.cpp)
target_include_directories(board_move_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_compile_features(board_move_test PRIVATE cxx_std_17)
target_link_libraries(board_move_test PRIVATE arm_hal)
if(MSVC)
    target_compile_options(board_move_test PRIVATE /W4 /utf-8)
else()
    target_compile_options(board_move_test PRIVATE -Wall -Wextra -Wpedantic)
endif()

# 仿真 SDK 只在启用仿真目标时查找和复制。
if(NOT ARM_BUILD_SIMULATION)
    return()
endif()

set(LAB_SDK "${ARM_ENV_ROOT}/prefixes/ur5e_lab" CACHE PATH
    "MuJoCo and GLFW archive root")

# MuJoCo 和 GLFW 使用 Windows SDK，按编译器选择对应的链接库。
set(MUJOCO_ROOT "${LAB_SDK}/mujoco")
set(GLFW_ROOT "${LAB_SDK}/glfw/glfw-3.5.1.bin.WIN64")
if(MSVC)
    set(MUJOCO_LINK "${MUJOCO_ROOT}/lib/mujoco.lib")
    set(GLFW_BIN "${GLFW_ROOT}/lib-vc2022")
    set(GLFW_LINK "${GLFW_BIN}/glfw3dll.lib")
else()
    set(MUJOCO_LINK "${MUJOCO_ROOT}/bin/mujoco.dll")
    set(GLFW_BIN "${GLFW_ROOT}/lib-mingw-w64")
    set(GLFW_LINK "${GLFW_BIN}/libglfw3dll.a")
endif()

# 主程序。新增属于本目标的 .c 或 .cpp 文件时，在这里逐个列出。
# .h 和 .hpp 通过 #include 使用，CMake 会跟踪它们的变化。
add_executable(arm_demo)
target_sources(arm_demo PRIVATE
    src/main.cpp
    src/support/school_viewer.cpp
    src/collision/school_collision.cpp
    src/collision/self_collision.cpp
)

target_compile_features(arm_demo PRIVATE c_std_11 cxx_std_17)
target_compile_definitions(arm_demo PRIVATE
    ARM_SCENE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/models/school/scene.xml"
)

# 项目内部头文件从 src 查找；生成的模型头文件从 models/school 查找。
target_include_directories(arm_demo PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_SOURCE_DIR}/models/school"
)
target_include_directories(arm_demo SYSTEM PRIVATE
    "${MUJOCO_ROOT}/include"
    "${GLFW_ROOT}/include"
)
target_link_libraries(arm_demo PRIVATE
    "${MUJOCO_LINK}"
    "${GLFW_LINK}"
    Eigen3::Eigen
    arm_ctrl::core
)

if(MSVC)
    target_compile_options(arm_demo PRIVATE /W4)
else()
    target_compile_options(arm_demo PRIVATE -Wall -Wextra -Wpedantic)
endif()

# 可执行文件和运行库放在同一个构建目录，便于从脚本或 VS Code 启动。
set_target_properties(arm_demo PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "$<1:${CMAKE_CURRENT_BINARY_DIR}>"
)
configure_file("${MUJOCO_ROOT}/bin/mujoco.dll" mujoco.dll COPYONLY)
configure_file("${GLFW_BIN}/glfw3.dll" glfw3.dll COPYONLY)

# 虚拟双臂与原有演示共用查看器，物理步长同时作为 HAL 与 L2 的控制周期。
add_executable(arm_sim src/simulation/main.cpp src/support/school_viewer.cpp)
target_compile_features(arm_sim PRIVATE cxx_std_17)
target_include_directories(arm_sim SYSTEM PRIVATE "${MUJOCO_ROOT}/include" "${GLFW_ROOT}/include")
set(OMNIBOT_URDF "${CMAKE_CURRENT_SOURCE_DIR}/models/omnibot_config/description/scene.urdf")
set(OMNIBOT_SCENE "${CMAKE_CURRENT_BINARY_DIR}/omnibot_scene.xml")
find_program(OMNIBOT_PYTHON NAMES python3 python)
if(NOT OMNIBOT_PYTHON)
    set(OMNIBOT_PYTHON python)
endif()
add_custom_command(OUTPUT "${OMNIBOT_SCENE}"
    COMMAND "${OMNIBOT_PYTHON}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/omnibot_mjcf.py"
            "${OMNIBOT_URDF}" "${OMNIBOT_SCENE}"
    DEPENDS "${OMNIBOT_URDF}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/omnibot_mjcf.py"
    VERBATIM)
target_sources(arm_sim PRIVATE "${OMNIBOT_SCENE}")
target_compile_definitions(arm_sim PRIVATE ARM_SCENE_PATH="${OMNIBOT_SCENE}")
target_link_libraries(arm_sim PRIVATE arm_hal arm_ctrl::core "${MUJOCO_LINK}" "${GLFW_LINK}" Eigen3::Eigen)
set_target_properties(arm_sim PROPERTIES RUNTIME_OUTPUT_DIRECTORY "$<1:${CMAKE_CURRENT_BINARY_DIR}>")
if(MSVC)
    target_compile_options(arm_sim PRIVATE /W4 /utf-8)
else()
    target_compile_options(arm_sim PRIVATE -Wall -Wextra -Wpedantic)
endif()

# 自碰撞胶囊监控原型：机身+双臂的胶囊包络拟合、逐拍距离统计与 MuJoCo 叠加显示。
add_executable(collision_demo)
target_sources(collision_demo PRIVATE
    src/collision/collision_demo.cpp
    src/collision/school_collision.cpp
    src/collision/self_collision.cpp
    src/support/school_viewer.cpp
)
target_compile_features(collision_demo PRIVATE c_std_11 cxx_std_17)
target_compile_definitions(collision_demo PRIVATE
    ARM_SCENE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/models/school/scene.xml"
)
target_include_directories(collision_demo PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_SOURCE_DIR}/models/school"
)
target_include_directories(collision_demo SYSTEM PRIVATE
    "${MUJOCO_ROOT}/include"
    "${GLFW_ROOT}/include"
)
target_link_libraries(collision_demo PRIVATE
    "${MUJOCO_LINK}"
    "${GLFW_LINK}"
    Eigen3::Eigen
    arm_ctrl::core
)
if(MSVC)
    target_compile_options(collision_demo PRIVATE /W4)
else()
    target_compile_options(collision_demo PRIVATE -Wall -Wextra -Wpedantic)
endif()
set_target_properties(collision_demo PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "$<1:${CMAKE_CURRENT_BINARY_DIR}>"
)

# 复用同一份 MuJoCo SDK 中的官方查看器源码与 DLL。上游使用 LodePNG 保存截图。
if(ARM_MUJOCO_NATIVE_VIEWER)
    set(MUJOCO_SIMULATE_DIR "${MUJOCO_ROOT}/simulate")
    if(NOT EXISTS "${MUJOCO_SIMULATE_DIR}/simulate.cc")
        # 缺少 SDK 内的官方查看器源码时自动降级为精简窗口，避免默认配置直接失败。
        message(WARNING
            "MuJoCo Simulate sources not found at ${MUJOCO_SIMULATE_DIR}; "
            "falling back to the simple viewer (ARM_MUJOCO_NATIVE_VIEWER=OFF). "
            "Install the MuJoCo 4.0.1 SDK to enable the official Simulate interface.")
        set(ARM_MUJOCO_NATIVE_VIEWER OFF)
    endif()
endif()

if(ARM_MUJOCO_NATIVE_VIEWER)
    include(FetchContent)
    if(POLICY CMP0135)
        cmake_policy(SET CMP0135 NEW)
    endif()
    FetchContent_Declare(lodepng
        URL https://codeload.github.com/lvandeve/lodepng/tar.gz/22561883dd63fd1850f18e1f6adac321e4f609b0
        URL_HASH SHA256=f18bb3b6fb7e0cf8500fd84a46d9047b609a346be2e21609d20893d547182830
    )
    FetchContent_MakeAvailable(lodepng)

    add_library(mujoco_simulate_ui STATIC
        "${MUJOCO_SIMULATE_DIR}/simulate.cc"
        "${MUJOCO_SIMULATE_DIR}/platform_ui_adapter.cc"
        "${MUJOCO_SIMULATE_DIR}/glfw_adapter.cc"
        "${MUJOCO_SIMULATE_DIR}/glfw_dispatch.cc"
        "${lodepng_SOURCE_DIR}/lodepng.cpp"
    )
    target_compile_features(mujoco_simulate_ui PUBLIC cxx_std_17)
    target_compile_definitions(mujoco_simulate_ui PUBLIC GLFW_INCLUDE_NONE)
    target_include_directories(mujoco_simulate_ui SYSTEM PUBLIC
        "${MUJOCO_SIMULATE_DIR}" "${MUJOCO_ROOT}/include" "${GLFW_ROOT}/include"
    )
    target_include_directories(mujoco_simulate_ui SYSTEM PRIVATE "${lodepng_SOURCE_DIR}")
    target_link_libraries(mujoco_simulate_ui PUBLIC "${MUJOCO_LINK}" "${GLFW_LINK}")

    foreach(demo IN ITEMS arm_demo collision_demo arm_sim)
        target_sources(${demo} PRIVATE src/support/school_native_viewer.cpp)
        target_compile_definitions(${demo} PRIVATE ARM_MUJOCO_NATIVE_VIEWER)
        target_link_libraries(${demo} PRIVATE mujoco_simulate_ui)
    endforeach()
endif()

# 自碰撞监控验证程序：胶囊距离、相邻间隙、非相邻碰撞与单拍耗时。
add_executable(self_collision_test)
target_sources(self_collision_test PRIVATE
    tests/self_collision_test.cpp
    src/collision/school_collision.cpp
    src/collision/self_collision.cpp
)
target_compile_features(self_collision_test PRIVATE c_std_11 cxx_std_17)
target_compile_definitions(self_collision_test PRIVATE
    ARM_SCENE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/models/school/scene.xml"
)
target_include_directories(self_collision_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_include_directories(self_collision_test SYSTEM PRIVATE "${MUJOCO_ROOT}/include")
target_link_libraries(self_collision_test PRIVATE
    "${MUJOCO_LINK}"
    Eigen3::Eigen
)
if(MSVC)
    target_compile_options(self_collision_test PRIVATE /W4)
else()
    target_compile_options(self_collision_test PRIVATE -Wall -Wextra -Wpedantic)
endif()
set_target_properties(self_collision_test PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "$<1:${CMAKE_CURRENT_BINARY_DIR}>"
)
