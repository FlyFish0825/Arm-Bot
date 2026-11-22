cmake_minimum_required(VERSION 3.20)
project(UR5e_Study LANGUAGES C CXX)

# 给 VS Code 的 clangd 导出真实编译参数，生成在 build/compile_commands.json。
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 本机安装的第三方库。更换 SDK 位置时可通过 CMake 缓存变量指定目录。
set(Eigen3_DIR "E:/software/Pinocchio/prefix/share/eigen3/cmake" CACHE PATH
    "Directory containing Eigen3Config.cmake")
set(casadi_DIR "E:/software/CasADi/3.7.2/casadi/cmake" CACHE PATH
    "Directory containing casadi-config.cmake")
set(LAB_SDK "E:/software/UR5e_MuJoCo_Lab" CACHE PATH
    "MuJoCo and GLFW archive root")

find_package(Eigen3 CONFIG REQUIRED)
find_package(casadi CONFIG REQUIRED)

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
add_executable(ur5e_demo)
target_sources(ur5e_demo PRIVATE
    src/main.cpp
    src/support/viewer.cpp
)

target_compile_features(ur5e_demo PRIVATE c_std_11 cxx_std_17)
target_compile_definitions(ur5e_demo PRIVATE
    UR5E_SCENE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/models/ur5e/scene.xml"
)

# 项目内部头文件从 src 查找。外部 SDK 的头文件按系统头处理。
target_include_directories(ur5e_demo PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_include_directories(ur5e_demo SYSTEM PRIVATE
    "${MUJOCO_ROOT}/include"
    "${GLFW_ROOT}/include"
)
target_link_libraries(ur5e_demo PRIVATE
    "${MUJOCO_LINK}"
    "${GLFW_LINK}"
    Eigen3::Eigen
    casadi::casadi
)

if(MSVC)
    target_compile_options(ur5e_demo PRIVATE /W4)
else()
    target_compile_options(ur5e_demo PRIVATE -Wall -Wextra -Wpedantic)
endif()

# 可执行文件和运行库放在同一个构建目录，便于从脚本或 VS Code 启动。
set_target_properties(ur5e_demo PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "$<1:${CMAKE_CURRENT_BINARY_DIR}>"
)
configure_file("${MUJOCO_ROOT}/bin/mujoco.dll" mujoco.dll COPYONLY)
configure_file("${GLFW_BIN}/glfw3.dll" glfw3.dll COPYONLY)

# CasADi 会在运行时加载求解器插件，因此复制 SDK 中的所有 DLL。
get_target_property(CASADI_DLL casadi::casadi IMPORTED_LOCATION_RELEASE)
get_filename_component(CASADI_RUNTIME_DIR "${CASADI_DLL}" DIRECTORY)
file(GLOB CASADI_RUNTIME_DLLS "${CASADI_RUNTIME_DIR}/*.dll")
file(COPY ${CASADI_RUNTIME_DLLS} DESTINATION "${CMAKE_CURRENT_BINARY_DIR}")
