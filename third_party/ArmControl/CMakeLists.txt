cmake_minimum_required(VERSION 3.20)
project(ArmControl VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

# URDF 导入是可选的独立组件：关闭时 core 完全不依赖 TinyXML2。
option(ARM_CTRL_BUILD_URDF "Build the optional URDF importer (requires TinyXML2)" OFF)
option(ARM_CTRL_BUILD_URDF_TOOL "Build urdf_to_header when the URDF importer is enabled" ON)

# 本机默认目录只用于从源码配置。安装包在使用方重新查找依赖。
if(NOT Eigen3_DIR AND EXISTS "E:/software/Pinocchio/prefix/share/eigen3/cmake/Eigen3Config.cmake")
    set(Eigen3_DIR "E:/software/Pinocchio/prefix/share/eigen3/cmake")
endif()
if(NOT RBDL_DIR AND EXISTS "E:/software/RBDL/cmake/RBDLConfig.cmake")
    set(RBDL_DIR "E:/software/RBDL/cmake")
    if(NOT DEFINED CUSTOM_RBDL_PATH)
        set(CUSTOM_RBDL_PATH "E:/software/RBDL")
    endif()
endif()
if(NOT ruckig_DIR AND EXISTS "E:/software/Ruckig/lib/cmake/ruckig/ruckig-config.cmake")
    set(ruckig_DIR "E:/software/Ruckig/lib/cmake/ruckig")
endif()
if(NOT daqp_DIR AND EXISTS "E:/software/DAQP/cmake/daqpConfig.cmake")
    set(daqp_DIR "E:/software/DAQP/cmake")
endif()

find_package(Eigen3 CONFIG REQUIRED)
find_package(RBDL CONFIG REQUIRED)
find_package(ruckig 0.19 CONFIG REQUIRED)
find_package(daqp CONFIG REQUIRED)
include(cmake/ArmControlDependencyTargets.cmake)

add_library(arm_ctrl_core STATIC
    src/robot_model.cpp
    src/inverse_kinematics.cpp
    src/box_qp_ik.cpp
    src/joint_demo.cpp
    src/position_controller.cpp
    src/cartesian_trajectory.cpp
    src/safety_velocity_qp.cpp
    src/admittance_controller.cpp
)
add_library(arm_ctrl::core ALIAS arm_ctrl_core)
set_target_properties(arm_ctrl_core PROPERTIES EXPORT_NAME core OUTPUT_NAME arm_ctrl)
target_include_directories(arm_ctrl_core PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
)
target_link_libraries(arm_ctrl_core
    PUBLIC Eigen3::Eigen
    PRIVATE arm_ctrl::rbdl ruckig::ruckig arm_ctrl::daqp
)
target_compile_features(arm_ctrl_core PUBLIC cxx_std_17)
if(MSVC)
    target_compile_options(arm_ctrl_core PRIVATE /W4 PUBLIC /utf-8)
else()
    target_compile_options(arm_ctrl_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

set(arm_control_package_dir "${CMAKE_INSTALL_LIBDIR}/cmake/ArmControl")
install(TARGETS arm_ctrl_core EXPORT ArmControlTargets
    ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
)
# core 头文件始终安装；URDF 头文件只在启用可选组件时安装。
install(DIRECTORY include/ DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}"
    FILES_MATCHING PATTERN "*.hpp"
    PATTERN "urdf_model.hpp" EXCLUDE
)
install(EXPORT ArmControlTargets NAMESPACE arm_ctrl:: DESTINATION "${arm_control_package_dir}")

if(ARM_CTRL_BUILD_URDF)
    find_package(tinyxml2 CONFIG REQUIRED)

    add_library(arm_ctrl_urdf STATIC src/urdf_model.cpp)
    add_library(arm_ctrl::urdf ALIAS arm_ctrl_urdf)
    set_target_properties(arm_ctrl_urdf PROPERTIES
        EXPORT_NAME urdf
        OUTPUT_NAME arm_ctrl_urdf
    )
    target_include_directories(arm_ctrl_urdf PUBLIC
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
        "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
    )
    target_link_libraries(arm_ctrl_urdf
        PUBLIC arm_ctrl::core
        PRIVATE tinyxml2::tinyxml2
    )
    target_compile_features(arm_ctrl_urdf PUBLIC cxx_std_17)
    if(MSVC)
        target_compile_options(arm_ctrl_urdf PRIVATE /W4 PUBLIC /utf-8)
    else()
        target_compile_options(arm_ctrl_urdf PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    install(TARGETS arm_ctrl_urdf EXPORT ArmControlUrdfTargets
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
    )
    install(FILES include/arm_ctrl/io/urdf_model.hpp
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/arm_ctrl/io"
    )
    install(EXPORT ArmControlUrdfTargets NAMESPACE arm_ctrl:: DESTINATION "${arm_control_package_dir}")

    if(ARM_CTRL_BUILD_URDF_TOOL)
        add_executable(urdf_to_header tools/urdf_to_header.cpp)
        target_link_libraries(urdf_to_header PRIVATE arm_ctrl::urdf)
        install(TARGETS urdf_to_header RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
    endif()
endif()
configure_package_config_file(
    cmake/ArmControlConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/ArmControlConfig.cmake"
    INSTALL_DESTINATION "${arm_control_package_dir}"
)
write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/ArmControlConfigVersion.cmake"
    VERSION "${PROJECT_VERSION}"
    COMPATIBILITY SameMinorVersion
)
install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/ArmControlConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/ArmControlConfigVersion.cmake"
    cmake/ArmControlDependencyTargets.cmake
    DESTINATION "${arm_control_package_dir}"
)

if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    include(CTest)
endif()

if(BUILD_TESTING AND CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    # Eigen 在启用断言时检查测试覆盖到的算法路径是否分配堆内存。
    target_compile_definitions(arm_ctrl_core PUBLIC EIGEN_RUNTIME_NO_MALLOC)

    foreach(module IN ITEMS config robot_model inverse_kinematics box_qp_ik differential_ik joint_demo position_controller cartesian_trajectory safety_velocity_qp joint_counts admittance_controller impedance_controller torque_rate_limiter compliance_extensions compliance_supervision)
        add_executable(test_${module} tests/test_${module}.cpp)
        target_link_libraries(test_${module} PRIVATE arm_ctrl::core)
        add_test(NAME ${module} COMMAND test_${module})
    endforeach()

    if(ARM_CTRL_BUILD_URDF)
        add_executable(test_urdf_model tests/test_urdf_model.cpp)
        target_link_libraries(test_urdf_model PRIVATE arm_ctrl::urdf)
        add_test(NAME urdf_model COMMAND test_urdf_model)
    endif()

    if(MINGW AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_SIZEOF_VOID_P EQUAL 8)
        add_executable(test_no_heap tests/test_no_heap.cpp)
        target_link_libraries(test_no_heap PRIVATE arm_ctrl::core)
        target_link_options(test_no_heap PRIVATE
            "-Wl,--wrap=malloc,--wrap=calloc,--wrap=realloc,--wrap=_Znwy,--wrap=_Znay")
        add_test(NAME library_calls_no_heap COMMAND test_no_heap)
    endif()
endif()
