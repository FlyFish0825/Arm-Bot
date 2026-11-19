cmake_minimum_required(VERSION 3.20)

project(cpp_starter LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CASADI_SDK_ROOT "E:/software/CasADi/3.7.2/casadi")
set(casadi_DIR "${CASADI_SDK_ROOT}/cmake")
find_package(casadi CONFIG REQUIRED)



set(EIGEN3_SDK_ROOT "E:/software/Pinocchio/prefix/share/eigen3")
set(eigen3_DIR "${EIGEN3_SDK_ROOT}/cmake")
find_package(eigen3 CONFIG REQUIRED)



add_executable(main src/main.cpp)
target_link_libraries(main PRIVATE casadi::casadi)
target_link_libraries(main PRIVATE Eigen3::Eigen)


file(GLOB CASADI_DLLS "${CASADI_SDK_ROOT}/*.dll")
file(COPY ${CASADI_DLLS} DESTINATION "${CMAKE_BINARY_DIR}")



if(MSVC)
    target_compile_options(main PRIVATE /W4)
else()
    target_compile_options(main PRIVATE -Wall -Wextra -Wpedantic)
endif()
