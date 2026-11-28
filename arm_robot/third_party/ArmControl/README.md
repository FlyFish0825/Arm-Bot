# ArmControl C++ 机械臂控制库

ArmControl 是独立构建的 C++17 机械臂算法库。库提供单臂模型、逆运动学、关节插补和可按臂数配置的速度 QP。控制循环、状态反馈与指令下发由调用方接入。

| 模块 | 用途 |
| --- | --- |
| [RobotModel](include/arm_ctrl/robot_model.hpp) | 使用 RBDL 计算世界系位姿、工具与连杆点雅可比、重力和刚体逆动力学 |
| [inverse_kinematics](include/arm_ctrl/inverse_kinematics.hpp) | 从世界系工具位姿求关节角，提供单初值和多初值 DLS |
| [PositionController](include/arm_ctrl/position_controller.hpp) | 使用 Ruckig 生成受速度、加速度和 jerk 限制的关节参考 |
| [MultiArmVelocityQP](include/arm_ctrl/safety_velocity_qp.hpp) | 使用 DAQP 求解单臂或多臂的关节速度，接收调用方生成的约束 |
| [joint_demo](include/arm_ctrl/joint_demo.hpp) | J2 正弦参考与关节 PD 加重力补偿的演示辅助函数 |

当前模型支持固定底座的转轴串联臂，关节数由调用方的模板参数提供。UR5e 是六轴默认预设。七轴、八轴等其他构型用 `ArmParamsFor<N>` 提供各轴的零位变换、转轴、惯性和限位，再构造 `RobotModelFor<N>`。

每条臂使用自己的 `RobotModelFor<N>` 和 `PositionControllerFor<N>`。同轴数的多臂调用 `MultiArmVelocityQP<臂数, 约束容量, 每臂轴数>`。不同轴数的手臂可一起调用 `JointGroupVelocityQP<约束容量, 各臂轴数...>`。例如 `JointGroupVelocityQP<32, 6, 7, 8>` 会为三条臂求 21 个关节速度。定长接口和工作区按声明的布局准备。原来的六轴名字可继续使用。公开方法、参数和用法见 [接口调用手册](ArmControl接口调用手册.md)。

## 构建与测试

依赖为 Eigen、RBDL、Ruckig 和 DAQP，已安装在本机共享目录 `C:\coding\env`。先执行 `call C:\coding\env\env.cmd` 激活 GCC 15.2 工具链并导出各依赖变量，详见接口手册第 2 节。依赖在其他位置时，可设置 `Eigen3_DIR`、`RBDL_DIR`、`CUSTOM_RBDL_PATH`、`ruckig_DIR` 和 `daqp_DIR`。

从 CPP 根目录运行。

```powershell
cmake -S third_party/ArmControl -B third_party/ArmControl/build-library-tests -G Ninja -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=ON -DEigen3_DIR=%ARM_EIGEN3_DIR% -DRBDL_DIR=%ARM_RBDL_DIR% -DCUSTOM_RBDL_PATH=%ARM_RBDL_PATH% -Druckig_DIR=%ARM_RUCKIG_DIR% -Ddaqp_DIR=%ARM_DAQP_DIR%
cmake --build third_party/ArmControl/build-library-tests
ctest --test-dir third_party/ArmControl/build-library-tests --output-on-failure
```

测试覆盖模型有限差分、重力与动力学、IK、Ruckig 插补，以及不同臂数下的 DAQP 约束和工作区复用。Windows MinGW x64 还会运行三库组合调用的堆分配计数测试。

## 在其他项目中使用

已有目标 `my_app` 可以链接源码目标。

```cmake
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/third_party/ArmControl" "${CMAKE_CURRENT_BINARY_DIR}/armcontrol")
target_link_libraries(my_app PRIVATE arm_ctrl::core)
```

也可以先构建和安装一份 Release 静态库，再让调用项目通过 `find_package()` 查找。

```powershell
cmake -S third_party/ArmControl -B third_party/ArmControl/build-library-release -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DEigen3_DIR=%ARM_EIGEN3_DIR% -DRBDL_DIR=%ARM_RBDL_DIR% -DCUSTOM_RBDL_PATH=%ARM_RBDL_PATH% -Druckig_DIR=%ARM_RUCKIG_DIR% -Ddaqp_DIR=%ARM_DAQP_DIR%
cmake --build third_party/ArmControl/build-library-release
cmake --install third_party/ArmControl/build-library-release --prefix C:\coding\env\prefixes\armcontrol
```

```cmake
find_package(ArmControl 0.1 CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE arm_ctrl::core)
```

配置调用项目时，给 `CMAKE_PREFIX_PATH` 加入 ArmControl 和各计算依赖的安装前缀，或分别设置包目录。RBDL 使用上面的本机安装形式时，可同时设 `CUSTOM_RBDL_PATH` 为它的安装前缀。调用方应使用与所安装静态库匹配的编译器和架构。
