# ArmControl C++ 机械臂控制库

ArmControl 是独立构建的 C++17 机械臂算法库。库提供单臂模型、逆运动学、关节插补和可按臂数配置的速度 QP。控制循环、状态反馈与指令下发由调用方接入。
修改这个库的代码的时候必须保证、各个模块互相解耦、而且代码的复用性较强、可读性要强、通用性要强。

| 模块 | 用途 |
| --- | --- |
| [RobotModel](include/arm_ctrl/model/robot_model.hpp) | 使用 RBDL 计算世界系位姿、工具与连杆点雅可比、重力和刚体逆动力学 |
| [inverse_kinematics](include/arm_ctrl/kinematics/inverse_kinematics.hpp) | 从世界系工具位姿求关节角，提供单初值和多初值 DLS |
| [PositionController](include/arm_ctrl/control/position_controller.hpp) | 使用 Ruckig 生成受速度、加速度和 jerk 限制的关节参考 |
| [MultiArmVelocityQP](include/arm_ctrl/control/safety_velocity_qp.hpp) | 使用 DAQP 求解单臂或多臂的关节速度，接收调用方生成的约束 |
| [AdmittanceController](include/arm_ctrl/control/admittance_controller.hpp) | 6 维各向异性导纳（逐方向 M/D/K、速度/漂移限幅、冻结恢复），输出目标工具位姿与旋量 |
| [ImpedanceController](include/arm_ctrl/control/impedance_controller.hpp) | 6 维各向异性阻抗（逐方向 K/D、重力/可插拔摩擦前馈（内置库仑+粘滞与 Stribeck，可自定义函数指针）、零空间姿态项、力矩限幅），输出关节力矩 |
| [joint_demo](include/arm_ctrl/demo/joint_demo.hpp) | J2 正弦参考与关节 PD 加重力补偿的演示辅助函数 |
| [urdf_model](include/arm_ctrl/io/urdf_model.hpp)（可选） | 解析 URDF 串联链为 `RobotModelData<N>`，并可导出只依赖 core 头文件的 C++ 模型头文件 |

当前模型支持固定底座的转轴串联臂，关节数由调用方的模板参数提供。UR5e 是六轴默认预设。七轴、八轴等其他构型用 `ArmParamsFor<N>` 提供各轴的零位变换、转轴、惯性和限位，再构造 `RobotModelFor<N>`。

每条臂使用自己的 `RobotModelFor<N>` 和 `PositionControllerFor<N>`。同轴数的多臂调用 `MultiArmVelocityQP<臂数, 约束容量, 每臂轴数>`。不同轴数的手臂可一起调用 `JointGroupVelocityQP<约束容量, 各臂轴数...>`。例如 `JointGroupVelocityQP<32, 6, 7, 8>` 会为三条臂求 21 个关节速度。定长接口和工作区按声明的布局准备。原来的六轴名字可继续使用。公开方法、参数和用法见 [接口调用手册](ArmControl接口调用手册.md)。

导纳控制器的 `update()` 和 `velocity()` 使用同一世界系旋量。线速度取限幅后的目标位置增量除以周期，角速度取前后两拍目标姿态的最短相对旋转向量除以周期。持续沿同一方向顶住行程边界时，该方向的目标速度降为零；沿边界滑动和反向离开仍然有效。控制周期应足够短，使每拍转角小于 π。在线缩小行程至当前漂移以内时，下一次积分会把目标直接裁回新边界，输出旋量反映此次实际位姿变化。

导纳采用半隐式欧拉积分。构造和 `setGains()` 均按轴检查 `K·dt²/M + 2D·dt/M < 4`，超过或等于边界时抛出 `std::invalid_argument`。允许 `D=0` 做无阻尼实验；需要自由响应衰减时可按所需阻尼比设置 `D = 2ζ√(MK)`，其中 ζ=1 为连续系统的临界阻尼，设置后仍须满足步长条件。

阻抗摩擦补偿仅在 `friction_model` 和 `friction_user` 均非空时启用。启用库仑＋黏滞或 Stribeck 模型时，分别传入 `FrictionParamsFor<N>` 或 `StribeckParamsFor<N>` 对象的地址；对象由调用方持有，生命周期须覆盖控制器的使用。仅填写 `friction_default_params` 也需显式传递其地址才能启用。阻抗控制器在力矩限幅前检查合成结果；任何关节出现非有限值时返回 `InvalidInput`，整组输出保持调用前的值。

## 构建与测试

依赖为 Eigen、RBDL、Ruckig 和 DAQP，已安装在本机共享目录 `C:\coding\env`。先执行 `call C:\coding\env\env.cmd` 激活 GCC 15.2 工具链并导出各依赖变量，详见接口手册第 2 节。依赖在其他位置时，可设置 `Eigen3_DIR`、`RBDL_DIR`、`CUSTOM_RBDL_PATH`、`ruckig_DIR` 和 `daqp_DIR`。

从 CPP 根目录运行。

```powershell
cmake -S third_party/ArmControl -B third_party/ArmControl/build-library-tests -G Ninja -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=ON -DEigen3_DIR=%ARM_EIGEN3_DIR% -DRBDL_DIR=%ARM_RBDL_DIR% -DCUSTOM_RBDL_PATH=%ARM_RBDL_PATH% -Druckig_DIR=%ARM_RUCKIG_DIR% -Ddaqp_DIR=%ARM_DAQP_DIR%
cmake --build third_party/ArmControl/build-library-tests
ctest --test-dir third_party/ArmControl/build-library-tests --output-on-failure
```

测试覆盖模型有限差分、重力与动力学、IK、Ruckig 插补，以及不同臂数下的 DAQP 约束和工作区复用。Windows MinGW x64 还会运行三库组合调用的堆分配计数测试。启用 `-DARM_CTRL_BUILD_URDF=ON -Dtinyxml2_DIR=...` 后另有 URDF 导入/导出测试。

## URDF 导入与模型导出（可选）

URDF 导入是独立组件，默认关闭；core 本身不依赖 TinyXML2。

```cmake
# 源码接入时显式打开
set(ARM_CTRL_BUILD_URDF ON)
add_subdirectory("third_party/ArmControl" ...)
target_link_libraries(my_app PRIVATE arm_ctrl::core)   # core-only 不需要 urdf
# 需要解析 URDF 时：
target_link_libraries(my_app PRIVATE arm_ctrl::urdf)
```

```cpp
#include <arm_ctrl/io/urdf_model.hpp>
const auto data = arm_ctrl::urdf::importUrdfModel<7>(path, "base_link", "left_eef");
const arm_ctrl::RobotModelFor<7> model(data.params);
```

`urdf_to_header` 可把模型导出为只依赖 `arm_ctrl/model/model_data.hpp` 的头文件，适合编译进下位机：

```bash
urdf_to_header --urdf robot.urdf --base base_link --tip tool0 --dof 6 \
               --out generated/robot_model.hpp --namespace robot_model --symbol robot
```

**升级已有工程时，请用新库同一版本的 `urdf_to_header` 从原始 URDF 重新生成模型头**，沿用原来的基座、末端、轴数、命名空间和符号名。旧生成头中的 `arm_ctrl/model_data.hpp` 已迁移到 `arm_ctrl/model/model_data.hpp`。本仓库的学校双臂可在工程根目录执行 `cmake --build build --target regenerate_school_models`，外部工程使用上面的生成命令，再重新编译调用方。

生成文件在运行时不需要 URDF/TinyXML2，只链接 `arm_ctrl::core` 即可构造 `RobotModelFor<N>`。安装后的包支持 CMake 组件：

```cmake
find_package(ArmControl 0.1 CONFIG REQUIRED COMPONENTS core urdf)
target_link_libraries(my_app PRIVATE arm_ctrl::urdf)
```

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
find_package(ArmControl 0.1 CONFIG REQUIRED COMPONENTS core)
target_link_libraries(my_app PRIVATE arm_ctrl::core)
```

需要 URDF 组件时改为 `COMPONENTS core urdf` 并链接 `arm_ctrl::urdf`；`CMAKE_PREFIX_PATH` 中还需能找到 TinyXML2。

配置调用项目时，给 `CMAKE_PREFIX_PATH` 加入 ArmControl 和各计算依赖的安装前缀，或分别设置包目录。RBDL 使用上面的本机安装形式时，可同时设 `CUSTOM_RBDL_PATH` 为它的安装前缀。调用方应使用与所安装静态库匹配的编译器和架构。
