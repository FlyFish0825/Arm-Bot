# ArmControl 接口调用手册

本手册适用于 `third_party/ArmControl` 中的 ArmControl 库，已安装版本位于 `C:\coding\env\prefixes\armcontrol`。先按第 2 节接入 CMake，再到对应模块查头文件、参数和返回状态。公共接口位于 `arm_ctrl` 命名空间。库支持固定底座的转轴串联臂，各臂的关节数和参与求解的臂数在调用方声明。UR5e 是六轴默认参数预设。

## 目录

- [1. 按手里的输入选择模块](#1-按手里的输入选择模块)
- [2. 构建与接入](#2-构建与接入)
- [3. 公共类型、单位和坐标系](#3-公共类型单位和坐标系)
- [4. RobotModelFor\<N\>｜从关节状态计算机械臂](#4-robotmodelfornn从关节状态计算机械臂)
- [5. 逆运动学｜从世界系工具目标得到关节角](#5-逆运动学从世界系工具目标得到关节角)
- [6. PositionControllerFor\<N\>｜生成下一拍关节参考](#6-positioncontrollernn生成下一拍关节参考)
- [7. 速度 QP｜选择臂数和每臂轴数](#7-速度-qp选择臂数和每臂轴数)
- [8. 关节参考与力矩辅助函数](#8-关节参考与力矩辅助函数)
- [9. 常见问题与排查](#9-常见问题与排查)

## 1. 按手里的输入选择模块

| 已有输入 | 模块 | 输出 |
| --- | --- | --- |
| 当前关节角 `q`、关节速度 `dq`、所需关节加速度 `ddq` | [RobotModel](include/arm_ctrl/robot_model.hpp)，使用 RBDL | 工具和连杆的世界系位姿、雅可比、重力与刚体逆动力学 |
| 目标工具位姿 | [inverseKinematicsMultiStart](include/arm_ctrl/inverse_kinematics.hpp) | 满足位姿容差和关节限位的关节目标，或失败状态 |
| 当前 `q/dq/ddq` 和目标关节角 | [PositionController](include/arm_ctrl/position_controller.hpp)，使用 Ruckig | 下一拍关节位置、速度、加速度参考 |
| 各臂关节角、工具雅可比、期望工具速度、线性约束 | [MultiArmVelocityQP](include/arm_ctrl/safety_velocity_qp.hpp)，使用 DAQP | 各臂关节速度和求解状态 |
| 仿真时间和实测关节状态 | [joint_demo](include/arm_ctrl/joint_demo.hpp) | J2 正弦参考、关节 PD 加重力补偿的力矩 |

```text
目标工具位姿 → 多初值 IK → 目标关节角 → Ruckig → 每拍关节位置、速度、加速度

各臂实测关节角 → RBDL → 世界系工具雅可比 ──┐
期望工具速度、关节限位、线性约束 ──────────┴→ DAQP → 各臂本拍关节速度
```

两条链对应不同的指令入口。将 QP 接到位置伺服时，上层可以用 `q_ref = q_meas + dt * dq_cmd` 生成下一拍位置参考，并负责跟踪与异常处理。对同一条臂，由上层模式管理决定本拍采用哪一路输出。

## 2. 构建与接入

### 2.1 现成环境

依赖已安装在本机共享目录 `C:\coding\env`，先在新终端激活一次：

```cmd
call C:\coding\env\env.cmd
```

激活后 `g++`（GCC 15.2）、`cmake`（4.5.1）、`ninja` 进入 PATH，并导出下表变量。

| 依赖 | CMake 变量 | 安装位置 |
| --- | --- | --- |
| Eigen 3.4.0 | `Eigen3_DIR` | `%ARM_EIGEN3_DIR%` |
| RBDL 3.4.0 | `RBDL_DIR`、`CUSTOM_RBDL_PATH` | `%ARM_RBDL_DIR%`、`%ARM_RBDL_PATH%` |
| Ruckig 0.19.6 | `ruckig_DIR` | `%ARM_RUCKIG_DIR%` |
| DAQP 0.9.1 | `daqp_DIR` | `%ARM_DAQP_DIR%` |
| ArmControl（已安装版） | `ArmControl_DIR` | `%ARM_ARMCONTROL_DIR%` |

`%ARM_PREFIX_PATH%` 已按 armcontrol、eigen、rbdl、ruckig、daqp 的顺序拼好，可直接用作 `CMAKE_PREFIX_PATH`。

### 2.2 从源码接入

把下面两行放在**调用方自己的 CMake 配置**中。`my_app` 指你的可执行目标名称，第二行放在该目标的 `add_executable()` 之后。

```cmake
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/third_party/ArmControl" "${CMAKE_CURRENT_BINARY_DIR}/armcontrol")
target_link_libraries(my_app PRIVATE arm_ctrl::core)
```

以本项目为例，在项目根目录配置调用方（`src` 里的目标）：

```cmd
cmake -S . -B build -G Ninja -DEigen3_DIR=%ARM_EIGEN3_DIR% -DRBDL_DIR=%ARM_RBDL_DIR% -DCUSTOM_RBDL_PATH=%ARM_RBDL_PATH% -Druckig_DIR=%ARM_RUCKIG_DIR% -Ddaqp_DIR=%ARM_DAQP_DIR%
```

### 2.3 使用已安装的静态库（推荐）

已安装版本包含 `lib/libarm_ctrl.a`、头文件 `include/arm_ctrl/` 和 CMake 包配置 `lib/cmake/ArmControl/`。调用方 CMake 使用以下两行：

```cmake
find_package(ArmControl 0.1 CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE arm_ctrl::core)
```

配置调用方时把各安装前缀告知 CMake。ArmControl 会继续查找 Eigen、RBDL、Ruckig 和 DAQP 四个依赖包：

```cmd
cmake -B build -G Ninja "-DCMAKE_PREFIX_PATH=%ARM_PREFIX_PATH%" -DCUSTOM_RBDL_PATH=%ARM_RBDL_PATH%
```

也可以单独指定 `-DArmControl_DIR=%ARM_ARMCONTROL_DIR%`。两种接入方式共用目标 `arm_ctrl::core`，调用方会继承公共头文件目录和链接依赖。

### 2.4 修改库源码后重新安装

在项目根目录构建 `third_party/ArmControl` 并覆盖安装到 env：

```cmd
cmake -S third_party/ArmControl -B build-armcontrol -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DEigen3_DIR=%ARM_EIGEN3_DIR% -DRBDL_DIR=%ARM_RBDL_DIR% -DCUSTOM_RBDL_PATH=%ARM_RBDL_PATH% -Druckig_DIR=%ARM_RUCKIG_DIR% -Ddaqp_DIR=%ARM_DAQP_DIR%
cmake --build build-armcontrol
cmake --install build-armcontrol --prefix C:\coding\env\prefixes\armcontrol
```

需要运行库自带单测时把 `-DBUILD_TESTING=ON` 加上，然后：

```cmd
ctest --test-dir build-armcontrol --output-on-failure
```

测试包含模型有限差分、重力与动力学、IK、Ruckig 插补、不同臂数下的 DAQP 约束与工作区复用；Windows MinGW x64 下另有堆分配计数测试（`library_calls_no_heap`）。当前环境下 8 项全部通过。

### 2.5 注意事项

使用任意一节的片段前，把该节指定的头文件加入自己的源文件。片段使用 `using namespace arm_ctrl;`。其中 `q_meas/dq_meas/ddq_meas` 均为 `JointVecFor<N>`，由当前仿真状态或控制器反馈提供。仅在算所需力矩时，`ddq_des` 可用上层给的关节加速度。

编译器需与静态库配套：当前安装版由 MinGW GCC 15.2 构建（w64devkit，静态链接运行库）。更换工具链时，在新构建目录重建静态库。依赖安装在其他位置时，给 CMake 配置命令追加对应的 `-D变量=路径`。

## 3. 公共类型、单位和坐标系

| 类型或字段 | 约定 |
| --- | --- |
| `JointVecFor<N>` | N 维关节向量，顺序为 J1 到 JN。代码索引为 `0..N-1` |
| `ArmJointVec<ArmCount, N>` | 同轴数的多臂向量，按各臂顺序排列，每臂 N 项 |
| `JointMotionStateFor<N>` | 三个 N 维向量 `q/dq/ddq`，单位分别为 rad、rad/s、rad/s² |
| `ArmStateFor<N>` | `q`、`dq` 均为 `JointVecFor<N>`，保存实测角度 [rad] 和角速度 [rad/s] |
| `Pose` | `Eigen::Isometry3d`。`T_world_tool` 将工具系坐标变到世界系 |
| `TwistVec` | `[vx, vy, vz, wx, wy, wz]`。单位分别为 m/s 和 rad/s |
| `WrenchVec` | 六维力和力矩向量，顺序为 `[Fx, Fy, Fz, Tx, Ty, Tz]`，单位分别为 N 和 N·m |
| `ToolJacobianFor<N>` | 6×N。上三行为线速度，下三行为角速度。用 `J * dq` 求工具点速度 |
| `PointJacobianFor<N>` | 3×N。用 `J_point * dq` 求连杆上某一点的世界系线速度 |
| `JointMatrixFor<N>` | N×N 关节空间矩阵。例如 `massMatrix()` 的返回类型 |
| `JointLimitsFor<N>` | N 个关节的位置、速度、加速度和 jerk 限位 |

下文的 `N` 是每条臂的编译期关节数。六轴旧名如 `RobotModel`、`ArmParams`、`JointVec`、`PositionController` 仍对应 `N=6`。七轴与八轴只需选择相应的 `For<N>` 类型，笛卡尔工具任务保持六维。

每条臂传入自己的底座外参 `base_pose_in_world`，其中 `xyz_m` 是世界系平移，`quat_wxyz` 的顺序是 **W、X、Y、Z**。`tool_pose_in_flange` 表示工具相对法兰的固定变换。若目标原本在底座系，先用 `T_world_base * T_base_target` 转到世界系，再传给 IK。

[公共类型](include/arm_ctrl/ctrl_types.hpp) · [模型参数](include/arm_ctrl/robot_params.hpp)

### 3.1 JointLimitsFor\<N\> 的字段

| 字段 | 类型 | 作用 |
| --- | --- | --- |
| `position_min`、`position_max` | `JointVecFor<N>` | 每轴位置下限、上限 [rad]。Ruckig 和 DAQP 均使用 |
| `max_velocity` | `JointVecFor<N>` | 每轴最大速度绝对值 [rad/s]。Ruckig 和 DAQP 均使用 |
| `max_acceleration` | `JointVecFor<N>` | 每轴最大加速度绝对值 [rad/s²]。Ruckig 使用 |
| `max_jerk` | `JointVecFor<N>` | 每轴最大加速度变化率绝对值 [rad/s³]。Ruckig 使用 |

字段默认初始化为零。创建控制器前，填入该控制器所需的各轴限位。

### 3.2 ArmParamsFor\<N\> 的字段

| 字段 | 类型 | 作用 |
| --- | --- | --- |
| `base_pose_in_world` | `PoseSpec` | 底座外参。平移 `xyz_m` 为 `std::array<double, 3>`，姿态 `quat_wxyz` 为 `std::array<double, 4>` |
| `tool_pose_in_flange` | `PoseSpec` | 工具相对法兰的平移和旋转，字段格式同上 |
| `gravity_world_m_s2` | `std::array<double, 3>` | 世界系重力加速度 [m/s²]，默认 `{0.0, 0.0, -9.81}` |
| `home_rad` | `std::array<double, N>` | 初始 Home 关节角 [rad] |
| `joints` | `std::array<JointSpec, N>` | 按 J1 到 JN 排列的关节与连杆参数 |
| `timestep_s` | `double` | 默认周期 [s]。创建 Ruckig 或 QP 时，仍需把实际周期传给相应构造函数 |
| `joint_armature_kg_m2` | `double` | 每轴附加惯量 [kg·m²]。与包含该项的仿真模型对照时，由调用方补入 |

默认 UR5e 可直接创建 `RobotModel model;`。自定义构型要在建立模型前填齐所有 `JointSpec`。每项的 `link_pose_at_zero` 给出关节零位时子连杆相对父连杆的变换。`axis_in_link` 在子连杆系表达。`link` 包含质量、质心、主惯量和主惯量轴的 WXYZ 四元数。`angle_limit_rad` 给出对称限位的正绝对值，`torque_limit_nm` 可保存额定力矩供上层使用。

```cpp
constexpr int N = 7;   // 8 轴时，用 8 和对应的关节参数。
ArmParamsFor<N> params;
params.joints = joint_specs;   // 已标定的 std::array<JointSpec, N>。
params.home_rad = home_angles; // std::array<double, N>，单位 rad。
params.base_pose_in_world = base_calibration;  // PoseSpec。
params.tool_pose_in_flange = tool_calibration;  // PoseSpec。
RobotModelFor<N> model(params);                // 初始化时构造一次。
```

## 4. RobotModelFor\<N\>｜从关节状态计算机械臂

包含 `arm_ctrl/robot_model.hpp`。每条臂持有一个模型实例，初始化后在同一线程调用。

| 方法 | 输入类型和作用 | 返回类型和作用 |
| --- | --- | --- |
| `RobotModelFor<N>(params)` | `const ArmParamsFor<N>& params` 提供连杆参数、底座和工具外参、重力、Home 与限位。六轴使用默认 UR5e 时可省略 | 构造 `RobotModelFor<N>`，建立 RBDL 模型并预分配工作区 |
| `~RobotModelFor<N>()` | 无 | 析构函数，释放模型和工作区 |
| `home() const` | 无 | `const JointVecFor<N>&`，模型的默认 Home 关节角，单位 rad |
| `angleLimits() const` | 无 | `const JointVecFor<N>&`，各轴对称关节限位的正绝对值 `L`，范围为 `[-L, +L]` |
| `kinematics(q) const` | `const JointVecFor<N>& q` 是这一拍的关节角，单位 rad | `ArmKinematicsFor<N>`，包含 N 个连杆的世界系位姿、工具世界系位姿及对应关节角 |
| `toolJacobian(kin) const` | `const ArmKinematicsFor<N>& kin` 为同一模型根据本拍关节角生成的缓存 | `ToolJacobianFor<N>`，6×N 世界系几何雅可比，乘 `dq` 得到工具点线速度和角速度 |
| `pointJacobian(kin, link_index, p_world) const` | `const ArmKinematicsFor<N>& kin` 是缓存，`int link_index` 是连杆下标 `0..N-1`，`const Eigen::Vector3d& p_world` 是该点的世界系位置，单位 m | `PointJacobianFor<N>`，3×N，乘 `dq` 得到该点的世界系线速度 |
| `gravity(kin) const` | `const ArmKinematicsFor<N>& kin` 提供当前关节姿态 | `JointVecFor<N>`，重力补偿向量 $G(q)$，单位 N·m |
| `velocityBias(kin, dq) const` | `const ArmKinematicsFor<N>& kin` 提供姿态，`const JointVecFor<N>& dq` 是当前角速度，单位 rad/s | `JointVecFor<N>`，科氏和离心力矩项 $C(q,\dot q)\dot q$，单位 N·m |
| `massMatrix(kin) const` | `const ArmKinematicsFor<N>& kin` 提供当前关节姿态 | `JointMatrixFor<N>`，刚体部分的关节空间质量矩阵 $M(q)$，单位 kg·m² |
| `inverseDynamics(kin, dq, ddq) const` | `const ArmKinematicsFor<N>& kin` 提供姿态，`const JointVecFor<N>& dq` 是角速度，`const JointVecFor<N>& ddq` 是要代入逆动力学的关节加速度，单位 rad/s² | `JointVecFor<N>`，刚体力矩 $M(q)\ddot q+C(q,\dot q)\dot q+G(q)$，单位 N·m |

每拍先算 `const auto kin = model.kinematics(q)`，后续函数复用**同一模型实例、同一拍**的缓存。用 `kin.T_world_tool.translation()` 读工具位置，用 `kin.T_world_tool.linear()` 读旋转。

`ArmKinematicsFor<N>::T_world_link` 是 `std::array<Pose, N>`，`T_world_tool` 是 `Pose`，`q` 是 `JointVecFor<N>`。`home()` 和 `angleLimits()` 返回的引用依附于模型实例，跨越实例生命周期时应复制数值。

```cpp
// 每拍使用第 3.2 节创建的 model。输入均为 JointVecFor<N>。
const ArmKinematicsFor<N> kin = model.kinematics(q_meas);
const Eigen::Vector3d tcp_m = kin.T_world_tool.translation();
const TwistVec tcp_twist = model.toolJacobian(kin) * dq_meas;
const JointVecFor<N> gravity_nm = model.gravity(kin);
const JointVecFor<N> torque_nm = model.inverseDynamics(kin, dq_meas, ddq_des);
```

任意点雅可比的第三个参数是**世界系位置**。例如，前臂某点在连杆局部系下是 `(0, 0, 0.10)` m，先算 `p_world = kin.T_world_link[2] * p_local`，再调用 `model.pointJacobian(kin, 2, p_world)`。此处选择下标 2 的子连杆。它之后的关节对此点的速度贡献为零。

```cpp
constexpr int forearm = 2;
const Eigen::Vector3d p_local(0.0, 0.0, 0.10);
const Eigen::Vector3d p_world = kin.T_world_link[forearm] * p_local;
const PointJacobianFor<N> J_point = model.pointJacobian(kin, forearm, p_world);
const Eigen::Vector3d v_point = J_point * dq_meas;  // m/s
```

调用方需要计入等效电机附加惯量时，在质量矩阵对角线上另加 `params.joint_armature_kg_m2`，在逆动力学力矩上另加 `params.joint_armature_kg_m2 * ddq`。UR5e 预设值是每轴 `0.1 kg·m²`。

## 5. 逆运动学｜从世界系工具目标得到关节角

包含 `arm_ctrl/inverse_kinematics.hpp` 和模型头文件。两个函数都以世界系工具位姿为目标。

| 函数 | 功能 | 返回类型 |
| --- | --- | --- |
| `inverseKinematics(model, target_world, q_init, q_result, mode, params)` | 只尝试一个初值，适合调试阻尼或迭代行为 | `IKStatus`，报告位姿求解状态 |
| `inverseKinematicsMultiStart(model, target_world, q_warm, q_current, q_result, rng, mode, params)` | 暖启动、必要时续算或随机重启。各成功出口均检查关节限位 | `IKStatus`，成功时可从 `q_result` 取得限位合规解 |

### 5.1 参数和输出引用

| 参数 | 类型 | 作用 |
| --- | --- | --- |
| `model` | `const RobotModelFor<N>&` | 提供本臂的 FK、雅可比和关节限位 |
| `target_world` | `const Pose&` | 世界系工具目标位姿，包含位置和朝向 |
| `q_init` | `const JointVecFor<N>&` | 单次求解的关节初值，单位 rad |
| `q_warm` | `const JointVecFor<N>&` | 多初值求解的优先初值，单位 rad |
| `q_current` | `const JointVecFor<N>&` | 多初值求解的当前实测关节角，用于随机候选的选解距离 |
| `q_result` | `JointVecFor<N>&` | **输出引用**。写入本次关节解，失败时留下可用于诊断的最后迭代结果 |
| `rng` | `std::mt19937&` | 多初值求解复用的随机数发生器，随机重启时会推进其状态 |
| `mode` | `IKMode` | 阻尼策略，默认 `IKMode::FixedDLS` |
| `params` | `const IKParamsFor<N>&` | 容差、阻尼和迭代预算，省略时用默认值 |

如果目标来自上层任务或外部测量，将收到的世界系位置和朝向填入 `Pose`。下面的 `px_m/py_m/pz_m` 是以米为单位的位置，`w/x/y/z` 是按 WXYZ 排列的四元数。先检查四元数有限且范数非零。

```cpp
Pose target_world = Pose::Identity();
target_world.translation() = Eigen::Vector3d(px_m, py_m, pz_m);
const Eigen::Quaterniond orientation(w, x, y, z);
target_world.linear() = orientation.normalized().toRotationMatrix();
```

```cpp
// rng 在上层初始化时创建一次。首次求解用实测关节角作暖启动。
std::mt19937 rng(42);
JointVecFor<N> q_goal;
const IKStatus status = inverseKinematicsMultiStart(
    model, target_world, q_meas, q_meas, q_goal, rng);
if (status == IKStatus::Converged) {
    // 将 q_goal 交给 Ruckig，或记为下一次的暖启动。
}
```

初次可以取 `q_warm = q_current`，连续求解时可以用上次成功解作暖启动，并传入本拍实测的 `q_current`。随机重启阶段以 `q_current` 为选解的距离基准。可长期复用 `std::mt19937`，离线复现时给它固定种子。

### 5.2 阻尼模式和 IKParamsFor\<N\>

`FixedDLS` 使用固定阻尼。`AdaptiveDLS` 按最小奇异值调整整组阻尼。`SelectiveDLS` 对各奇异方向分别调整阻尼。

| `IKParamsFor<N>` 字段 | 类型 | 默认值和作用 |
| --- | --- | --- |
| `pos_tol`、`rot_tol` | `double` | 位姿收敛容差分别为 `1e-4 m`、`1e-3 rad` |
| `rot_weight` | `double` | `0.3 m/rad`，调节位置误差和姿态误差的相对权重 |
| `fixed_lambda` | `double` | `0.02`，固定阻尼模式使用 |
| `max_step` | `double` | 单关节每次迭代最大增量 `0.2 rad` |
| `max_backtrack` | `int` | 每轮最多回溯 `10` 次 |
| `max_iter` | `int` | 单次尝试最多 `200` 轮 |
| `warm_recover_iter` | `int` | 暖启动耗尽迭代预算时，最多续算 `500` 轮 |
| `random_seeds` | `int` | 随机重启最多尝试 `8` 个初值 |
| `sigma_threshold`、`lambda_max` | `double` | 自适应与逐方向阻尼的阈值为 `0.05`、最大阻尼为 `0.03` |
| `select_weight` | `JointVecFor<N>` | 各轴默认全 1。选解时先将各轴差乘权重，再取平方和 |

仅在多初值返回 `Converged` 时采用 `q_result`，然后将它传给 Ruckig。单次 `inverseKinematics()` 的收敛条件是位姿容差，适合调试某个指定初值。

| 返回状态 | 含义 |
| --- | --- |
| `Converged` | 位姿达到容差。多初值接口还通过了关节限位检查 |
| `MaxIterations` | 当前尝试达到迭代预算 |
| `LineSearchFailed` | 当前初值下的回溯搜索未找到误差下降步 |
| `NumericalFailure` | 输入或求解异常，检查数据是否有限、目标旋转是否有效 |
| `JointLimitViolation` | 暖启动或续算得到位姿收敛的超限解，随机重启未找到合规替代解 |

一次求解可能经历多次尝试，适合作为上层规划或离线求解步骤。失败时的最后关节角用于诊断。

## 6. PositionControllerFor\<N\>｜生成下一拍关节参考

包含 `arm_ctrl/position_controller.hpp`。关节目标 `q_goal` 可以由上层直接给出，也可以取第 5 节的 IK 成功解。启动时用 `PositionControllerFor<N> position(dt, limits)` 初始化。`dt` 应与调用 `update()` 的实际周期一致。位置上下限必须有限且下限小于上限。最大速度、加速度、jerk 必须有限且大于零。配置无效时构造函数抛出 `std::invalid_argument`。

| 方法 | 输入类型和作用 | 返回类型和作用 |
| --- | --- | --- |
| `PositionControllerFor<N>(dt_s, limits)` | `double dt_s` 为调用周期，单位 s。 `const JointLimitsFor<N>& limits` 为各轴位置上下限和速度、加速度、jerk 限值 | 构造 `PositionControllerFor<N>`，准备插补器及内部输入输出 |
| `~PositionControllerFor<N>()` | 无 | 析构函数，释放插补器的内部状态 |
| `reset(current)` | `const JointMotionStateFor<N>& current` 提供初始位置、速度、加速度 | `bool`，`true` 表示初态可用，`false` 表示初态未通过校验 |
| `setTarget(q_target)` | `const JointVecFor<N>& q_target` 为目标关节角，单位 rad | `bool`，`true` 表示目标已登记，`false` 表示初态未就绪或目标超限等 |
| `update(output)` | `JointMotionStateFor<N>& output` 是调用方提供的**输出引用**。成功时填入下一拍参考，包括 `q/dq/ddq` | `PositionStepStatus`，表示插补在进行、已结束或失败。失败时保持调用者的 `output` |

`JointMotionStateFor<N>::q/dq/ddq` 都是 `JointVecFor<N>`，单位依次为 rad、rad/s、rad/s²。入口调用顺序如下。

1. 调用 `position.reset({q_meas, dq_meas, ddq_meas})` 同步初态。静止起步可填零速度和零加速度。运动中接管使用实测或估计量。
2. 调用 `position.setTarget(q_goal)` 设置终点，终点速度和加速度均为零。前两步都要检查布尔返回值。
3. 每拍调用 `position.update(ref)`。`ref.q/dq/ddq` 对应同一时刻，位置伺服可以使用 `ref.q`。
4. 改目标可再次调用 `setTarget()`，插补器会按当前位置、速度和加速度重新规划。需要重新对齐实测状态时再调用 `reset()`。

```cpp
// 初始化和下达新轨迹时执行。限值仅用于演示，实际用已配置的各轴限值。
JointLimitsFor<N> limits;
limits.position_min = -model.angleLimits();
limits.position_max = model.angleLimits();
limits.max_velocity.setConstant(1.0);
limits.max_acceleration.setConstant(2.0);
limits.max_jerk.setConstant(10.0);
PositionControllerFor<N> position(0.002, limits);
const bool trajectory_ready =
    position.reset({q_meas, dq_meas, ddq_meas}) && position.setTarget(q_goal);
```

```cpp
// 上层确认 trajectory_ready 后，每 2 ms 执行一次。
JointMotionStateFor<N> ref;
const PositionStepStatus step = position.update(ref);
if (step == PositionStepStatus::Working || step == PositionStepStatus::Finished) {
    // 使用 ref.q、ref.dq、ref.ddq。
}
```

| 返回状态 | 上层处理 |
| --- | --- |
| `Working` | 使用本拍的参考，下一拍继续推进 |
| `Finished` | 使用终点参考，结束本段或设置新目标 |
| `NotReady` | 先完成有效的 `reset()` |
| `PositionLimit` | 连续轨迹有越界位置，重新检查当前速度、终点和限位 |
| `SolverFailure` | 检查输入状态和限位，按上层异常策略处理 |

只在 `Working`、`Finished` 时使用本次输出。终点合法时，机械臂带着速度向边界移动仍可能在减速过程中越界。模块每次新规划后会检查整段连续轨迹的关节角极值，因此 `setTarget()` 成功后仍需检查 `update()` 的状态。

## 7. 速度 QP｜选择臂数和每臂轴数

包含 `arm_ctrl/safety_velocity_qp.hpp`。初始化时给定周期与各臂限位，工作区按该实例的布局一次性准备。两种类型都用 `::Input` 和 `::Result` 取得该配置的输入与结果类型。

| 布局 | 类型 | 限位和任务的排列方式 |
| --- | --- | --- |
| 单臂或多臂，所有臂轴数相同 | `MultiArmVelocityQP<ArmCount, MaxContacts, JointCount>` | `std::array`，用 `in.arms[i]` 访问 |
| 多臂，轴数可以不同 | `JointGroupVelocityQP<MaxContacts, JointCounts...>` | `std::tuple`，用 `std::get<i>(in.arms)` 访问 |

`MaxContacts` 是每拍可送入的约束行上限。相同轴数接口默认容量为 16、关节数为 6。容量为 `0` 时只处理关节速度和位置限位。两种类型的 QP 变量数均为**各臂关节数之和**，按任务顺序排列。同一程序可以构造不同布局的实例，均链接 `arm_ctrl::core`。

| 方法 | 输入类型和作用 | 返回类型和作用 |
| --- | --- | --- |
| 构造函数 `QP(dt_s, limits)` | `double dt_s` 是周期 [s]。`const QP::Limits& limits` 按臂给出 `JointLimitsFor<N>` | 构造相应 QP 实例，预分配 DAQP 工作区 |
| 析构函数 | 无 | 释放工作区 |
| `solve(input)` | `const QP::Input&`，含本拍各臂任务和有效约束行 | `QP::Result`，含状态、各臂速度、软约束违反量及 DAQP 原始返回码 |
| `QP::jointCount<I>()` | 编译期模板参数 `I` 为臂下标，从 0 开始 | `int`，第 I 臂的关节数 |
| `QP::jointOffset<I>()` | 编译期模板参数 `I` 为臂下标，从 0 开始 | `int`，第 I 臂在拼接向量或约束行中的起始下标 |

速度与位置边界同时满足 $|\dot q|\leq \dot q_{\max}$ 和 $q_{\min}\leq q+dt\,\dot q\leq q_{\max}$。周期或限位非法时构造函数抛出 `std::invalid_argument`。工作区初始化失败时抛出 `std::runtime_error`。

### 7.1 单臂接法

目标直接是关节角时，用 `PositionControllerFor<N>` 生成关节参考。目标是工具速度时，可以使用单臂 QP。下例用第 3.2 节的七轴 `model` 和第 6 节的七轴 `limits`。若后续要加入环境距离约束，将第二个模板参数从 0 改成所需容量。

```cpp
// 初始化一次。
using SingleArmQP = MultiArmVelocityQP<1, 0, 7>;
SingleArmQP qp(0.002, {limits});
```

```cpp
// 每拍调用，q_meas 是 JointVecFor<7>，v_tool 是世界系 TwistVec。
SingleArmQP::Input in{};
in.arms[0].q = q_meas;
in.arms[0].J = model.toolJacobian(model.kinematics(q_meas));
in.arms[0].desired_twist = v_tool;

const SingleArmQP::Result out = qp.solve(in);
if (out.status == VelocityQPStatus::Solved) {
    const JointVecFor<7> dq_cmd = out.dq;
    // 把 dq_cmd 交给上层指令接口。
}
```

### 7.2 相同轴数的双臂和三臂

每条臂各自持有模型，使用各自的实测关节角计算工具雅可比。联立求解时，把所有任务放到同一个 QP。

| 场景 | 构造求解器 | 输出轴数 |
| --- | --- | --- |
| 两条七轴臂 | `MultiArmVelocityQP<2, 16, 7> qp(dt, {limits0, limits1});` | 14 |
| 三条八轴臂 | `MultiArmVelocityQP<3, 32, 8> qp(dt, {limits0, limits1, limits2});` | 24 |
| 旧双臂六轴 | `SafetyVelocityQP qp(dt, {limits0, limits1});` | 12 |

同轴数模式下用循环填写 `in.arms[i].q`、`in.arms[i].J` 和 `in.arms[i].desired_twist`。若每条臂都是 N 轴，用 `out.dq.segment<N>(i * N)` 取第 i 条臂的结果。旧名 `DualArmQPInput`、`VelocityQPResult` 仍对应双臂六轴。

### 7.3 不同轴数的多臂

下例让 6、7、8 轴三条机械臂共同求解。`limits6/7/8` 是各臂自己的 `JointLimitsFor<6/7/8>`。

```cpp
// 初始化一次，约束容量为 32。
using MixedQP = JointGroupVelocityQP<32, 6, 7, 8>;
MixedQP qp(0.002, {limits6, limits7, limits8});
```

```cpp
// 每拍填写。q6/q7/q8 使用相应轴数的 JointVecFor。
// J6/J7/J8 由各自模型对本拍状态计算，v6/v7/v8 为世界系 TwistVec。
MixedQP::Input in{};
std::get<0>(in.arms) = {q6, J6, v6};
std::get<1>(in.arms) = {q7, J7, v7};
std::get<2>(in.arms) = {q8, J8, v8};
```

三条臂分别占 `0..5`、`6..12`、`13..20`，结果总长为 21。接下来可选地填约束，然后调用 `solve()`。配置改变后，用 `jointOffset<I>()` 自动跟随各臂的起始索引。

### 7.4 输入和线性约束

| 输入字段 | 类型 | 作用 |
| --- | --- | --- |
| `arms` | 同轴数为 `std::array<ArmVelocityTaskFor<N>, ArmCount>`，混合轴数为各 `ArmVelocityTaskFor<N>` 的 `std::tuple` | 本拍各臂任务，按构造时的限位顺序排列 |
| 各臂的 `q` | `JointVecFor<N>` | 当前关节角 [rad] |
| 各臂的 `J` | `ToolJacobianFor<N>` | 本拍的 6×N 世界系工具雅可比 |
| 各臂的 `desired_twist` | `TwistVec` | 该臂期望工具速度，顺序为世界系线速度和角速度 |
| 各臂的 `locked`、`known_dq` | `bool`、`JointVecFor<N>` | 锁定后速度固定为 `known_dq` [rad/s]，静止时填零 |
| `contacts[j].row` | `JointVecFor<TotalJoints>` | 一行约束的系数，按各臂的实际轴数分段 |
| `contacts[j].lower_bound` | `double` | 该行下限，求解时满足 `row.dot(dq) >= lower_bound` |
| `contacts[j].soft` | `bool` | `true` 表示允许带代价的违反，`false` 表示硬约束 |
| `contact_count` | `std::size_t` | 本拍有效行数，无约束时为 0，当前示例最大为 32 |

下面的人工约束要求第 3 条臂 J1 的速度减去第 1 条臂 J1 的速度至少为 `0.10 rad/s`。

```cpp
in.contact_count = 1;
auto& c = in.contacts[0];
c.row.setZero();
c.row[MixedQP::jointOffset<0>()] = -1.0;
c.row[MixedQP::jointOffset<2>()] = 1.0;
c.lower_bound = 0.10;
c.soft = false;
```

用于距离约束时，设世界系单位法向 $n$ 从 B 指向 A，A 点在第 a 臂、B 点在第 b 臂。分别计算 $n^T J_{p,A}$ 和 $-n^T J_{p,B}$，累加到对应臂的系数段。点雅可比分别为 3×各臂轴数。静态障碍物的速度贡献为零。若使用 $\dot d\geq-\alpha(d-d_{\min})$ 限速，将右侧填入 `lower_bound`，单位为 m/s。距离、法向和安全间距由调用方提供。

### 7.5 求解与处理结果

```cpp
const auto out = qp.solve(in);
if (out.status == VelocityQPStatus::Solved) {
    const JointVecFor<6> dq6 = out.dq.segment<6>(MixedQP::jointOffset<0>());
    const JointVecFor<7> dq7 = out.dq.segment<7>(MixedQP::jointOffset<1>());
    const JointVecFor<8> dq8 = out.dq.segment<8>(MixedQP::jointOffset<2>());
}
```

| 返回结构字段 | 类型 | 作用 |
| --- | --- | --- |
| `status` | `VelocityQPStatus` | 封装层返回状态，作为是否采用本拍输出的依据 |
| `dq` | `JointVecFor<TotalJoints>` | 按任务顺序排列的各臂关节速度 [rad/s] |
| `max_soft_violation` | `double` | 本拍各软行实际违反量的最大值，单位由约束行决定 |
| `solver_code` | `int` | DAQP 原始返回码，输入校验阶段退出时可能仍为 0 |

| 返回状态 | 含义与处理 |
| --- | --- |
| `Solved` | 硬约束和软约束均在检查容差内，上层可采用该速度 |
| `SoftConstraintViolated` | 得到候选速度。读取 `max_soft_violation`，由上层决定是否采用 |
| `Infeasible` | 当前硬约束冲突，或锁定速度超出本拍可行区间 |
| `InvalidInput` | 数据非有限或约束数超过容量等，先修正输入 |
| `SolverFailure` | 求解或输出复核失败，用 `solver_code` 辅助诊断 |

## 8. 关节参考与力矩辅助函数

包含 `arm_ctrl/joint_demo.hpp`。这两个函数可分别用于生成演示参考和计算关节力矩。[关节演示接口](include/arm_ctrl/joint_demo.hpp)

| 函数 | 输入类型和作用 | 返回类型和作用 |
| --- | --- | --- |
| `demoReference(home, time_s)` | `const JointVecFor<N>& home` 为参考中点 [rad]，`double time_s` 为演示时间 [s] | `JointReferenceFor<N>`。字段 `q` 和 `dq` 均为 `JointVecFor<N>`。只有 J2 做正弦摆动，其余轴保持 Home |
| `demoTorque(ref, state, gravity_nm)` | `const JointReferenceFor<N>& ref` 为参考关节角和角速度。`const ArmStateFor<N>& state` 为实测 `q/dq`。`const JointVecFor<N>& gravity_nm` 为当前姿态的重力补偿力矩 [N·m] | `JointVecFor<N>`，N 轴关节 PD 加重力补偿的原始计算力矩 [N·m]。调用方按所用控制接口和设备限值处理 |

```cpp
const ArmStateFor<N> state{q_meas, dq_meas};
const JointReferenceFor<N> ref = demoReference(model.home(), time_s);
const JointVecFor<N> gravity_nm = model.gravity(model.kinematics(state.q));
const JointVecFor<N> tau_nm = demoTorque(ref, state, gravity_nm);
```

## 9. 常见问题与排查

| 现象 | 首先核对 |
| --- | --- |
| `cmake`/`ninja`/`g++` 找不到 | 是否执行过 `call C:\coding\env\env.cmd` |
| CMake 找不到 RBDL 或 Ruckig | 配置目录是否含对应包的 CMake 配置文件。RBDL 还需使用正确的 `CUSTOM_RBDL_PATH` |
| 已经能包含头文件，链接仍报未定义符号 | 自己的目标是否使用 `target_link_libraries(... PRIVATE arm_ctrl::core)`，编译器是否与当前静态库配套（MinGW GCC 15.2） |
| VS Code 里 clangd 报错、无法跳转 | 先构建一次生成 `build/compile_commands.json`，`.clangd` 指向该目录；改动后重启 clangd |
| 工具位置偏了固定距离或方向 | 检查底座外参、工具相对法兰的偏置，以及目标使用的坐标系 |
| 点雅可比算出的方向不符合预期 | 检查连杆索引是否从 0 开始，输入点是否已乘对应的 `T_world_link` 得到世界系位置 |
| Ruckig `reset()` 或 `setTarget()` 返回 `false` | 检查关节角范围、初始速度和加速度、终点，以及是否填写了正的速度、加速度和 jerk 限值 |
| 目标关节角合法，Ruckig 仍返回 `PositionLimit` | 检查当前速度方向和离边界的距离，整段连续轨迹含减速及重规划阶段 |
| DAQP 返回 `Infeasible` | 检查 `q + dt*dq` 的可行空间、锁定速度是否超限、硬约束的法向和符号 |
| DAQP 返回候选速度且有软约束违反 | 读 `max_soft_violation`，核对相关约束的单位，并按上层策略处置 |
| IK 返回收敛，实际工具位姿仍有偏差 | 用相同模型将 `q_result` 再做一次 FK，分别对照位置、姿态，以及实际工具外参与关节跟踪误差 |

库本身的构建、测试和安装命令见 [README](README.md) 与本文第 2 节。接到总线时，由应用层负责周期调度、状态同步、异常处置和最终指令下发。