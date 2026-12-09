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
- [10. BoxQPIKFor\<N\>｜盒约束 QP 逆运动学](#10-boxqpikfornn盒约束-qp-逆运动学)
- [11. 柔顺控制扩展｜摩擦、关节导纳、力矩观测与回拉](#11-柔顺控制扩展摩擦关节导纳力矩观测与回拉)
- [12. 上层监督｜模式交接、漂移冻结与命令门控](#12-上层监督模式交接漂移冻结与命令门控)

## 1. 按手里的输入选择模块

| 已有输入 | 模块 | 输出 |
| --- | --- | --- |
| 当前关节角 `q`、关节速度 `dq`、所需关节加速度 `ddq` | [RobotModel](include/arm_ctrl/model/robot_model.hpp)，使用 RBDL | 工具和连杆的世界系位姿、雅可比、重力与刚体逆动力学 |
| 目标工具位姿 | [inverseKinematicsMultiStart](include/arm_ctrl/kinematics/inverse_kinematics.hpp) | 满足位姿容差和关节限位的关节目标，或失败状态 |
| 目标工具位姿，且要求解全程不越关节限位 | [BoxQPIK](include/arm_ctrl/kinematics/box_qp_ik.hpp)，使用 DAQP | 限位内必然可行的关节角，或失败状态 |
| 关节速度、电流与模型力矩 | [ExternalTorqueObserver](include/arm_ctrl/control/external_torque_observer.hpp) | 去偏并过软死区的外力矩估计 [N·m] |
| 逐轴外力矩 | [JointAdmittanceController](include/arm_ctrl/control/joint_admittance_controller.hpp) | 关节位置与平均速度参考 |
| 目标位姿与可行参考位姿 | [AdmittanceController](include/arm_ctrl/control/admittance_controller.hpp) 的 `updateWithFeedback()` | 回拉修正后的目标位姿与旋量 |
| 关节速度与摩擦参数 | [SmoothFriction](include/arm_ctrl/control/smooth_friction.hpp) | 平滑库仑+黏性前馈力矩 [N·m] |
| 目标参数与变化率 | [ParameterRamp](include/arm_ctrl/control/parameter_ramp.hpp) | 按速率限推进并复验的生效参数 |
| 速度 QP 结果与制动能力 | [QPCommandGate](include/arm_ctrl/supervision/qp_command_gate.hpp) | `Track` / `Brake` / `Protect` 决策与参考 |
| 两种控制模式与实测状态 | [ModeTransition](include/arm_ctrl/supervision/mode_transition.hpp) | 平滑混合后的关节总力矩 |
| 当前 `q/dq/ddq` 和目标关节角 | [PositionController](include/arm_ctrl/control/position_controller.hpp)，使用 Ruckig | 下一拍关节位置、速度、加速度参考 |
| 各臂关节角、工具雅可比、期望工具速度、线性约束 | [MultiArmVelocityQP](include/arm_ctrl/control/safety_velocity_qp.hpp)，使用 DAQP | 各臂关节速度和求解状态 |
| 仿真时间和实测关节状态 | [joint_demo](include/arm_ctrl/demo/joint_demo.hpp) | J2 正弦参考、关节 PD 加重力补偿的力矩 |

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

[公共类型](include/arm_ctrl/ctrl_types.hpp) · [模型参数](include/arm_ctrl/model/robot_params.hpp)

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

包含 `arm_ctrl/model/robot_model.hpp`。`RobotModelFor<N>` 是一条 N 轴转动关节串联臂的**运动学与刚体动力学模型**，职责可以概括为一句话：

> **输入这一拍的关节角 `q`（以及可选的 `dq`、`ddq`），输出机械臂在这一拍的位置、姿态、雅可比和各项力矩。**

它不做控制、不保存历史、不读硬件：同样的输入永远得到同样的输出。所以初始化时构造一个实例，之后在控制循环里反复查询即可。每条臂各用一个实例。

`N` 是编译期关节数。六轴直接使用默认 UR5e 预设；七轴、八轴或自己标定的构型在构造前填好 `ArmParamsFor<N>`（字段见 3.2）。下文的 `q`、`dq`、`ddq` 都是 `JointVecFor<N>`（Eigen 列向量，下标 0 对应 J1），单位依次为 rad、rad/s、rad/s²。

### 4.1 它算什么：输入 → 输出速查

| 你关心的问题 | 调用 | 得到 |
| --- | --- | --- |
| 各连杆和工具现在在哪、朝哪 | `kinematics(q)` | 世界系位姿 `T_world_link[]`、`T_world_tool` |
| 关节转多快时工具点动多快 | `toolJacobian(kin)` | 6×N 世界系雅可比，`v = J * dq` |
| 连杆上某个点动多快 | `pointJacobian(kin, i, p_world)` | 3×N 世界系点雅可比 |
| 要多大力量才能托住当前姿态 | `gravity(kin)` | 重力补偿力矩 `G(q)` [N·m] |
| 运动中的科氏/离心力矩 | `velocityBias(kin, dq)` | `C(q,dq)dq` [N·m] |
| 机械臂的惯性有多大 | `massMatrix(kin)` | `M(q)`，N×N [kg·m²] |
| 按期望加速度需要多少关节力矩 | `inverseDynamics(kin, dq, ddq)` | `τ = M ddq + C dq + G` [N·m] |

所有位姿、速度、力都在**世界系**表达，模型内部已经乘过底座外参。若你的目标或测量在底座系，先换算到世界系（见第 3 节）。长度单位 m，力矩 N·m。

### 4.2 接口总览

先看完整签名，后面逐项解释：

```cpp
template <int N>
class RobotModelFor {
public:
    using Params = ArmParamsFor<N>;         // 构造参数
    using Vector = JointVecFor<N>;          // N×1 关节列向量
    using Matrix = JointMatrixFor<N>;       // N×N 关节矩阵
    using Kinematics = ArmKinematicsFor<N>; // 位姿缓存

    explicit RobotModelFor(const Params& params = Params{});

    const Vector& home() const;             // Home 关节角 [rad]
    const Vector& angleLimits() const;      // 对称限位幅值 L，范围 [-L, +L]

    Kinematics kinematics(const Vector& q) const;
    ToolJacobianFor<N> toolJacobian(const Kinematics& kin) const;
    PointJacobianFor<N> pointJacobian(const Kinematics& kin, int link_index,
                                      const Eigen::Vector3d& p_world) const;
    Vector gravity(const Kinematics& kin) const;
    Vector velocityBias(const Kinematics& kin, const Vector& dq) const;
    Matrix massMatrix(const Kinematics& kin) const;
    Vector inverseDynamics(const Kinematics& kin, const Vector& dq, const Vector& ddq) const;
};

using RobotModel = RobotModelFor<6>;  // 六轴旧名
```

所有查询函数都是 `const`，返回定长 Eigen 类型（按值返回，可直接赋给 `auto`）。构造完成后查询接口不进行堆分配：库的 `library_calls_no_heap` 测试在 6/7/8 轴下连续调用 `kinematics/toolJacobian/gravity/massMatrix/pointJacobian` 1000 拍，拦截到的堆分配为 0，因此可以放在实时控制线程里。

### 4.3 构造

**六轴默认 UR5e**：直接默认构造，不需要任何参数。

```cpp
#include "arm_ctrl/model/robot_model.hpp"
using namespace arm_ctrl;

constexpr int N = 6;
RobotModelFor<N> model;   // 内部加载 UR5e 的连杆、质量、底座外参和工具外参
```

**其他轴数或自己标定的臂**：构造前填 `ArmParamsFor<N>`，至少需要 `joints` 和 `home_rad`；底座、工具、重力按实际情况填。

```cpp
constexpr int N = 7;
ArmParamsFor<N> params;
params.joints = joint_specs;                    // std::array<JointSpec, N>，J1..JN
params.home_rad = home_angles;                  // 每个轴一个 [rad]
params.base_pose_in_world = base_calibration;   // 底座在世界系中的位姿
params.tool_pose_in_flange = tool_calibration;  // 工具相对法兰的位姿
RobotModelFor<N> model(params);                 // 参数在构造时拷贝进模型
```

**从 URDF 导入**（本项目的七轴双臂就是这样用的，详见 4.8）：

```cpp
#include <arm_ctrl/io/urdf_model.hpp>
const auto imported = arm_ctrl::urdf::importUrdfModel<7>(path, "base_link", "left_eef");
const arm_ctrl::RobotModelFor<7> model(imported.params);
```

导入时如果 URDF 缺少 `<inertial>`，对应连杆的质量和惯性会被填零，`gravity/massMatrix/inverseDynamics` 对该连杆没有贡献。导入结果里的 `imported.lower_rad[i]/upper_rad[i]` 保留了 URDF 的原始（可能不对称）限位；`model.angleLimits()` 只能表示对称限位，检查实际角度范围时用前者。

### 4.4 关键概念：`kin` 是这一拍的位姿缓存

`kinematics(q)` 返回的 `ArmKinematicsFor<N>` 是一个纯数据快照，包含三个字段：

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `T_world_link[i]` | `Pose`（即 `Eigen::Isometry3d`） | 第 i+1 个关节所驱动的连杆在世界系中的位姿，下标 0 对应 J1 之后的连杆 |
| `T_world_tool` | `Pose` | 工具点在世界系中的位姿（含底座外参和工具外参） |
| `q` | `JointVecFor<N>` | 生成该缓存时用的关节角 |

其它函数（`toolJacobian`、`gravity`、`massMatrix`、`inverseDynamics` 等）**不重新读关节角，只读 `kin` 中保存的 `q` 和位姿**。因此：

- 每一拍先用最新的 `q_meas` 调一次 `kinematics()`，再把同一个 `kin` 传给所有下游函数，避免重复正运动学。
- 关节角变了就必须重新生成 `kin`；把上一拍的 `kin` 传进去，得到的就是上一拍的结果。
- `kin` 是普通值类型，可以拷贝、存成员变量或传 lambda，没有悬空指针问题。

```cpp
const auto kin = model.kinematics(q_meas);            // 本拍只算一次
Eigen::Vector3d p_tool = kin.T_world_tool.translation();  // 工具位置 [m]
Eigen::Matrix3d R_tool = kin.T_world_tool.linear();       // 工具姿态（旋转矩阵）
```

### 4.5 各函数详解

#### 4.5.1 `kinematics(q)`：正运动学

- **输入**：`q`，N 维关节角 [rad]，顺序 J1..JN。
- **输出**：上一节的 `ArmKinematicsFor<N>`。
- **用途**：一切需要位姿的计算的第一步。算工具是否到达目标、给 IK 提供初值、给 QP 算雅可比，都从这里开始。

`T_world_tool` 是“工具点”的位姿，工具相对最后一个连杆的固定变换由 `params.tool_pose_in_flange` 决定。如果要的是最后一个连杆本身的位姿（UR5e 预设即法兰 `wrist_3_link`），用 `kin.T_world_link[N-1]`；要连杆上其他固定点，用 `kin.T_world_link[N-1] * T_link_point`。

#### 4.5.2 `toolJacobian(kin)`：工具雅可比

- **输入**：本拍 `kin`。
- **输出**：`ToolJacobianFor<N>`，6×N 世界系几何雅可比。上三行对应线速度，下三行对应角速度。
- **用途**：
  - 速度映射：`TwistVec v = J * dq`，得到工具点的世界系线速度 [m/s] 和角速度 [rad/s]。
  - 静力映射：`tau = J^T * wrench`，把作用在工具点、世界系表达的六维力/力矩换算成关节力矩。
  - 速度级控制/QP（第 7 节）的输入。

```cpp
const ToolJacobianFor<N> J = model.toolJacobian(kin);
const TwistVec v_tool = J * dq_meas;   // [vx vy vz wx wy wz]
```

它是**几何雅可比**，不是欧拉角姿态的导数；做速度映射、力映射和迭代 IK 都是正确的。

#### 4.5.3 `pointJacobian(kin, link_index, p_world)`：连杆上某点的线速度

- **输入**：
  - `kin`：本拍缓存；
  - `link_index`：连杆下标，范围 `0..N-1`，对应 J1 之后的第 1 个连杆到 JN 之后的第 N 个连杆；
  - `p_world`：该点在**世界系**中的位置 [m]。如果手里是连杆局部坐标 `p_local`，先做 `p_world = kin.T_world_link[link_index] * p_local`。
- **输出**：`PointJacobianFor<N>`，3×N 矩阵，`v_point = J_point * dq` 给出该点的世界系线速度 [m/s]。
- **用途**：距离/碰撞约束（见 7.4 节）、任意连杆点的速度限幅。

该点固定在该连杆上，所以下标大于 `link_index` 的关节（更靠末端的关节）对它没有速度贡献，对应列全为零。

```cpp
constexpr int forearm = 2;                       // 第 3 个连杆
const Eigen::Vector3d p_local(0.0, 0.0, 0.10);   // 连杆局部坐标 [m]
const Eigen::Vector3d p_world = kin.T_world_link[forearm] * p_local;
const PointJacobianFor<N> Jp = model.pointJacobian(kin, forearm, p_world);
const Eigen::Vector3d v_point = Jp * dq_meas;    // 世界系线速度 [m/s]
```

#### 4.5.4 `gravity(kin)`：重力项

- **输入**：本拍 `kin`。
- **输出**：`JointVecFor<N>`，重力项 `G(q)` [N·m]。
- **用途**：重力补偿。位置保持时给 `tau = G`；PD 控制常用 `tau = G + Kp(q_ref - q) + Kd(dq_ref - dq)`。

它由每个连杆的质量、质心、姿态和 `params.gravity_world_m_s2` 共同决定。UR5e 预设的质量来自 Menagerie 模型；自定义臂必须把 `JointSpec::link` 填对，否则补偿量是错的。

#### 4.5.5 `velocityBias(kin, dq)`：科氏/离心项

- **输入**：本拍 `kin`、当前关节速度 `dq` [rad/s]。
- **输出**：`C(q,dq)dq` [N·m]。
- **用途**：高速运动时的速度相关力矩补偿；低速时可以忽略。

实现上等于 `inverseDynamics(kin, dq, 0) - gravity(kin)`。`dq` 必须是当前这一拍的速度。

#### 4.5.6 `massMatrix(kin)`：质量矩阵

- **输入**：本拍 `kin`。
- **输出**：`JointMatrixFor<N>`，N×N 对称正定矩阵 `M(q)` [kg·m²]。
- **用途**：
  - 由力矩反解加速度：`ddq = M.ldlt().solve(tau - C_dq - G)`；
  - 阻抗控制、计算力矩控制、动力学仿真。

只包含刚体部分，不含电机转子惯量。UR5e 预设的每轴等效附加惯量是 `params.joint_armature_kg_m2`（0.1 kg·m²），需要时自己补：`M.diagonal().array() += armature;`，同时逆动力学力矩补 `armature * ddq`。

#### 4.5.7 `inverseDynamics(kin, dq, ddq)`：逆动力学

- **输入**：本拍 `kin`、当前 `dq` [rad/s]、期望关节加速度 `ddq` [rad/s²]。
- **输出**：刚体所需关节力矩 `τ = M(q)ddq + C(q,dq)dq + G(q)` [N·m]。
- **用途**：计算力矩控制、动力学仿真、验证动力学一致性。

注意它只含**刚体模型**：不含摩擦、电机惯量、外部负载。带负载或摩擦时由上层补。`ddq` 传零且 `dq` 也传零时，结果就是 `G`。

### 4.6 完整使用流程

初始化阶段，只执行一次：

```cpp
#include "arm_ctrl/model/robot_model.hpp"
using namespace arm_ctrl;

constexpr int N = 6;
RobotModelFor<N> model;      // 构造：加载参数、建立内部模型，不要放进控制循环
JointLimitsFor<N> limits;    // 给 Ruckig/QP 用（第 6、7 节）
limits.position_min = -model.angleLimits();
limits.position_max =  model.angleLimits();
```

控制循环，每拍执行（UR5e 预设周期 0.002 s）：

```cpp
// 1) 取本拍状态
const JointVecFor<N> q_meas = ...;   // 硬件反馈 [rad]
const JointVecFor<N> dq_meas = ...;  // 硬件反馈 [rad/s]
const JointVecFor<N> ddq_des = ...;  // 期望关节加速度 [rad/s²]

// 2) 生成位姿缓存（本拍只算一次）
const auto kin = model.kinematics(q_meas);

// 3) 按需取量
const Eigen::Vector3d p_tool = kin.T_world_tool.translation();  // 工具位置 [m]
const ToolJacobianFor<N> J = model.toolJacobian(kin);           // 6×N
const TwistVec v_tool = J * dq_meas;                            // 工具速度
const JointVecFor<N> G = model.gravity(kin);                    // 重力补偿 [N·m]
const JointVecFor<N> C_dq = model.velocityBias(kin, dq_meas);   // 科氏/离心 [N·m]
const JointMatrixFor<N> M = model.massMatrix(kin);              // [kg·m²]

// 4) 计算力矩（示例：逆动力学 + PD）
const JointVecFor<N> q_des = ...;
const JointVecFor<N> dq_des = JointVecFor<N>::Zero();
const JointVecFor<N> tau = model.inverseDynamics(kin, dq_meas, ddq_des)
                          + 60.0 * (q_des - q_meas)
                          + 6.0  * (dq_des - dq_meas);
```

如果要由力矩正算加速度，用质量矩阵解线性方程：

```cpp
// tau_applied 是实际施加的关节力矩 [N·m]。
const JointVecFor<N> ddq = M.ldlt().solve(tau_applied - C_dq - G);
```

### 4.7 常见错误

| 现象 | 原因与处理 |
| --- | --- |
| 工具位置差一个固定方向或距离 | `base_pose_in_world` 或 `tool_pose_in_flange` 没配对；所有输出都在世界系 |
| 改了 `q` 但结果不变 | 忘了重新调用 `kinematics()`，或把旧的 `kin` 传给了下游函数 |
| 点雅可比结果为零或方向不对 | `p_world` 传成了局部坐标；先用 `kin.T_world_link[i] * p_local` 变换 |
| 点雅可比断言失败或越界 | `link_index` 从 0 开始，最大 `N-1` |
| 重力补偿恒为零 | 自定义参数的连杆质量/质心没填，或用了 URDF 导入的运动学参数（惯性和质量为零） |
| 力矩与真机对不上 | 没补电机附加惯量：`M.diagonal() += armature`、`tau += armature * ddq`；或忽略了摩擦和负载 |
| 角度限位与 URDF 不一致 | `angleLimits()` 只返回对称幅值；URDF 的非对称限位在 `imported.lower_rad/upper_rad` 里 |
| 多线程偶发错误结果 | 一个 `RobotModelFor` 实例只由一条线程使用，每条臂/每个线程各建一个 |
| 控制循环抖动或初始化卡顿 | 模型构造放在初始化阶段，不要每拍构造 `RobotModelFor` |
| 返回引用失效 | `home()`、`angleLimits()` 的引用绑定在模型实例上，模型销毁后需改用拷贝的数值 |

### 4.8 URDF 导入与模型头文件导出（可选组件 `arm_ctrl::urdf`）

URDF 解析不属于 core：它作为可选组件编译，依赖 TinyXML2；core-only 工程不会链接它。CMake 打开方式：

```cmake
set(ARM_CTRL_BUILD_URDF ON)
add_subdirectory(third_party/ArmControl ...)
target_link_libraries(my_app PRIVATE arm_ctrl::urdf)  # 需要解析 URDF 时
```

**运行时导入**：适合上位机/仿真，初始化时读一次文件。

```cpp
#include <arm_ctrl/io/urdf_model.hpp>

// 先探测轴数，再选对应的编译期模板。
const auto info = arm_ctrl::urdf::inspectUrdfChain(path, "base_link", "tool0");
if (info.joint_count != 7) { /* 报错或选择其他模板 */ }

auto data = arm_ctrl::urdf::importUrdfModel<7>(path, "base_link", "tool0");
arm_ctrl::RobotModelFor<7> model(data.params);
```

`RobotModelData<N>` 的字段：

| 字段 | 含义 |
| --- | --- |
| `params` | `ArmParamsFor<N>`，直接传给 `RobotModelFor<N>` |
| `joint_names` | J1..JN 名称，仅作标记；`params.joints[i].name` 保持 `nullptr` |
| `lower_rad`、`upper_rad` | URDF 原始非对称位置限位 [rad]；continuous 为 ±inf |
| `effort_nm`、`velocity_rad_s` | URDF 力/速度上限；未提供时为 0 |

**编译进下位机**：用 `urdf_to_header` 把模型导出为只依赖 `arm_ctrl/model/model_data.hpp` 的 C++ 头文件，运行时不再需要 URDF 或 TinyXML2。

```bash
urdf_to_header --urdf robot.urdf --base base_link --tip tool0 --dof 7 \
               --out generated/robot_model.hpp \
               --namespace robot_model --symbol robot
```

生成文件用法：

```cpp
#include "generated/robot_model.hpp"
const arm_ctrl::RobotModelFor<7> model(robot_model::robot().params);
```

- 生成的函数返回 `const RobotModelData<N>&`，数据在首次调用时静态初始化一次。
- 下位机只需 `target_link_libraries(... PRIVATE arm_ctrl::core)`，不需要 TinyXML2。
- URDF 改动后要重新运行 `urdf_to_header`（本仓库可用 `cmake --build build --target regenerate_school_models`）。
- 导出器会校验数据合法性；非法质量、惯性、限位或命名会在生成阶段报错。

## 5. 逆运动学｜从世界系工具目标得到关节角

包含 `arm_ctrl/kinematics/inverse_kinematics.hpp` 和模型头文件。

**作用**：给定一个**世界系工具目标位姿**（位置 + 朝向）和一个关节初值，求出一组让工具到达该位姿的关节角。

这是数值迭代解法（阻尼最小二乘 + 回溯搜索），不是解析解，因此：

- 目标在可达范围内，但初值不好时可能收敛慢或不收敛；
- 单初值接口**不检查关节限位**，多初值接口会检查；
- IK 只算角度，不产生运动。得到的 `q_goal` 通常再交给第 6 节的 `PositionControllerFor<N>` 做限速插补，或由上层检查后直接作为关节目标。

两个函数的分工：

| 函数 | 适用场景 | 检查关节限位 |
| --- | --- | --- |
| `inverseKinematics(...)` | 调试某个固定初值、离线验证、研究阻尼行为 | 否 |
| `inverseKinematicsMultiStart(...)` | 实际任务：暖启动 + 必要时随机重启 | 是 |

### 5.1 快速上手

```cpp
#include "arm_ctrl/kinematics/inverse_kinematics.hpp"
using namespace arm_ctrl;

// 1) 目标：世界系工具位姿
Pose target = Pose::Identity();
target.translation() = Eigen::Vector3d(px_m, py_m, pz_m);   // [m]
target.linear() = Eigen::Quaterniond(w, x, y, z)            // 四元数按 WXYZ
                      .normalized().toRotationMatrix();

// 2) rng 在初始化阶段创建一次，之后一直复用
std::mt19937 rng(42);

// 3) 每拍求解。q_last 是上次成功解，q_meas 是本拍实测角
JointVecFor<N> q_goal;
const IKStatus status = inverseKinematicsMultiStart(
    model, target, q_last, q_meas, q_goal, rng);
if (status == IKStatus::Converged) {
    q_last = q_goal;   // 下次的暖启动
    // 交给 PositionControllerFor 或上层关节接口
}
```

`q_last` 第一次运行时可初始化为 `model.home()` 或 `q_meas`。**不要**在 `status != Converged` 时使用 `q_goal` 作为目标。

### 5.2 参数逐个说明

| 参数 | 类型 | 作用 |
| --- | --- | --- |
| `model` | `const RobotModelFor<N>&` | 提供本臂的 FK、雅可比和关节限位（多初值用） |
| `target_world` | `const Pose&` | 世界系工具目标位姿。含工具外参，即第 4 节的 `T_world_tool` 对应的位姿 |
| `q_init` | `const JointVecFor<N>&` | 单次求解的关节初值 [rad] |
| `q_warm` | `const JointVecFor<N>&` | 多初值求解的优先初值 [rad]，通常用上次成功解 |
| `q_current` | `const JointVecFor<N>&` | 多初值求解的当前实测关节角 [rad]。只用于在多个随机解中挑“离当前姿态最近”的一个 |
| `q_result` | `JointVecFor<N>&` | **输出引用**。成功时写解；失败时留下可用于诊断的最后迭代值 |
| `rng` | `std::mt19937&` | 随机数发生器。只有进入随机重启阶段才会推进状态；可长期复用，固定种子可复现 |
| `mode` | `IKMode` | 阻尼策略，默认 `IKMode::FixedDLS`（见 5.4） |
| `params` | `const IKParamsFor<N>&` | 容差、阻尼和迭代预算，省略时用默认值（见 5.5） |

如果目标来自上层任务或外部测量，需要自己填入 `Pose`。`px_m/py_m/pz_m` 是米制位置，`w/x/y/z` 是按 **WXYZ** 排列的四元数。使用前检查四元数有限且范数非零。

```cpp
Pose target_world = Pose::Identity();
target_world.translation() = Eigen::Vector3d(px_m, py_m, pz_m);
const Eigen::Quaterniond orientation(w, x, y, z);
if (!std::isfinite(orientation.norm()) || orientation.norm() == 0.0) {
    // 数据非法，直接报错，不要传给 IK
}
target_world.linear() = orientation.normalized().toRotationMatrix();
```

注意 `target_world` 是**世界系**工具位姿。若目标来自底座系（比如相机或任务规划给出的 `T_base_target`），先换算：`T_world_target = T_world_base * T_base_target`，其中 `T_world_base` 由 `params.base_pose_in_world` 构造。

### 5.3 两个函数内部各自怎么跑

**单初值 `inverseKinematics()`**：

1. 把 `q_result` 置为 `q_init`；输入非有限时直接返回 `NumericalFailure`。
2. 循环最多 `max_iter` 轮：算 FK 和位姿误差；位置、姿态都小于容差则返回 `Converged`。
3. 否则算雅可比，用当前阻尼模式求关节增量；单轴增量超过 `max_step` 时整体缩放。
4. 回溯搜索：最多 `max_backtrack` 次减半步长，只接受“加权误差平方和下降”的步；都不行则返回 `LineSearchFailed`。
5. 循环耗尽仍未达容差则返回 `MaxIterations`。

**多初值 `inverseKinematicsMultiStart()`**：

1. 先用 `q_warm` 调一次单初值求解，迭代预算为 `max_iter`。
2. 若返回 `MaxIterations`，用当前 `q_result` 作初值，把预算放宽到 `warm_recover_iter` 再试一次。
3. 若以上得到 `Converged` 且所有轴都在 `[-angleLimits, +angleLimits]` 内，直接返回 `Converged`。若位姿收敛但超限，记为 `JointLimitViolation`，继续第 4 步。
4. 随机重启：在 `[-angleLimits[i], +angleLimits[i]]` 内均匀采样 `random_seeds` 个初值，每个都用 `max_iter` 预算求解。只接受“位姿收敛且限位合规”的解。
5. 多个随机解都成功时，选 `(q - q_current)` 按 `select_weight` 加权后平方和最小的一个，避免关节大范围重排。找到则返回 `Converged`；全失败则返回前面暖启动尝试的状态。

因此随机重启只在暖启动失败时发生；正常跟踪时每拍通常只花一次求解。`q_current` 不会影响能否求解，只影响多个可行解之间的挑选。

### 5.4 三种阻尼模式怎么选

阻尼最小二乘（DLS）的作用：当机械臂接近奇异位形时，雅可比接近降秩，直接求逆会让关节增量爆炸；加一个阻尼项 `λ` 可以把增量压住。三种模式只是选 `λ` 的方式不同。

| 模式 | 阻尼方式 | 适用场景 |
| --- | --- | --- |
| `FixedDLS` | 固定 `λ = fixed_lambda`，解 `Δq = Jᵀ(JJᵀ + λ²I)⁻¹e` | 默认。稳定、可预测，绝大多数跟踪任务够用 |
| `AdaptiveDLS` | 用最小奇异值 `σ_min` 算一个统一阻尼：`σ_min ≥ sigma_threshold` 时 `λ=0`，否则按 `λ = lambda_max(1-(σ_min/σ_threshold)²)` 增大 | 工作空间接近奇异区、固定阻尼收敛慢时 |
| `SelectiveDLS` | 对每个奇异方向分别按该方向奇异值算阻尼 | 自由度多、希望在奇异方向上只减速、其他方向保持跟踪时 |

每轮迭代还有两道保护：`max_step` 限制单轴最大增量 [rad]；回溯搜索把步长对半减，直到误差下降或达到 `max_backtrack`。

### 5.5 `IKParamsFor<N>` 字段

| 字段 | 默认值 | 作用 |
| --- | --- | --- |
| `pos_tol` | `1e-4` m | 位置收敛容差 |
| `rot_tol` | `1e-3` rad | 姿态收敛容差（约 0.057°） |
| `rot_weight` | `0.3` | 姿态误差在代价函数中的权重。增大更重视姿态，减小更重视位置 |
| `fixed_lambda` | `0.02` | `FixedDLS` 的阻尼。增大更稳但更慢，减小更快但奇异附近易震荡 |
| `sigma_threshold` | `0.05` | 自适应/逐方向阻尼的启动阈值：奇异值低于它才开始加阻尼 |
| `lambda_max` | `0.03` | 自适应/逐方向阻尼的上限 |
| `max_step` | `0.2` rad | 单轴每轮最大关节增量，防止一步跳太远 |
| `max_backtrack` | `10` | 每轮最多回溯次数 |
| `max_iter` | `200` | 单次尝试的最大迭代轮数 |
| `warm_recover_iter` | `500` | 暖启动迭代耗尽后的续算预算 |
| `random_seeds` | `8` | 随机重启的初值个数 |
| `select_weight` | 全 1 | 多解选解时各轴的权重，先乘轴差再取平方和 |

一般先用默认值；只有出现“收敛慢”“奇异附近抖动”“多解跳变”时再调。跟踪任务建议每拍都用上一次的成功解作暖启动，这样通常几轮内收敛。

### 5.6 返回状态与处理

| 状态 | 含义 | 上层处理 |
| --- | --- | --- |
| `Converged` | 位姿达到 `pos_tol`、`rot_tol`。多初值接口还通过了关节限位检查 | 采用 `q_result`；记作下次暖启动 |
| `MaxIterations` | 当前尝试用完迭代预算仍未达容差 | 多初值会自动续算/随机重启；单初值可增大 `max_iter` 或换初值 |
| `LineSearchFailed` | 回溯搜索找不到误差下降的步，通常卡在局部极小或奇异附近 | 换初值、改用自适应阻尼，或检查目标是否可达 |
| `NumericalFailure` | 输入含非有限值，或线性求解/SVD 失败 | 检查 `q_init`、目标四元数、模型参数 |
| `JointLimitViolation` | 候选解位姿收敛但超出关节限位，且随机重启未找到合规解 | 拒绝该解；检查目标是否在限位内可达，或调整 `select_weight`/初值 |

只有 `Converged` 才代表“位姿达标且（多初值下）限位合规”。单初值接口的 `Converged` 仍需调用方自己检查 `model.angleLimits()`。

### 5.7 常见错误

| 现象 | 原因与处理 |
| --- | --- |
| 目标看起来对，IK 始终不收敛 | 目标写成了底座系；乘以 `T_world_base` 转到世界系 |
| 姿态完全不对，位置正常 | 四元数顺序用了 XYZW；本项目统一 WXYZ |
| IK 收敛但真机工具偏 | 工具外参 `tool_pose_in_flange` 与真机不一致；用第 4 节 FK 复核 |
| 偶尔跳到完全不同的构型 | 随机重启选到了另一组解；检查 `q_current` 是否传入实测值，必要时给 `select_weight` 加权 |
| 多初值返回 `JointLimitViolation` | 目标只能靠超限构型到达；检查目标可行性或 URDF 实际限位 |
| 每拍都随机重启、耗时抖动 | 暖启动失败；用上一拍成功解作 `q_warm`，并确认目标连续变化 |
| 使用失败时的 `q_goal` 导致飞车 | 只处理 `Converged`；失败时保持上一拍目标或停机 |
| 七轴臂单次 IK 返回 `Converged` 但关节超限 | 单初值接口不检查限位；换 `inverseKinematicsMultiStart` 或自行检查 |

### 5.8 差分 IK｜从期望末端旋量到关节速度

包含 `arm_ctrl/kinematics/differential_ik.hpp`。

**作用**：给定参考关节角 `q_ref`、期望世界系工具旋量 `desired_twist_world`，可选目标位姿，一步求出本拍关节速度 `dq`。它不做迭代、不积分、不检查关节限位，适合 500 Hz/1 kHz 的导纳、视觉伺服和速度级控制。完整 IK 求“到哪”，差分 IK 求“下一拍怎么动”。

#### 5.8.1 快速上手

```cpp
#include "arm_ctrl/kinematics/differential_ik.hpp"
using namespace arm_ctrl;

const auto kin = model.kinematics(q_ref);   // q_ref 是参考状态，不是实测角
TwistVec v_cmd = admittance_twist;           // 世界系 [m/s; rad/s]
JointVecFor<7> dq;

const auto status = differentialIK(model, q_ref, v_cmd, dq);
if (status == DifferentialIKStatus::Solved) {
    // 需要限位/自碰撞时先过 MultiArmVelocityQP；不要直接积分未约束的 dq
    q_ref += dq * dt;
}
```

带目标位姿误差反馈：

```cpp
Pose target_world = ...;
TwistVec pose_error;
DifferentialIKParams params;
params.pose_gain = 30.0;   // 1/s，0 表示只用速度前馈

differentialIK(model, q_ref, v_cmd, target_world, dq, params, &pose_error);
```

#### 5.8.2 参数

| 字段 | 默认值 | 含义 |
| --- | ---: | --- |
| `lambda` | `0.02` | DLS 阻尼 λ，无量纲，须 > 0。越大越稳、跟踪越软 |
| `rot_weight` | `0.3` | 角速度行相对线速度行的权重 [m/rad]，须 > 0 |
| `pose_gain` | `30.0` | 目标位姿误差反馈增益 [1/s]，须 >= 0；0 表示只用速度前馈 |
| `sigma_threshold` | `0.05` | 近奇异诊断阈值（最小奇异值），须 >= 0 |
| `compute_sigma_min` | `false` | 是否计算最小奇异值（额外一次 6×6 特征分解） |

零空间姿态项用按轴数实例化的 `DifferentialIKPostureFor<N>` 单独配置，默认关闭：

| 字段 | 默认值 | 含义 |
| --- | ---: | --- |
| `target` | 全零 | 姿态目标关节角 [rad] |
| `gain` | `0.0` | 零空间姿态增益 [1/s]，须 >= 0；0 表示整项关闭 |

#### 5.8.3 输入与输出

| 参数 | 方向 | 含义 |
| --- | --- | --- |
| `model` | 输入 | 机械臂运动学模型 |
| `q_ref` | 输入 | 参考关节角 [rad]，不是实测角 |
| `desired_twist_world` | 输入 | 期望世界系工具旋量 `[vx vy vz wx wy wz]`，单位 m/s、rad/s |
| `target_pose_world` | 输入（可选重载） | 目标世界系工具位姿；误差反馈加到速度前馈上 |
| `posture` | 输入（可选） | 零空间姿态项配置；`gain` 为 0 时关闭 |
| `dq_out` | 输出 | 关节速度 [rad/s]；入口清零，失败保持零，成功写解 |
| `pose_error_out` | 输出（可选） | 未加权六维位姿误差 `[m; rad]`；入口清零，失败保持零 |
| `diagnostics_out` | 输出（可选） | `sigma_min`、`near_singular`、`posture_active`；入口清零，失败保持零 |

内部计算只有一次参考点 FK、一次工具雅可比和一次 6×6 LDLT：`dq = Jᵀ(JJᵀ + λ²I)⁻¹(V_d + K_e·e)`。旋转行和旋转速度乘同一 `rot_weight`，保证平移/转动量纲一致。

#### 5.8.4 零空间姿态项与奇异诊断

冗余臂（如 7 轴）上，纯最小范数解会让零空间缓慢漂移。打开姿态项后，本拍速度额外叠加 `(I − JᵀA⁻¹J)·gain·(q_posture − q)`，只改变零空间分量，不改变笛卡尔任务：

```cpp
DifferentialIKParams params;
params.compute_sigma_min = true;      // 打开奇异诊断
DifferentialIKPostureFor<7> posture;
posture.target = q_home;              // 目标构型 [rad]
posture.gain = 2.0;                   // [1/s]

DifferentialIKDiagnostics diag;
differentialIK(model, q_ref, v_cmd, dq, params, nullptr, posture, &diag);
if (diag.near_singular) { /* 降低速度指令或改走带约束 QP */ }
```

诊断里的 `sigma_min` 来自 `JJᵀ` 的最小特征值开方；`near_singular` 只是提示，真正的安全约束仍由速度 QP 或调用方限幅负责。

#### 5.8.5 状态码

| 状态 | 含义 | 处理 |
| --- | --- | --- |
| `Solved` | 求解成功，`dq_out` 有效 | 可积分；需要安全约束时先过 QP |
| `InvalidInput` | `q`/旋量/位姿含非有限值，或参数越界 | 检查输入；输出已清零 |
| `NumericalFailure` | LDLT 分解失败或解非有限 | 保持上一拍安全状态或受控停止 |

#### 5.8.6 与速度 QP 的关系

`MultiArmVelocityQP` 的目标函数本身就是带约束的差分 IK：

```text
min ||J·dq − V_cmd||² + ε||dq||²
s.t. 关节位置/速度/加速度约束 + 调用方线性约束（含自碰撞行）
```

所以需要关节限位、自碰撞或双臂协调时，不需要“先 differentialIK 再 QP”：直接把 `V_cmd` 填进 `ArmVelocityTaskFor::desired_twist` 调用 QP 即可。`differentialIK()` 适合不带约束的快速路径、诊断和预览。注意 QP 的 `ε` 是 `1e-4`，与 `lambda=0.02`（λ²=4e-4）不完全等价；两条路径的手感/奇异行为可能略有差异。

#### 5.8.7 常见错误

| 现象 | 原因与处理 |
| --- | --- |
| 参考轨迹回退/跳变 | 用实测 `q` 每拍重算差分 IK；应传持续积分的 `q_ref` |
| 机械臂朝限位冲 | 差分 IK 不检查限位；必须过 QP 或调用方限幅 |
| 近奇异时关节速度很大 | 增大 `lambda`，或改用带约束 QP；不要直接下发未约束速度 |
| 目标很近但速度很猛 | `pose_gain` 过大；降低增益或在 QP 中限速 |
| 失败后仍沿用上一拍速度 | 本接口失败时 `dq_out` 已清零；调用方仍须检查状态 |
| 姿态误差在 180° 附近方向不连续 | 轴角表示在 π 附近轴不唯一；避免直接跨 π 反馈，或分段规划 |

## 6. PositionControllerFor\<N\>｜生成下一拍关节参考

包含 `arm_ctrl/control/position_controller.hpp`。

**作用**：给定当前关节状态 `q/dq/ddq` 和终点关节角 `q_goal`，每一拍输出一个满足**速度、加速度、jerk 限值**的下一拍关节参考 `q/dq/ddq`。插补算法用 Ruckig 在线轨迹生成（OTG），不是简单的直线插值；它会规划整段平滑加减速轨迹。

它同样不控制硬件、不读反馈：当前状态由调用方每拍通过 `reset()` 或内部推进提供，输出只是一个参考。每条臂一个实例，每拍调用一次 `update()`。

### 6.1 快速上手

```cpp
#include "arm_ctrl/control/position_controller.hpp"
using namespace arm_ctrl;

constexpr double dt = 0.002;   // 必须与调用 update() 的实际周期一致

// 1) 限位：五个字段都要填，不能留默认零值
JointLimitsFor<N> limits;
limits.position_min = -model.angleLimits();   // [rad]
limits.position_max =  model.angleLimits();
limits.max_velocity.setConstant(1.0);         // [rad/s]
limits.max_acceleration.setConstant(2.0);     // [rad/s²]
limits.max_jerk.setConstant(10.0);            // [rad/s³]

// 2) 初始化时构造一次
PositionControllerFor<N> position(dt, limits);

// 3) 同步当前状态并设置目标
const bool ready = position.reset({q_meas, dq_meas, ddq_meas}) &&
                   position.setTarget(q_goal);
```

```cpp
// 4) 每拍调用
JointMotionStateFor<N> ref;
const PositionStepStatus step = position.update(ref);
if (step == PositionStepStatus::Working || step == PositionStepStatus::Finished) {
    // ref.q / ref.dq / ref.ddq 是同一时刻的参考，位置伺服通常用 ref.q
}
```

`q_goal` 可以来自第 5 节 IK 的成功解，也可以由上层直接给出。目标速度和目标加速度固定为零，即“到点停稳”。

### 6.2 构造与限位校验

`PositionControllerFor<N>(dt_s, limits)` 会检查：

- `dt_s` 有限且大于 0；
- `position_min/max` 有限，且每个轴 `min < max`；
- `max_velocity`、`max_acceleration`、`max_jerk` 有限且每个轴都大于 0。

任一条件不满足就抛 `std::invalid_argument`。`JointLimitsFor<N>` 的所有字段默认初始化为零，**忘记填速度/加速度/jerk 限值会直接在构造时抛异常**。

另一条容易忽略的规则：`dt` 必须与真实调用周期一致。构造时 `0.002`、实际每 4 ms 调一次 `update()`，轨迹时间轴就被拉伸了一倍，速度和加速度都会超限。

### 6.3 方法说明

| 方法 | 输入 | 输出/返回 | 说明 |
| --- | --- | --- | --- |
| `PositionControllerFor<N>(dt_s, limits)` | 周期 [s]，各轴限位 | 构造实例 | 配置非法时抛 `std::invalid_argument` |
| `reset(current)` | `const JointMotionStateFor<N>&`，当前 `q/dq/ddq` | `bool`，初态是否可用 | 同步插补器初态，并把内部目标暂时设为当前状态 |
| `setTarget(q_target)` | `const JointVecFor<N>&`，目标关节角 [rad] | `bool`，目标是否登记成功 | 只登记终点；轨迹在下一拍 `update()` 里规划 |
| `update(output)` | 输出引用 `JointMotionStateFor<N>&` | `PositionStepStatus` | 成功时写入下一拍 `q/dq/ddq`；失败时不改 `output` |

`reset()` 返回 `false` 的常见原因：`q` 超出位置上下限、`dq` 或 `ddq` 含非有限值，或速度/加速度本身超出限值（Ruckig 会校验初态）。`setTarget()` 返回 `false` 的原因：还没成功 `reset()`，或目标超出位置上下限。

### 6.4 正确调用顺序

1. 构造控制器（初始化阶段一次）。
2. `reset({q_meas, dq_meas, ddq_meas})`：把插补器对齐到当前状态。静止起步时 `dq/ddq` 可填零；运动中接管时用实测或估计值。
3. `setTarget(q_goal)`：登记终点。第 2、3 步都检查返回值。
4. 每拍 `update(ref)`：`ref` 依次给出这一拍的位置、速度、加速度参考。
5. 中途换目标：直接再调 `setTarget()`，控制器会从当前内部状态重新规划。
6. 需要重新对齐实测状态（比如切换控制模式、发生跟踪偏差）：再调一次 `reset()`。

```cpp
// 换目标，不需要重新 reset
if (new_goal_valid) {
    position.setTarget(q_goal_new);
}
```

### 6.5 返回状态与处理

| 状态 | 含义 | 上层处理 |
| --- | --- | --- |
| `Working` | 轨迹进行中 | 使用本拍输出，下一拍继续 `update()` |
| `Finished` | 已到达终点并停稳 | 使用本拍输出；结束本段、保持位置或设置新目标 |
| `NotReady` | `reset()` 未成功或从未调用 | 先完成有效的 `reset()`，本拍不要使用输出 |
| `PositionLimit` | 新规划的整段轨迹会越过位置限位 | 检查当前速度和离边界距离；先减速或换目标，本拍不要使用输出 |
| `SolverFailure` | 插补器求解失败 | 按上层异常策略处理，通常保持上一拍安全参考或停机 |

`PositionLimit` 是一种真实场景：目标本身合法，但机械臂带着速度朝边界运动，减速过程仍可能越界。控制器每次新规划后会检查整段连续轨迹的关节角极值，因此 `setTarget()` 成功不代表 `update()` 一定成功。

### 6.6 常见错误

| 现象 | 原因与处理 |
| --- | --- |
| 构造函数抛 `std::invalid_argument` | 限位没填（默认全零），或 `dt` 非法；五个字段都要填正数，且 `min < max` |
| `reset()` 总是 `false` | 当前 `q` 超出位置限位，或 `dq/ddq` 非有限、超限 |
| `setTarget()` 总是 `false` | 没有先成功 `reset()`，或目标超限 |
| `update()` 返回 `NotReady` | 同上，先检查 `reset()` 返回值 |
| 实际速度/加速度超限 | `dt` 与真实调用周期不一致；构造用的 `dt` 必须等于控制周期 |
| 运行中偶发 `PositionLimit` | 高速冲向边界，减速段越界；提前减速、缩小目标步长或扩大限位 |
| 失败后继续用 `ref` 导致指令跳变 | 只有 `Working`、`Finished` 时输出有效；失败时保持上一拍安全值 |
| 多臂不同步启动 | 各臂都先完成 `reset()` 和 `setTarget()`，再在同一拍开始 `update()` |

## 7. 速度 QP｜选择臂数和每臂轴数

包含 `arm_ctrl/control/safety_velocity_qp.hpp`，求解器为 DAQP。

**作用**：在**速度层**为一条或多条臂选择关节速度 `dq`，使各臂工具速度尽量接近期望值，同时满足：

- 每轴速度限位 `|dq_j| ≤ max_velocity_j`；
- 位置限位 `q_min ≤ q + dt·dq ≤ q_max`（预测下一拍不越界）；
- 调用方给出的任意线性约束（如两臂相对速度、距离变化率）。

它是 QP（二次规划）：目标函数是“工具速度跟踪误差的平方和”，约束都是线性的。

QP 输出的是**速度**，不是位置。接位置伺服时要由上层积分：

```cpp
q_ref = q_meas + dt * dq_cmd;   // 再交给位置环或 PositionController
```

### 7.1 两种求解器布局

初始化时给定周期与各臂限位，工作区按该实例的布局一次性准备。两种类型都用 `::Input` 和 `::Result` 取得该配置的输入与结果类型。

| 布局 | 类型 | 限位和任务的排列方式 |
| --- | --- | --- |
| 单臂或多臂，所有臂轴数相同 | `MultiArmVelocityQP<ArmCount, MaxContacts, JointCount>` | `std::array`，用 `in.arms[i]` 访问 |
| 多臂，轴数可以不同 | `JointGroupVelocityQP<MaxContacts, JointCounts...>` | `std::tuple`，用 `std::get<i>(in.arms)` 访问 |

模板参数含义：

- `ArmCount`：臂数；`JointCount`：每条臂的轴数（默认 6）。
- `MaxContacts`：每拍可送入的约束行上限。`0` 表示只做速度/位置限位，不接额外约束；同轴数接口默认容量 16。
- `JointCounts...`：混合布局下按臂顺序写各臂轴数，例如 `JointGroupVelocityQP<32, 6, 7, 8>`。

两种布局的 QP 变量数都是**各臂关节数之和**，按任务顺序拼接；`Result::dq` 的长度与之一致。初始化后布局固定，`Input`、`Result` 和所有矩阵尺寸都是编译期常量。同一程序可以构造多个不同布局的实例。

### 7.2 它到底在优化什么

对每条臂 `i`，求解器最小化：

$$
\sum_i \| J_i \dot q_i - v_i^{\text{desired}} \|^2 + \varepsilon \| \dot q \|^2
$$

其中 `J_i` 是该臂工具雅可比，`v_i^desired` 是期望工具速度，`ε = 1e-4` 是防止关节速度无谓增大的正则项。

约束：

- 每个关节：`max(-v_max, (q_min - q)/dt) ≤ dq ≤ min(v_max, (q_max - q)/dt)`；
- 每个有效约束行：`row · dq ≥ lower_bound`，硬约束必须满足，软约束允许带代价违反。

各臂的二次项互不耦合；多臂联立的意义在于**共享线性约束**（比如两臂相对距离）。如果没有额外约束，把多条臂放进同一个 QP 与分别求解等价。

### 7.3 单臂接法

```cpp
// 初始化一次。第二个模板参数是约束容量，0 表示不接额外约束。
using SingleArmQP = MultiArmVelocityQP<1, 0, 7>;
SingleArmQP qp(0.002, {limits});
```

```cpp
// 每拍调用。q_meas 是 JointVecFor<7>，v_tool 是世界系 TwistVec。
SingleArmQP::Input in{};
in.arms[0].q = q_meas;
in.arms[0].J = model.toolJacobian(model.kinematics(q_meas));
in.arms[0].desired_twist = v_tool;

const SingleArmQP::Result out = qp.solve(in);
if (out.status == VelocityQPStatus::Solved) {
    const JointVecFor<7> dq_cmd = out.dq;
    // 上层：q_ref = q_meas + 0.002 * dq_cmd，或交给速度指令接口。
}
```

### 7.4 相同轴数的双臂和三臂

每条臂各自持有模型，用各自的实测关节角计算工具雅可比，然后放进同一个 QP。

| 场景 | 构造求解器 | 输出轴数 |
| --- | --- | --- |
| 两条七轴臂 | `MultiArmVelocityQP<2, 16, 7> qp(dt, {limits0, limits1});` | 14 |
| 三条八轴臂 | `MultiArmVelocityQP<3, 32, 8> qp(dt, {limits0, limits1, limits2});` | 24 |
| 旧双臂六轴 | `SafetyVelocityQP qp(dt, {limits0, limits1});` | 12 |

```cpp
MultiArmVelocityQP<2, 16, 7> qp(0.002, {limits_left, limits_right});
MultiArmVelocityQP<2, 16, 7>::Input in{};

in.arms[0].q = q_left;
in.arms[0].J = model_left.toolJacobian(model_left.kinematics(q_left));
in.arms[0].desired_twist = v_left;

in.arms[1].q = q_right;
in.arms[1].J = model_right.toolJacobian(model_right.kinematics(q_right));
in.arms[1].desired_twist = v_right;

const auto out = qp.solve(in);
const JointVecFor<7> dq_left  = out.dq.segment<7>(0);
const JointVecFor<7> dq_right = out.dq.segment<7>(7);
```

旧名 `DualArmQPInput`、`VelocityQPResult` 仍对应双臂六轴。

### 7.5 不同轴数的多臂

下例让 6、7、8 轴三条机械臂共同求解。`limits6/7/8` 是各臂自己的 `JointLimitsFor<6/7/8>`。

```cpp
using MixedQP = JointGroupVelocityQP<32, 6, 7, 8>;   // 约束容量 32
MixedQP qp(0.002, {limits6, limits7, limits8});
```

```cpp
// 每拍填写。J6/J7/J8 由各自模型对当拍 q 计算，v6/v7/v8 为世界系 TwistVec。
MixedQP::Input in{};
std::get<0>(in.arms) = {q6, J6, v6};
std::get<1>(in.arms) = {q7, J7, v7};
std::get<2>(in.arms) = {q8, J8, v8};
```

三条臂分别占 `0..5`、`6..12`、`13..20`，结果总长为 21。不要手写偏移量，统一用编译期接口：

```cpp
constexpr int n0 = MixedQP::jointCount<0>();   // 6
constexpr int o0 = MixedQP::jointOffset<0>();  // 0
constexpr int o1 = MixedQP::jointOffset<1>();  // 6
constexpr int o2 = MixedQP::jointOffset<2>();  // 13
```

### 7.6 输入字段

| 输入字段 | 类型 | 作用 |
| --- | --- | --- |
| `arms` | 同轴数为 `std::array<ArmVelocityTaskFor<N>, ArmCount>`，混合轴数为 `std::tuple<ArmVelocityTaskFor<各轴数>...>` | 本拍各臂任务，顺序与构造时的 `limits` 一致 |
| 各臂的 `q` | `JointVecFor<N>` | 当前关节角 [rad]，必须是本拍实测值 |
| 各臂的 `J` | `ToolJacobianFor<N>` | 本拍的 6×N 世界系工具雅可比 |
| 各臂的 `desired_twist` | `TwistVec` | 期望工具速度 `[vx vy vz wx wy wz]`，世界系，m/s 与 rad/s |
| 各臂的 `locked` | `bool` | `true` 表示该臂所有关节速度锁死为 `known_dq`，通常用于抱闸、手动模式或另一控制器接管 |
| 各臂的 `known_dq` | `JointVecFor<N>` | 锁定时实际速度 [rad/s]；`locked = false` 时忽略 |
| `contacts[j].row` | `JointVecFor<TotalJoints>` | 一行约束的系数，按各臂轴数分段，用 `jointOffset<I>()` 定位 |
| `contacts[j].lower_bound` | `double` | 该行下限，满足 `row·dq ≥ lower_bound`。单位由约束本身决定 |
| `contacts[j].soft` | `bool` | `false` 硬约束；`true` 软约束，允许带代价违反。结构体默认 `true`，需要硬约束时显式设 `false` |
| `contact_count` | `std::size_t` | 本拍有效约束行数，`0` 表示无额外约束，不能超过 `MaxContacts` |

约束只有**下限**。要表达 `row·dq ≤ b`，把 `row` 取负，`lower_bound` 填 `-b`。

### 7.7 线性约束的构造

**人工速度约束示例**：要求第 3 条臂 J1 的速度减去第 1 条臂 J1 的速度至少 `0.10 rad/s`。

```cpp
in.contact_count = 1;
auto& c = in.contacts[0];
c.row.setZero();
c.row[MixedQP::jointOffset<0>()] = -1.0;   // 第 1 臂 J1
c.row[MixedQP::jointOffset<2>()] = 1.0;    // 第 3 臂 J1
c.lower_bound = 0.10;
c.soft = false;
```

**两臂距离约束**：设世界系单位法向 `n` 从 B 指向 A，A、B 分别是两条臂上的点，距离为 `d`，安全距离为 `d_min`。要求距离变化率 `ḋ = n·(v_A - v_B) ≥ -α(d - d_min)`（即接近速度不超过 `α(d - d_min)`）：

```cpp
// pA、pB：世界系点。A 在第 0 条臂、B 在第 1 条臂。
constexpr int NA = MixedQP::jointCount<0>();
constexpr int NB = MixedQP::jointCount<1>();
const Eigen::Vector3d n = (pA - pB).normalized();
const auto JA = modelA.pointJacobian(kinA, linkA, pA);   // 3×NA
const auto JB = modelB.pointJacobian(kinB, linkB, pB);   // 3×NB

in.contact_count = 1;
auto& c = in.contacts[0];
c.row.setZero();
c.row.template segment<NA>(MixedQP::jointOffset<0>()) =  JA.transpose() * n;
c.row.template segment<NB>(MixedQP::jointOffset<1>()) = -JB.transpose() * n;
c.lower_bound = -alpha * (d - d_min);   // [m/s]
c.soft = false;
```

静态障碍物的速度贡献为零，只填运动臂对应的系数段。距离、法向、安全间距和 `α` 都由上层感知/规划模块提供。

### 7.8 求解与处理结果

```cpp
const auto out = qp.solve(in);
if (out.status == VelocityQPStatus::Solved) {
    const JointVecFor<6> dq6 = out.dq.segment<6>(MixedQP::jointOffset<0>());
    const JointVecFor<7> dq7 = out.dq.segment<7>(MixedQP::jointOffset<1>());
    const JointVecFor<8> dq8 = out.dq.segment<8>(MixedQP::jointOffset<2>());
}
```

| 结果字段 | 类型 | 作用 |
| --- | --- | --- |
| `status` | `VelocityQPStatus` | 是否采用本拍输出的依据 |
| `dq` | `JointVecFor<TotalJoints>` | 按任务顺序拼接的各臂关节速度 [rad/s]。任何失败状态下都不要直接使用 |
| `max_soft_violation` | `double` | 本拍各软约束行违反量的最大值，单位随约束行；硬约束违反不会出现在这里 |
| `solver_code` | `int` | DAQP 原始返回码。输入校验阶段退出时可能仍为 0 |

| 返回状态 | 含义与处理 |
| --- | --- |
| `Solved` | 硬约束全部满足，软约束违反量 ≤ `2e-6`。可以采用 `dq` |
| `SoftConstraintViolated` | 得到候选速度，但有软约束超出容差。读 `max_soft_violation`，由上层决定降速、忽略或拒绝 |
| `Infeasible` | 硬约束冲突、位置限位使某轴速度区间为空，或 `locked` 速度超出该区间。检查目标和限位 |
| `InvalidInput` | 输入含非有限值，或 `contact_count > MaxContacts`。修正输入后重试 |
| `SolverFailure` | DAQP 求解失败，或返回的候选速度复核不通过（越界/硬约束违反）。用 `solver_code` 诊断 |

周期、位置限位或速度限位非法时构造函数抛 `std::invalid_argument`；DAQP 工作区初始化失败时抛 `std::runtime_error`。注意 QP **只使用 `position_min/max` 和 `max_velocity`**，`JointLimitsFor` 里的加速度、jerk 限值不参与速度 QP。

### 7.9 常见错误

| 现象 | 原因与处理 |
| --- | --- |
| 工具速度方向不对 | `desired_twist` 用了底座系；QP 要求世界系，先乘 `T_world_base` |
| 解出的速度与期望差很多 | `J` 和 `q` 不是同一拍；`J` 必须是本拍实测 `q` 算出的工具雅可比 |
| 约束方向反了 | 约束形如 `row·dq ≥ lower_bound`；要“≤”就整体取负 |
| 约束单位混乱 | `lower_bound` 的单位由 `row` 决定：行是速度映射时为 m/s，是角速度映射时为 rad/s |
| 经常 `Infeasible` | 接近关节限位时可行速度区间变窄；降低期望速度、提前规划离开边界，或检查附加硬约束能否改为软约束 |
| `locked` 后立即 `Infeasible` | `known_dq` 超出该轴由位置/速度限位决定的本拍区间 |
| 约束数超了 | `contact_count > MaxContacts` 返回 `InvalidInput`；初始化时把容量设够 |
| 只加了一条约束却影响所有臂 | 正常：约束是联立变量上的；检查 `row` 的系数段是否只填了目标臂 |
| 直接把 `dq` 当位置下发 | QP 输出是速度；需要积分 `q_ref = q + dt·dq` 或交给速度环 |
| 多线程结果错乱 | 一个 QP 实例只由一条控制线程使用；不同线程各建实例 |

## 8. 关节参考与力矩辅助函数

包含 `arm_ctrl/demo/joint_demo.hpp`。[关节演示接口](include/arm_ctrl/demo/joint_demo.hpp)

**作用**：提供两个用于快速演示/自检的纯函数，不保存状态：

- `demoReference()`：生成一条固定的 J2 正弦关节参考；
- `demoTorque()`：按“重力补偿 + 关节 PD”算一组力矩。

它们适合在接通真机前验证模型、坐标和力矩方向，不是生产轨迹发生器。正式任务应使用第 5、6、7 节的 IK、Ruckig 和 QP。

### 8.1 函数说明

| 函数 | 输入 | 输出 | 细节 |
| --- | --- | --- | --- |
| `demoReference(home, time_s)` | `home`：参考中点 [rad]；`time_s`：演示时间 [s] | `JointReferenceFor<N>`，字段 `q`、`dq`，单位 rad、rad/s | 固定幅值 `0.35 rad`、角频率 `10 rad/s`；只有 J2（下标 1）摆动，其余轴等于 `home` |
| `demoTorque(ref, state, gravity_nm)` | `ref`：参考 `q/dq`；`state`：实测 `q/dq`；`gravity_nm`：当前姿态重力补偿力矩 [N·m] | `JointVecFor<N>`，原始计算力矩 [N·m] | 固定增益 `Kp = 2000`、`Kd = 500`，返回 `gravity + Kp(q_ref-q) + Kd(dq_ref-dq)` |

`demoReference()` 依赖编译期关节数：`N` 必须至少为 2。六轴旧名 `JointReference`、`ArmState` 仍可用。

### 8.2 完整用法

```cpp
#include "arm_ctrl/demo/joint_demo.hpp"
#include <algorithm>

using namespace arm_ctrl;

constexpr int N = 6;
RobotModelFor<N> model;            // 初始化阶段构造

// 控制循环内
const ArmStateFor<N> state{q_meas, dq_meas};
const JointReferenceFor<N> ref = demoReference(model.home(), time_s);
const JointVecFor<N> gravity_nm = model.gravity(model.kinematics(state.q));
JointVecFor<N> tau_nm = demoTorque(ref, state, gravity_nm);

// demoTorque 不做限幅，下发前必须按设备力矩限位裁剪
JointVecFor<N> torque_limit;   // 由标定或 URDF effort 填入各轴限值
for (int i = 0; i < N; ++i) {
    tau_nm[i] = std::clamp(tau_nm[i], -torque_limit[i], torque_limit[i]);
}
```

`time_s` 要传“从演示开始累计的真实时间”，不是每拍传 0 或固定 `dt`。用仿真时间或单调时钟累计，否则参考会跳变。

### 8.3 注意事项

- `demoTorque` 的 `Kp/Kd` 是写死的演示值。换机械臂、换负载或换控制周期后需要重新整定，否则容易振荡或饱和。
- 力矩没有限幅、没有摩擦补偿、没有外力补偿；这些都由调用方处理。
- `gravity_nm` 必须来自与当前姿态一致的 `kin`。若模型来自 URDF 运动学导入（质量和惯量为零），`gravity()` 返回零，此时只有 PD 在起作用，不能用来做重力补偿。
- 这两个函数是纯函数，可在循环里安全调用；但它们不读取硬件，状态同步仍需调用方完成。

| 现象 | 原因与处理 |
| --- | --- |
| 编译报 `static_assert` 失败 | `N < 2`，`demoReference` 至少需要两个关节 |
| 只有 J2 动 | 预期行为，这个参考就是固定的 J2 正弦 |
| 力矩方向相反或数值异常 | 检查 `gravity_nm` 是否用当前 `q` 计算，以及关节方向和力矩符号约定 |
| 机械臂剧烈振荡 | `Kp/Kd` 与设备不匹配或没有限幅；先降增益、加限幅 |
| 重力补偿为零 | 模型参数质量为零（常见于 URDF 运动学导入） |

## 9. 常见问题与排查

排查顺序：先确认问题出在**哪一段**，再查对应小节。

```text
关节角 q → 模型 FK/雅可比 → 目标位姿/IK → Ruckig 参考 → QP 速度 → 指令输出
            第 4 节            第 5 节        第 6 节      第 7 节
```

用同一个 `q` 调 `model.kinematics(q)` 打印工具位姿，可以快速判断是模型/坐标问题，还是 IK、插补、QP 的问题。

### 9.1 构建与链接

| 现象 | 首先核对 |
| --- | --- |
| `cmake`、`ninja`、`g++` 找不到 | 是否执行过 `call C:\coding\env\env.cmd` |
| CMake 找不到 Eigen/RBDL/Ruckig/DAQP | 配置目录是否含对应包的 CMake 配置文件；RBDL 还要设正确的 `CUSTOM_RBDL_PATH` |
| 能包含头文件，链接报未定义符号 | 目标是否 `target_link_libraries(... PRIVATE arm_ctrl::core)`；编译器是否与静态库配套（MinGW GCC 15.2） |
| 换了编译器后链接失败 | 静态库不跨工具链；在新构建目录重建 ArmControl 和依赖 |
| 运行时报缺少 `libstdc++`/`libgcc` DLL | 当前安装版为静态链接运行库；混用其他工具链时在 PATH 中找正确运行库，或统一工具链 |
| VS Code/clangd 报错、无法跳转 | 先构建一次生成 `build/compile_commands.json`，`.clangd` 指向该目录，改动后重启 clangd |
| 改了库源码但调用行为没变 | 用的是已安装静态库；按 2.4 节重新构建并安装，或改用 `add_subdirectory` 源码目标 |

### 9.2 模型、坐标与单位（第 3、4 节）

| 现象 | 首先核对 |
| --- | --- |
| 工具位置偏固定距离或方向 | `base_pose_in_world`、`tool_pose_in_flange` 是否与真机一致；所有输出都在世界系 |
| 角度换算后轨迹完全不对 | 关节角必须是弧度；度要乘 `π/180` |
| 点雅可比方向或数值不对 | `link_index` 从 0 开始；`p_world` 必须是世界系点，局部点先乘 `T_world_link[i]` |
| 重力补偿恒为零 | 自定义参数的连杆质量/质心没填；或用了 URDF 运动学导入（质量和惯量为零） |
| 力矩与真机差一个固定量 | 电机附加惯量 `joint_armature_kg_m2` 未补；摩擦、负载、线缆力矩未建模 |
| `angleLimits()` 与 URDF 不一致 | 模型只支持对称限位；URDF 的非对称原始限位保存在 `imported.joints` |
| 模型销毁后仍使用 `home()`/`angleLimits()` 的引用 | 它们返回模型内部引用；需要跨实例生命周期时先拷贝数值 |
| 多线程偶发错误 | 一个模型实例只由一条线程使用；每条臂/每个线程各建实例 |

### 9.3 逆运动学（第 5 节）

| 现象 | 首先核对 |
| --- | --- |
| IK 始终不收敛 | 目标是否写成底座系；是否超出可达范围；初值是否离目标太远 |
| 姿态错、位置对 | 四元数顺序不是 WXYZ，或没有归一化 |
| 单初值返回 `Converged` 但关节超限 | 单初值接口不检查限位；换 `inverseKinematicsMultiStart` 或自行检查 |
| 返回 `JointLimitViolation` | 目标只能靠超限解到达；检查目标可行性和 URDF 实际限位 |
| 偶尔跳到完全不同的构型 | 随机重启命中另一组解；传入实测 `q_current`，必要时调 `select_weight` |
| 每拍耗时抖动 | 暖启动失败触发随机重启；用上一拍成功解作 `q_warm`，并确认目标连续 |
| 随机序列每次都一样 | `std::mt19937` 每拍重新构造；初始化时创建一次并复用 |
| 使用了失败时的 `q_goal` | 只在 `Converged` 时采用 `q_result`；失败时保持旧目标或停机 |
| IK 收敛但真机工具偏 | 工具外参不准；用第 4 节 FK 复核 `q_result` 的工具位姿，并区分跟踪误差 |

### 9.4 位置控制器（第 6 节）

| 现象 | 首先核对 |
| --- | --- |
| 构造抛 `std::invalid_argument` | `dt` 是否有限且大于 0；五个限位字段是否都填了正数、`min < max` |
| `reset()` 返回 `false` | `q` 是否在位置限位内；`dq/ddq` 是否有限且未超限 |
| `setTarget()` 返回 `false` | 是否先成功 `reset()`；目标是否超限 |
| `update()` 返回 `NotReady` | 没有成功的 `reset()` |
| 实际速度/加速度超限 | 构造 `dt` 与实际调用周期不一致；必须相等 |
| 目标合法仍返回 `PositionLimit` | 带速度冲向边界，减速段越界；提前减速或扩大限位 |
| 失败后指令跳变 | 只有 `Working/Finished` 时使用输出；失败保持上一拍安全参考 |
| 换目标后轨迹不连续 | 直接 `setTarget()` 会从内部当前状态重规划；若要贴合实测，先 `reset()` |
| 多臂启动不同步 | 所有臂先完成 `reset()` 和 `setTarget()`，再同一拍开始 `update()` |

### 9.5 速度 QP（第 7 节）

| 现象 | 首先核对 |
| --- | --- |
| `Infeasible` | 是否接近关节限位导致可行区间为空；`locked` 的 `known_dq` 是否超限；硬约束是否冲突 |
| `InvalidInput` | 输入是否有 NaN/Inf；`contact_count` 是否超过 `MaxContacts` |
| `SoftConstraintViolated` | 读 `max_soft_violation`，核对约束单位，按上层策略降速或拒绝 |
| 工具速度方向不对 | `desired_twist` 是否世界系；`J` 是否由本拍 `q` 计算 |
| 约束方向反了 | 约束是 `row·dq ≥ lower_bound`；要“≤”就整体取负 |
| 只加一条约束却影响其他臂 | 正常，约束作用在联立变量上；检查 `row` 是否只填了目标臂段 |
| 输出速度不能直接下发位置 | QP 输出是 `dq`；先积分 `q_ref = q + dt·dq` 或交给速度环 |
| 多线程结果错乱 | 一个 QP 实例只由一条线程使用 |

### 9.6 实时性与集成

| 现象 | 首先核对 |
| --- | --- |
| 控制循环抖动 | 模型、控制器、QP 都应在初始化阶段构造；循环内不要构造对象或做日志 I/O |
| 偶发超时 | IK 的迭代次数不固定，预留最坏耗时；必要时减少 `max_iter`/`random_seeds` |
| 状态不同步 | 同一拍的 `q`、`dq`、`J`、`kin` 必须来自同一次采样；不要混用上一拍缓存 |
| 模式切换时跳变 | 切换前用当前实测状态 `reset()` 位置控制器，并同步 QP 的 `q` |
| 运行一段时间后数值漂移 | 上层负责目标/状态的连续性；库内不做状态积分（QP 的 `dq` 需调用方积分） |

库本身的构建、测试和安装命令见 [README](README.md) 与本文第 2 节。接到总线时，由应用层负责周期调度、状态同步、异常处置和最终指令下发。
## 10. BoxQPIKFor\<N\>｜盒约束 QP 逆运动学

头文件：[kinematics/box_qp_ik.hpp](include/arm_ctrl/kinematics/box_qp_ik.hpp)，后端使用 DAQP。

**作用**：与第 5 节相同的输入（世界系工具目标位姿 + 关节初值），但每一步迭代都用一个**盒约束二次规划**求关节增量：关节位置限位和信赖域步长作为硬约束进入 QP，所以迭代全程的关节角都落在限位内，不需要事后投影或校验。

与第 5 节 DLS 求解器的分工：

| | `inverseKinematics` / `MultiStart` | `BoxQPIKFor<N>` |
| --- | --- | --- |
| 每步求解 | 阻尼最小二乘伪逆 + 回溯线搜索 | 高斯-牛顿 + 盒约束 QP（DAQP） |
| 关节限位 | 单初值不检查；多初值收敛后校验 | 硬约束，解恒在限位内 |
| 初值策略 | 暖启动 → 恢复迭代 → 随机重启 | 只有单初值，不做全局搜索 |
| 适用 | 需要多初值兜底、奇异附近要自适应阻尼 | 限位敏感、要求解始终可行、已有较好初值 |

### 10.1 快速上手

```cpp
#include "arm_ctrl/kinematics/box_qp_ik.hpp"
using namespace arm_ctrl;

BoxQPIK solver;                       // 构造时一次性初始化 DAQP 工作区，之后零堆分配
JointVec q_goal;
const BoxQPIKStatus status = solver.solve(model, target, q_warm, q_goal);
if (status == BoxQPIKStatus::Converged) { /* q_goal 可直接下发 */ }
```

- 一条臂一个实例，构造后可在控制线程内反复 `solve()`；实例不可拷贝、不可移动。
- `q_warm` 必须落在 `model.angleLimits()` 内，否则直接返回 `QpInfeasible`。
- 默认 `time_budget_us = 0`（不限时）；实时环路上建议设成小于控制周期的值，超时会返回 `TimeBudgetExceeded` 并把 `q_result` 恢复为 `q_warm`。

### 10.2 `BoxQPIKParamsFor<N>` 字段

| 字段 | 默认值 | 作用 |
| --- | --- | --- |
| `max_iter` | `64` | 外层最大迭代次数 |
| `pos_tol` | `1e-4` m | 位置收敛容差 |
| `rot_tol` | `1e-3` rad | 姿态收敛容差 |
| `rot_weight` | `0.3` | 姿态误差权重，与 DLS 求解器一致 |
| `damping` | `1e-3` | QP 海森矩阵对角阻尼，保证严格正定 |
| `step_gain` | `0.8` | 步长增益，取代线搜索；过大在非线性强的区域易振荡 |
| `max_joint_step` | `0.08` rad | 单步单关节最大位移 |
| `max_step_norm` | `0.12` rad | 单步关节位移欧氏范数上限 |
| `time_budget_us` | `0` | 整次求解时间预算 [us]，0 表示不限 |

参数非法（迭代次数 < 1、容差/阻尼/增益/信赖域 ≤ 0、非有限值）在构造和 `setParams()` 抛出 `std::invalid_argument`，`setParams()` 失败不改动原参数。

### 10.3 返回状态与处理

| 状态 | 含义 | 上层处理 |
| --- | --- | --- |
| `Converged` | 位姿达到 `pos_tol`、`rot_tol`，且解在限位内 | 采用 `q_result`；记作下次暖启动 |
| `MaxIterations` | 用完迭代预算仍未达容差；`q_result` 为最后一次迭代值，仍在限位内 | 换更好的初值、增大 `max_iter`，或改用第 5 节多初值接口 |
| `QpInfeasible` | 初值不在关节限位内，或 QP 判定不可行 | 检查 `q_warm` 与 `model.angleLimits()` |
| `QpFailure` | DAQP 异常退出或解未通过有限性/边界后验校验 | 检查目标与模型参数；必要时增大 `damping` |
| `NumericalFailure` | 输入含非有限值 | 检查 `q_init` 与目标位姿 |
| `TimeBudgetExceeded` | 超出时间预算，`q_result` 恢复为 `q_init` | 保持上一拍目标或停机 |

### 10.4 常见错误

| 现象 | 原因与处理 |
| --- | --- |
| 始终返回 `QpInfeasible` | `q_warm` 超出 `model.angleLimits()`；先夹持或换初值 |
| 迭代到 `MaxIterations` 仍不收敛 | 目标不可达或初值太远；本模块没有多初值兜底，改用 `inverseKinematicsMultiStart` |
| 奇异附近来回振荡 | 没有线搜索与自适应阻尼；减小 `step_gain` 或增大 `damping` |
| 大范围重定位失败 | 单初值局部收敛；先用多初值或种子池选初值，再交给本模块精修 |

## 11. 柔顺控制扩展｜摩擦、关节导纳、力矩观测与回拉

这一节覆盖 `control/` 下不依赖模型或 QP 的柔顺控制配套模块。它们都是定长、零堆分配、单线程独占的纯计算对象。

### 11.1 `SmoothFrictionFor<N>`｜平滑摩擦前馈

头文件：[control/smooth_friction.hpp](include/arm_ctrl/control/smooth_friction.hpp)。

```cpp
SmoothFrictionFor<6> friction(fc, fv, width, 0.8);   // fc [N·m]、fv [N·m·s/rad]、width [rad/s]
p.friction_model = &SmoothFrictionFor<6>::evaluate;
p.friction_user = &friction;                          // 参数对象须活到最后一次回调
```

- 逐轴力矩 `τ = fraction·(fc·tanh(dq/width) + fv·dq)`，用 `tanh` 代替 `sign` 消除过零换向阶跃。
- `fraction ∈ [0,1]` 是补偿比例，默认不补偿黏性项时把 `fv` 置零即可。
- 签名与阻抗控制器的可插拔摩擦回调一致，因此不需要改阻抗头文件。

### 11.2 `ExternalTorqueObserverFor<N>`｜外力矩观测

头文件：[control/external_torque_observer.hpp](include/arm_ctrl/control/external_torque_observer.hpp)。

```cpp
TorqueObserverParamsFor<6> p;
p.nm_per_amp = {...};        // 含方向与减速比的关节侧力矩系数 [N·m/A]
p.static_zone = {...};       // 静止死区 [N·m]，不小于运动死区
p.filter_time = 0.02;        // 低通时间常数 [s]，0 表示不滤波
ExternalTorqueObserverFor<6> observer(dt, p);
observer.reset();            // 载入零偏

JointVec estimate;
observer.update(model_nm, current_a, dq, estimate, /*unloaded=*/false);
```

- 估计值 = 模型力矩 − 电流×系数，再经低通、去偏与随速度变化的软死区；关节正方向与模型一致。
- 零偏学习默认关闭（`bias_time = 0`）；启用后还要求上层逐拍确认空载且全轴静止，接触时必须关闭学习。
- 加速运动时残差还包含未建模的惯性力矩；符号与系数需在真机上核对。

### 11.3 `JointAdmittanceControllerFor<N>`｜关节空间导纳

头文件：[control/joint_admittance_controller.hpp](include/arm_ctrl/control/joint_admittance_controller.hpp)。

```cpp
JointAdmittanceGainsFor<6> gains;      // 逐轴虚拟 M [kg·m²]、D、K
JointAdmittanceControllerFor<6> admittance(dt, gains, limits);
admittance.reset({q_measured, dq_measured});   // 以该位置为平衡点

ArmStateFor<6> out;
admittance.update(tau_external, out, /*paused=*/false);
```

- 半隐式欧拉积分 `dq += dt·(τ − D·dq − K·(q − q_eq))/M`，逐轴限速度、限位置。
- 触到位置边界时清除向外的积分速度；`paused` 时保持位置并清速度。
- 增益用 `validAdmittanceGains()` 校验离散稳定条件（`K·dt²/M + 2D·dt/M < 4`），构造与 `setGains()` 都会检查。
- 本模块不处理多臂碰撞与制动能力，由上层统一检查。

### 11.4 `AdmittancePullback`｜导纳可行状态回拉

头文件：[control/admittance_pullback.hpp](include/arm_ctrl/control/admittance_pullback.hpp)，配合 `AdmittanceController::updateWithFeedback()`。

```cpp
AdmittancePullback feedback;
feedback.feasible_pose = model.kinematics(q_ref).T_world_tool;  // 本拍开始时的可行位姿
feedback.gain = 8.0;            // [1/s]
feedback.max_linear = 0.05;     // [m/s]，0 关闭平移校正
feedback.max_angular = 0.2;     // [rad/s]，0 关闭姿态校正
feedback.suspend_dynamics = false;

admittance.updateWithFeedback(wrench, feedback, target_pose, twist);
```

- 每拍比较虚拟目标与可行参考的滞后，按 `gain` 与速度上限把虚拟状态拉回，并清除继续远离可行参考的速度分量。
- 回拉只在本拍叠加，不积成下一拍的动量。
- `suspend_dynamics` 置真时暂停外力/弹簧/阻尼积分并清虚拟速度，只继续做几何回拉；它由 `supervision/drift_freeze.hpp` 的状态机产生。

### 11.5 `ParameterRampFor<N, Validator>`｜参数在线渐变

头文件：[control/parameter_ramp.hpp](include/arm_ctrl/control/parameter_ramp.hpp)。

```cpp
ParameterRampFor<6, MyValidator> ramp(initial, rate, MyValidator{});
ramp.request(target);          // 校验通过才更新目标
if (ramp.step(dt)) { gains = ramp.applied(); }   // 中间值非法时返回 false，生效值不变
```

- 所有分量按同一比例同步推进，遵守每个分量的速率上限。
- `step()` 会用同一个校验器重新检查中间值，避免渐变过程穿过不稳定区；M/D/K 可直接用 `validAdmittanceGains()`。
- 周期变化后必须用新周期重新校验。

### 11.6 `trackingTwist()` 与 `JointMotionBoundsFor<N>`

- [control/velocity_reference.hpp](include/arm_ctrl/control/velocity_reference.hpp)：`trackingTwist(target, reference, feedforward, gain, cmd)` 把目标与可行参考的位姿误差按各方向增益叠加到前馈旋量上，无状态。
- [control/joint_motion_bounds.hpp](include/arm_ctrl/control/joint_motion_bounds.hpp)：逐轴加速度与制动边界，供速度 QP 合并进变量边界。约束式为 `v·dt + v²/(2·a_brake) ≤ 该侧剩余行程`，其中 `a_brake = max_acceleration × brake_fraction`；需要上一拍已接受速度 `previous_dq` 与双侧余量 `margin`。把 `task.motion_bounds.emplace()` 后 `solve()` 与 `solveBrake()` 都会使用它。

## 12. 上层监督｜模式交接、漂移冻结与命令门控

`supervision/` 下的模块只做决策与调度，不直接控制执行器；驱动保护仍由调用方独立实现。

### 12.1 `QPCommandGateFor<N>`｜QP 命令门控

头文件：[supervision/qp_command_gate.hpp](include/arm_ctrl/supervision/qp_command_gate.hpp)。

```cpp
QPCommandGateFor<6> gate;
const auto decision = gate.dispatch(normal_result, q, dt, /*soft_accepted=*/true, [&] {
    return qp.solveBrake(request);      // 每次用本拍约束重算
});
if (decision.action == MotionAction::Track && decision.reference) { /* 下发 reference */ }
```

| `normal` 结果 | 门控动作 |
| --- | --- |
| `Solved`，或调用方明确接受的 `SoftConstraintViolated` | `Track`：提交虚拟状态与同拍 q/dq |
| `Infeasible` 或被拒绝的软约束 | `Brake`：冻结正常积分，只发 `solveBrake()` 的制动参考 |
| `SolverFailure` / `InvalidInput` / 无可接受制动解 | `Protect`：撤销运动授权并锁存，触发独立保护 |

- 保护状态会锁存，后续正常解不能自行恢复；确认实测已停止、故障解除并重建参考后才调用 `rearm()`。
- `solveBrake()` 只接受 `Solved` 的制动解：它最小化关节速度，保留硬碰撞行、锁定臂、位置边界与逐轴制动能力，禁止反向或加速；`continueBraking()` 每拍重新规划。

### 12.2 `DriftFreeze`｜漂移冻结

头文件：[supervision/drift_freeze.hpp](include/arm_ctrl/supervision/drift_freeze.hpp)。

```cpp
DriftFreeze drift(/*pos_on=*/0.02, /*pos_off=*/0.01, /*rot_on=*/0.1, /*rot_off=*/0.05, /*dwell=*/0.5);
feedback.suspend_dynamics = drift.update(position_error, rotation_error, dt, allow_release);
```

- 平移/转动误差持续超过进入门限达到 `dwell` 后冻结；两路都回到退出门限且 `allow_release` 为真时自动恢复。
- 退出门限必须小于进入门限，构造时校验。
- 冻结期间导纳停止动力学积分、继续做几何回拉；驱动保护与制动锁存用显式恢复入口，不由本状态机处理。

### 12.3 `ModeTransitionFor<N>`｜模式交接

头文件：[supervision/mode_transition.hpp](include/arm_ctrl/supervision/mode_transition.hpp)。

```cpp
ModeTransitionFor<6> transition(ComplianceMode::Position);
transition.begin(ComplianceMode::CartesianImpedance, measured, last_sent_tau, 1.0,
                 [&](ComplianceMode mode, const ArmStateFor<6>& m) { return seedController(mode, m); });

JointVec tau;
transition.step(dt, [&](ComplianceMode mode, bool allow_integration, JointVec& out) {
    return evaluateController(mode, allow_integration, out);   // 过渡期间 allow_integration=false
}, tau);
```

- 支持位置、关节导纳、笛卡尔导纳、关节阻抗、笛卡尔阻抗五种模式，全部收敛到同一关节总力矩端口；`jointServoTorque()` 合成关节 PD 与前馈。
- 混合起点是驱动实际收到的上一拍力矩，权重用两端一阶导为零的 smoothstep，最后统一做驱动力矩限幅。
- 过渡期间仍读取反馈并计算出力，同时暂停新控制器的虚拟积分；`blending()` 查询是否仍在交接。
- 对可能被下游拒绝的命令，应先在本对象和控制器副本上试算，驱动接受后再一起提交。插值只保证指令连续，接触稳定性需另行验证。

### 12.4 推荐组合顺序

```text
外力矩观测 → 关节/笛卡尔导纳（带可行参考回拉）→ trackingTwist → 速度 QP（含制动边界）
        → QP 命令门控（Track / Brake / Protect）→ 漂移冻结 → 模式交接 → 力矩变化率限制 → 驱动
```

- 上层保存已接受的虚拟位姿、关节参考与速度；只有门控返回 `Track` 才提交正常积分与参考。
- 被拒绝的副本直接丢弃，驱动侧执行本拍制动或独立保护。
- 可执行示例见 [tests/test_compliance_extensions.cpp](tests/test_compliance_extensions.cpp) 与 [tests/test_compliance_supervision.cpp](tests/test_compliance_supervision.cpp)。
