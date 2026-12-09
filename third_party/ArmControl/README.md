# ArmControl C++ 机械臂控制库

ArmControl 是独立构建的 C++17 机械臂算法库。库提供单臂模型、逆运动学、关节插补和可按臂数配置的速度 QP。控制循环、状态反馈与指令下发由调用方接入。
修改这个库的代码的时候必须保证、各个模块互相解耦、而且代码的复用性较强、可读性要强、通用性要强。

| 模块 | 用途 |
| --- | --- |
| [RobotModel](include/arm_ctrl/model/robot_model.hpp) | 使用 RBDL 计算世界系位姿、工具与连杆点雅可比、重力和刚体逆动力学 |
| [inverse_kinematics](include/arm_ctrl/kinematics/inverse_kinematics.hpp) | 从世界系工具位姿求关节角，提供单初值和多初值 DLS |
| [BoxQPIK](include/arm_ctrl/kinematics/box_qp_ik.hpp) | 单初值迭代 IK：每步用 DAQP 解「高斯-牛顿 + 盒约束 QP」，关节限位与信赖域为硬约束，解全程在限位内 |
| [differential_ik](include/arm_ctrl/kinematics/differential_ik.hpp) | 由参考关节角与期望末端旋量计算关节速度，可选目标位姿误差反馈；用于高频导纳、视觉伺服与速度级控制 |
| [PositionController](include/arm_ctrl/control/position_controller.hpp) | 使用 Ruckig 生成受速度、加速度和 jerk 限制的关节参考 |
| [CartesianTrajectory](include/arm_ctrl/control/cartesian_trajectory.hpp) | 笛卡尔直线 + 姿态 slerp 轨迹（movep），时间缩放满足平移与转动全部运动约束 |
| [MultiArmVelocityQP](include/arm_ctrl/control/safety_velocity_qp.hpp) | 使用 DAQP 求解单臂或多臂的关节速度，接收调用方生成的约束 |
| [AdmittanceController](include/arm_ctrl/control/admittance_controller.hpp) | 6 维各向异性导纳（逐方向 M/D/K、速度/漂移限幅、冻结恢复），输出目标工具位姿与旋量 |
| [ImpedanceController](include/arm_ctrl/control/impedance_controller.hpp) | 6 维各向异性阻抗（逐方向 K/D、重力/可插拔摩擦前馈（内置库仑+粘滞与 Stribeck，可自定义函数指针）、零空间姿态项、力矩限幅），输出关节力矩 |
| [TorqueRateLimiter](include/arm_ctrl/control/torque_rate_limiter.hpp) | 关节力矩变化率限制器，抑制摩擦补偿换向与模式切换引起的力矩阶跃 |
| [joint_demo](include/arm_ctrl/demo/joint_demo.hpp) | J2 正弦参考与关节 PD 加重力补偿的演示辅助函数 |
| [urdf_model](include/arm_ctrl/io/urdf_model.hpp)（可选） | 解析 URDF 串联链为 `RobotModelData<N>`，并可导出只依赖 core 头文件的 C++ 模型头文件 |

当前模型支持固定底座的转轴串联臂，关节数由调用方的模板参数提供。UR5e 是六轴默认预设。七轴、八轴等其他构型用 `ArmParamsFor<N>` 提供各轴的零位变换、转轴、惯性和限位，再构造 `RobotModelFor<N>`。

每条臂使用自己的 `RobotModelFor<N>` 和 `PositionControllerFor<N>`。同轴数的多臂调用 `MultiArmVelocityQP<臂数, 约束容量, 每臂轴数>`。不同轴数的手臂可一起调用 `JointGroupVelocityQP<约束容量, 各臂轴数...>`。例如 `JointGroupVelocityQP<32, 6, 7, 8>` 会为三条臂求 21 个关节速度。定长接口和工作区按声明的布局准备。原来的六轴名字可继续使用。公开方法、参数和用法见 [接口调用手册](ArmControl接口调用手册.md)。

`differentialIK()` 是速度级接口：每拍一次 FK + 工具雅可比 + 6×6 阻尼最小二乘，不积分、不检查限位；参考状态推进和安全约束由调用方（如 `MultiArmVelocityQP`）负责。

导纳控制器的 `update()` 和 `velocity()` 使用同一世界系旋量。线速度取限幅后的目标位置增量除以周期，角速度取前后两拍目标姿态的最短相对旋转向量除以周期。持续沿同一方向顶住行程边界时，该方向的目标速度降为零；沿边界滑动和反向离开仍然有效。控制周期应足够短，使每拍转角小于 π。在线缩小行程至当前漂移以内时，下一次积分会把目标直接裁回新边界，输出旋量反映此次实际位姿变化。

导纳采用半隐式欧拉积分。构造和 `setGains()` 均按轴检查 `K·dt²/M + 2D·dt/M < 4`，超过或等于边界时抛出 `std::invalid_argument`。允许 `D=0` 做无阻尼实验；需要自由响应衰减时可按所需阻尼比设置 `D = 2ζ√(MK)`，其中 ζ=1 为连续系统的临界阻尼，设置后仍须满足步长条件。

阻抗摩擦补偿仅在 `friction_model` 和 `friction_user` 均非空时启用。启用库仑＋黏滞或 Stribeck 模型时，分别传入 `FrictionParamsFor<N>` 或 `StribeckParamsFor<N>` 对象的地址；对象由调用方持有，生命周期须覆盖控制器的使用。仅填写 `friction_default_params` 也需显式传递其地址才能启用。阻抗控制器在力矩限幅前检查合成结果；任何关节出现非有限值时返回 `InvalidInput`，整组输出保持调用前的值。

### 可选的柔顺控制扩展

- 平滑摩擦补偿在 `control/smooth_friction.hpp`。以逐轴库仑幅值、黏性系数、平滑宽度和补偿比例构造 `SmoothFrictionFor<N> model(fc, fv, width, fraction)`，再设置 `p.friction_model = &SmoothFrictionFor<N>::evaluate` 和 `p.friction_user = &model`。参数对象须活到最后一次回调。阻抗入口使用其输入的关节速度，公式为 `fraction * (fc * tanh(dq / width) + fv * dq)`。
- 速度任务可用 `task.motion_bounds.emplace()` 启用关节加速度和制动硬界。构造 QP 前填写各轴正值 `limits.max_acceleration`；每次求解前写入上一拍已接受的 `previous_dq`，另可配置内缩余量 `margin` 和制动比例 `brake_fraction`。朝某一侧的速度幅值满足 `v·dt + v²/(2·a_brake) ≤ 该侧剩余行程`，其中 `a_brake = max_acceleration * brake_fraction`。多轴、锁定臂及碰撞行共享同一次求解；冲突返回 `Infeasible`。该模型按一个参考周期预留行程，实际驱动延迟和制动能力需由调用方计入余量与参数。
- 导纳回拉使用 `updateWithFeedback(wrench, feedback, target, twist)`。从**本拍开始时**已接受的关节参考计算 FK，填入 `feedback.feasible_pose`；设置非负 `gain`、`max_linear`、`max_angular`，限速为零的方向关闭回拉。旋转沿世界系最短弧修正，达到校正速率限制时移除远离可行参考的积分分量。外部仍用返回的位姿与旋量；原有 `update()` 用于自由导纳。

把这些模块组合时，由上层保存已接受的虚拟位姿、关节参考和速度。先在导纳副本上试算下一拍，再用 `trackingTwist(上一拍虚拟位姿, 本拍开始时的可行位姿, 本拍前馈旋量, 六轴跟踪增益, task.desired_twist)` 形成世界系速度任务。只有门控器返回 `Track` 才提交正常积分和参考。被拒绝的副本直接丢弃，驱动侧执行本拍的制动或独立保护。可执行示例见 [受约束参考生成](tests/test_compliance_extensions.cpp) 中的 `checkConstrainedReference()`。算法思路参考 [InfraBot 导纳固件](https://github.com/YaolinDong/infrabot-firmware/blob/main/docs/admittance-control.md)，参数由调用方按自己的机械臂配置。

### 关节柔顺与在线改参

- `control/external_torque_observer.hpp` 按关节正方向估计 `模型力矩 − 关节侧 N·m/A 系数 × 同步力矩电流`，系数含方向和传动比。输出经低通、去偏和随速度变化的软死区处理。零偏学习默认关闭；启用后还要求上层逐拍确认空载且全部关节静止。接触时保持学习关闭，静止接触力会保留。只输入重力与摩擦模型时，加速运动的残差还包含惯性力矩。该输出用于拖动或辅助诊断，力矩符号和参数需在实际机构上核对。
- `control/joint_admittance_controller.hpp` 直接接收逐轴外力矩 [N·m]。从实测 `q/dq` 复位，以该位置为平衡点，输出本拍关节位置和平均速度。触边清除向外的积分速度；暂停时保持位置并清速度。位置和速度上限由本模块处理，多臂碰撞和制动能力由上层统一检查。
- `control/parameter_ramp.hpp` 管理目标和生效参数。`request()` 校验新目标，`step(dt)` 按全部分量的速率限制同步推进并重新校验中间值；两步都返回成功后再用 `applied()` 更新对应控制器。M/D/K 可用 `validAdmittanceGains()` 检查给定周期的离散稳定条件，PD 或摩擦参数传入各自的校验器。周期变化需使用对应周期重新校验。

### 上层交接与停止

`supervision/mode_transition.hpp` 支持位置、关节/笛卡尔导纳、关节/笛卡尔阻抗五种模式。驱动须提供共同的关节总力矩端口。位置和导纳适配器可用 `jointServoTorque()` 合成关节 PD 和前馈。交接从实际下发的总力矩起步，`begin()` 通过应用回调将新控制器的参考重建到同步实测 q/dq（笛卡尔模式用其 FK）。`step()` 的回调在过渡期间仍读取反馈并计算出力，同时暂停虚拟积分。相同单位的总力矩平滑混合，最后统一做驱动力矩限制。纯位置驱动需要厂商提供兼容的交接协议。插值用于指令连续性，实际出力与接触稳定性须另行验证。

`supervision/drift_freeze.hpp` 用连续超限时间、位置/转角滞回和释放许可产生 `feedback.suspend_dynamics`。漂移冻结时清积分速度、继续做几何回拉，误差回到双退出门限后可自动恢复；驱动保护和制动锁存使用显式恢复入口。

| 正常 QP 结果 | 本拍驱动动作与状态处理 |
|---|---|
| `Solved` 或调用方明确接受的 `SoftConstraintViolated` | 在跟踪状态提交虚拟状态及同拍 q/dq。 |
| `Infeasible` 或被拒绝的软约束 | 立即冻结正常积分。使用本拍约束和同步参考重新调用 `solveBrake()`；只接受 `Solved` 的制动解。 |
| `SolverFailure`、`InvalidInput`、无可接受制动解 | 门控返回 `Protect` 且运动参考为空；应用立即撤销旧指令并触发独立驱动保护。 |

制动时 `solveBrake()` 最小化关节速度，保留硬碰撞行、锁定臂、位置边界以及逐轴制动能力；朝零减速且禁止反向。每拍用 `continueBraking()` 重新规划，接受后同步更新已发送的 q/dq。单拍可行性只描述当前模型与约束，不能替代独立保护、反馈新鲜度检查及实际制动距离验证。即使随后有正常解，门控仍锁存；需确认实测已停止、故障已解除并重建参考，才调用 `rearm()`。软件验收用例见 [第二阶段控制与监督测试](tests/test_compliance_supervision.cpp)。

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
