# Arm_Robot：机械臂计算库与双臂机器人仿真控制工程

本仓库由两部分组成：**通用机械臂核心算法库 [`ArmControl`](third_party/ArmControl/README.md)**，以及**基于该库构建的学校 7+7 轴双臂机器人实际应用项目**（涵盖 URDF 运动学/刚体惯性导入、轨迹生成、逆运动学求解与 MuJoCo 实时仿真验证）。

---

## 一、仓库结构

```text
.
├── CMakeLists.txt                # 根构建配置（可按需关闭仿真只编核心库与导入器）
├── run.cmd                       # Windows 本地工具链一键配置/构建/启动脚本
├── AGENTS.md                     # 仓库目录规范与强制中文注释规范
├── src/                          # 实际应用项目源码
│   ├── main.cpp                  # 主控入口：左臂 YZ 平面圆周轨迹（位置/力矩双模式）
│   ├── school_arm.hpp            # 学校 14 轴双臂 MuJoCo 硬件抽象封装
│   ├── urdf_arm.hpp / .cpp       # URDF 串联链解析库（arm_urdf）：运动学 + 固定子树惯性合并
│   └── support/
│       └── school_viewer.hpp / .cpp  # GLFW + MuJoCo 三维可视化与交互外框
├── tests/                        # 独立验证与单元测试程序
│   ├── school_urdf_fk.cpp        # 左右臂 URDF 导入与零位正运动学核对工具
│   └── urdf_inertia_test.cpp     # URDF 惯性解析、平行轴合并与动力学一致性测试
├── models/school/                # 学校双臂机器人模型（school.urdf、school.xml、scene.xml、STL 网格）
├── docs/
│   └── ikseed_kdtree_benchmark.txt   # 7 轴左臂暖启动与 KD 种子池 IK 基准测试汇总
└── third_party/ArmControl/       # 核心机械臂控制计算库（含独立单测与接口手册）
```

---

## 二、核心计算库：`ArmControl`

[`third_party/ArmControl`](third_party/ArmControl/README.md) 是一个面向硬实时控制回路（如 500 Hz）的 **C++17 机械臂控制算法库**，采用**编译期定长矩阵**与**初始化后零动态堆分配**设计。主要模块如下：

| 模块 | 头文件 | 底层依赖 | 主要功能 |
| --- | --- | --- | --- |
| 模型与动力学 | `arm_ctrl/robot_model.hpp` | RBDL | 任意轴数 `RobotModelFor<N>`：世界系连杆/TCP 正运动学、点/工具雅可比、重力项、速度偏置力、质量矩阵与 RNEA 逆动力学 |
| 逆运动学 | `arm_ctrl/inverse_kinematics.hpp` | Eigen | 单/多初值 DLS 逆解（`FixedDLS` / `AdaptiveDLS` / `SelectiveDLS`）、全程关节限位投影（`enforce_limits`）、微秒级时间预算（`time_budget_us`） |
| 关节轨迹插补 | `arm_ctrl/position_controller.hpp` | Ruckig | 多轴同步 `PositionControllerFor<N>`：受位置/速度/加速度/jerk 约束的平滑插补及全段极值防超程校验 |
| 多臂安全速度 QP | `arm_ctrl/safety_velocity_qp.hpp` | DAQP | 同轴多臂 `MultiArmVelocityQP` 与异构多臂 `JointGroupVelocityQP`：支持关节位置/速度硬保护、单臂锁定与软/硬线性约束 |
| 演示辅助 | `arm_ctrl/joint_demo.hpp` | — | J2 正弦轨迹参考与关节 PD + 重力补偿示例 |

详细接口签名、坐标系约定与调用示例见 [ArmControl 接口调用手册](third_party/ArmControl/ArmControl接口调用手册.md)。

---

## 三、实际应用项目：学校双臂机器人系统

主工程基于 `ArmControl` 完成了从模型导入到仿真闭环控制的完整链路：

1. **URDF 模型与惯性导入（`arm_urdf`）**
   * [src/urdf_arm.hpp](src/urdf_arm.hpp) / [src/urdf_arm.cpp](src/urdf_arm.cpp) 使用 TinyXML2 解析指定 `base_link -> tip_link` 串联链，自动合并 `fixed` 关节坐标变换。
   * 支持解析 `<inertial>` 并递归合并固连下游子树的刚体质量、质心与惯性张量（平行轴定理 + 特征分解转为主轴四元数），直接生成 `ArmControl` 所需的 `ArmParamsFor<N>`（若 URDF 未提供 `<inertial>` 则安全置零）。
2. **双臂仿真与控制（`arm_demo`）**
   * [src/school_arm.hpp](src/school_arm.hpp) 封装 MuJoCo 14 轴双臂状态读取（`q`、`dq`、`bias`、`massMatrix`、左右末端位姿）与位置/力矩双模式指令下发。
   * [src/main.cpp](src/main.cpp) 从 [models/school/school.urdf](models/school/school.urdf) 加载左臂 7 轴运动学模型，驱动左臂末端保持初始朝向在 YZ 平面做圆周运动（右臂保持零位）：
     * **位置模式（`Mode::Position`）**：结合笛卡尔前馈速度与位姿反馈，通过单步 `FixedDLS` 求解关节速度，经转速上限比例缩放及 URDF 非对称限位夹持后积分下发。
     * **力矩模式（`Mode::Torque`）**：开启 `enforce_limits = true` 与 `time_budget_us = 2000.0` 调用 `inverseKinematics` 求解关节目标，再叠加 `arm.bias()` 偏置力补偿与关节 PD 力矩控制。

---

## 四、依赖环境

* **编译器与工具链**：支持 C++17 的编译器（Windows MinGW-w64 GCC / MSVC 或 Linux GCC/Clang）、CMake >= 3.20、Ninja
* **算法库依赖**：`Eigen3`、`tinyxml2`、`RBDL`、`Ruckig`（>= 0.19）、`DAQP`
* **仿真依赖（可选）**：`MuJoCo`、`GLFW`（仅当 `ARM_BUILD_SIMULATION=ON` 时需要；部署到无界面的嵌入式平台如 RK3506 时可关闭该选项）

---

## 五、构建与运行

### 1. Windows 本地快速启动

工程根目录提供了 [run.cmd](run.cmd)（已配置本机 `D:/` 与 `E:/software/` 依赖路径）：

```cmd
run.cmd
```

也可在 VS Code 中使用 `.vscode/tasks.json` 预置任务直接进行增量编译或启动仿真。

### 2. 标准 CMake 构建

```bash
# 完整构建（含 MuJoCo 仿真 demo、URDF 导入库与独立测试）
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build

# 若部署至嵌入式 Linux（不需要 MuJoCo/GLFW），关闭仿真目标：
cmake -S . -B build-ctrl -G Ninja -DCMAKE_BUILD_TYPE=Release -DARM_BUILD_SIMULATION=OFF
cmake --build build-ctrl
```

> 若依赖安装在非默认位置，可通过 `-DARM_ENV_ROOT=...` 或分别传入 `-DEigen3_DIR=...`、`-Dtinyxml2_DIR=...`、`-DRBDL_DIR=...`、`-DCUSTOM_RBDL_PATH=...`、`-Druckig_DIR=...`、`-Ddaqp_DIR=...`、`-DLAB_SDK=...` 指定。

### 3. 运行应用与验证程序

```bash
# 1. 启动交互式 MuJoCo 三维仿真窗口
./build/arm_demo models/school/scene.xml

# 2. 打印 MuJoCo 模型关节范围、力矩上限与初始状态
./build/arm_demo models/school/scene.xml --info

# 3. 离屏运行 1.6 s 并导出 PPM 预览截图
./build/arm_demo models/school/scene.xml --preview preview.ppm

# 4. 校验左右 7 轴臂 URDF 导入与零位正运动学
./build/school_urdf_fk

# 5. 运行 URDF 惯性解析、固定子树平行轴合并与动力学测试
./build/urdf_inertia_test
```

**仿真窗口快捷键**：
* `1` / `2`：切换位置控制模式 / 力矩控制模式
* `Space`：暂停 / 继续仿真
* `R`：复位机械臂到初始零位
* `P`：在终端打印当前关节与末端状态
* 鼠标左键拖拽旋转视角、右键平移、滚轮缩放、`Esc` 退出

---

## 六、运行 `ArmControl` 核心库全量单元测试

当通过主工程 `add_subdirectory` 构建时，默认不会编译 `ArmControl` 自带的单元测试。若修改了计算库源码，建议独立构建并运行全部 8 项测试（包含基于 `EIGEN_RUNTIME_NO_MALLOC` 与链接器 `--wrap` 的实时零堆分配校验）：

```bash
cmake -S third_party/ArmControl -B build-armctrl-test -G Ninja -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=ON
cmake --build build-armctrl-test
ctest --test-dir build-armctrl-test --output-on-failure
```

---

## 七、开发规范

新增或修改代码、测试时，请遵循 [AGENTS.md](AGENTS.md) 中的目录组织约定（主源码放 `src/`，独立测试放 `tests/`）及强制中文注释规范。
