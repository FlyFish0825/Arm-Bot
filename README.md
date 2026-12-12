# Arm_Robot：机械臂计算库、实时 HAL 与双臂机器人仿真控制工程

本仓库由三部分组成：

- **通用机械臂核心算法库 [`ArmControl`](third_party/ArmControl/README.md)**；
- **MuJoCo 双臂仿真**，包括学校双臂运动学演示和 [OmniBot 控制算法试验台](#omnibot-sim)。使用 `arm_sim` 可以给机械臂施加外力、调试自己的控制算法并导出逐拍数据。
- **面向真实机械臂的硬件抽象层 `arm_hal`**（睿尔曼关节模块 CANFD 驱动、1 kHz 实时控制循环、统一安全状态机、ABCP 上位机协议与网页上位机）。

---

## 一、仓库结构

```text
.
├── CMakeLists.txt                # 根构建配置（可按需关闭仿真只编核心库与 HAL）
├── run.cmd                       # Windows 本地工具链一键配置/构建/启动脚本
├── AGENTS.md                     # 仓库目录规范与强制中文注释规范
├── src/                          # 实际应用项目源码
│   ├── main.cpp                  # 主控入口：左臂 YZ 平面圆周轨迹（位置/力矩双模式）+ 自碰撞监控
│   ├── school_arm.hpp            # 学校双臂和 OmniBot 共用的 14 轴 MuJoCo 模型封装
│   ├── control/                  # L2 点目标跟踪、固定轨迹插值和双臂同步控制
│   ├── simulation/
│   │   ├── main.cpp              # arm_sim 入口、试验模式、无窗口运行与数据导出
│   │   ├── mujoco_arm.hpp        # 14 轴虚拟驱动、坐标转换与物理步进
│   │   └── user_control.hpp      # 自定义控制算法入口
│   ├── collision/                # 胶囊自碰撞监控（检测与可视化，不参与物理与控制）
│   │   ├── self_collision.hpp / .cpp    # 胶囊拟合、线段/胶囊距离与逐拍监控器（无 MuJoCo 依赖）
│   │   ├── school_collision.hpp / .cpp  # 学校双臂监控器：包络构建、每拍距离统计与视图叠加
│   │   └── collision_demo.cpp           # 自碰撞监控原型演示程序（collision_demo）
│   ├── hal/                      # 真实机械臂硬件抽象层（只依赖 C++17 标准库与线程库）
│   │   ├── hal_types.hpp / .cpp         # 统一关节状态/指令、控制模式与驱动返回码（SI 单位）
│   │   ├── can_transport.hpp / .cpp     # CANFD 报文结构与传输层抽象（不含协议语义）
│   │   ├── socketcan_transport.hpp / .cpp  # Linux SocketCAN CANFD 传输实现
│   │   ├── joint_driver.hpp             # 品牌无关的单关节驱动器接口 IJointDriver
│   │   ├── realman_joint_driver.hpp / .cpp  # 睿尔曼关节 CANFD 协议驱动（协议原始单位→SI）
│   │   ├── realtime_loop.hpp / .cpp     # 固定周期实时调度器（抖动/超时统计、运行时改周期）
│   │   ├── triple_buffer.hpp            # 无锁三缓冲快照（单写者 + 单读者）
│   │   ├── hal_time.hpp                 # 单调时钟工具
│   │   └── arm_hal.hpp / .cpp           # HAL 门面：多关节统一管理 + 1 kHz 控制循环 + 安全状态机
│   ├── communication/
│   │   └── upper/protocol/upper_protocol.hpp  # 上位机通信协议 ABCP V1.0 定义（板端服务与网页见 tools/）
│   └── support/
│       ├── school_viewer.hpp / .cpp  # 仿真入口、精简窗口、数值输出与离屏截图
│       └── school_native_viewer.cpp # 官方 MuJoCo Simulate 界面与项目控制步进
├── tests/                        # 独立验证与单元测试程序
│   ├── school_urdf_fk.cpp        # 左右臂 URDF 导入与零位正运动学核对工具
│   ├── urdf_inertia_test.cpp     # URDF 惯性解析、平行轴合并与动力学一致性测试
│   ├── generated_model_test.cpp  # 仅链接 core，验证生成的模型头文件可直接编译使用
│   ├── self_collision_test.cpp   # 胶囊监控验证：数学自检、位姿逼近、阈值预警与单拍耗时
│   ├── hal_test.cpp              # HAL 全链路（环回总线）：协议、单位换算、驱动与 1 kHz 循环
│   ├── hal_no_heap_test.cpp      # 实时线程零堆分配验证（链接器 --wrap 统计分配次数）
│   ├── ik_hal_integration_test.cpp  # 差分 IK → HAL 约束 → 驱动伺服帧整链验证
│   └── realman_loopback_transport.hpp / .cpp  # 睿尔曼总线环回模拟（无硬件验证用）
├── tools/                        # 辅助工具
│   ├── omnibot_mjcf.py           # 用整机 URDF 生成 MuJoCo 场景
│   ├── abcp_board_service.cpp    # ABCP 板端服务：SocketCAN 双臂 14 轴 + TCP/UDP 遥测 + 夹爪
│   ├── board_probe.cpp           # 板上只读探针：SocketCAN 初始化单关节并读取状态
│   ├── board_move_test.cpp       # 板上小范围移动测试：单关节小幅往返与保护
│   ├── board_build.sh            # RK3506 板上无 CMake 的编译脚本（探针/移动测试/服务）
│   ├── gripper_modbus.hpp / .cpp # TG9801 夹爪 Modbus RTU 主站驱动（Linux）
│   ├── gripper_modbus_bridge.py  # 右夹爪 HTTP JSON 桥（部署于底盘/升降板）
│   ├── gripper_force_control.py  # Mini PC 上的 GEN4 触觉采样与夹爪恒力闭环
│   ├── gripper_zmq_test.py       # 厂商 ZeroMQ 夹爪服务实测脚本（minipc）
│   ├── upper-web/                # 网页上位机（Node 网关 + three.js 页面，含模拟板演示）
│   └── capsule-editor/           # 碰撞几何工作台（离线 HTML，见其 README）
├── models/school/                # 学校双臂机器人模型（school.urdf、school.xml、scene.xml、STL 网格）
│   └── generated/                # urdf_to_header 生成的左右臂模型头文件（编译进程序）
├── models/omnibot_config/        # 网页上位机与 arm_sim 共用的整机 URDF 和 STL
├── docs/
│   ├── admittance_bench_2026-12-04.md # 导纳+IK+安全速度 QP 单拍耗时实测与 RK3506 估算报告
│   ├── ikseed_kdtree_benchmark.txt   # 7 轴左臂暖启动与 KD 种子池 IK 基准测试汇总
│   ├── school_capsule_fit.png        # 初版机身与双臂胶囊包络图
│   └── school_capsule_refit.png      # 直接连接关节的新旧胶囊对照图
└── third_party/ArmControl/       # 核心机械臂控制计算库（含独立单测与接口手册）
```

---

## 二、核心计算库：`ArmControl`

[`third_party/ArmControl`](third_party/ArmControl/README.md) 是一个面向硬实时控制回路（如 500 Hz）的 **C++17 机械臂控制算法库**，采用**编译期定长矩阵**与**初始化后零动态堆分配**设计。主要模块如下：

| 模块 | 头文件 | 底层依赖 | 主要功能 |
| --- | --- | --- | --- |
| 模型与动力学 | `arm_ctrl/model/robot_model.hpp` | RBDL | 任意轴数 `RobotModelFor<N>`：世界系连杆/TCP 正运动学、点/工具雅可比、重力项、速度偏置力、质量矩阵与 RNEA 逆动力学 |
| 逆运动学 | `arm_ctrl/kinematics/inverse_kinematics.hpp` | Eigen | 单/多初值 DLS 逆解（`FixedDLS` / `AdaptiveDLS` / `SelectiveDLS`）、全程关节限位投影（`enforce_limits`）、微秒级时间预算（`time_budget_us`） |
| 盒约束 QP 逆解 | `arm_ctrl/kinematics/box_qp_ik.hpp` | DAQP | 单初值迭代 IK：每步求解「高斯-牛顿 + 盒约束 QP」，关节限位与信赖域均为硬约束 |
| 差分逆运动学 | `arm_ctrl/kinematics/differential_ik.hpp` | Eigen | 速度级 IK：参考关节角 + 期望末端旋量 → 关节速度；可选目标位姿误差反馈、零空间姿态项与奇异诊断 |
| 关节轨迹插补 | `arm_ctrl/control/position_controller.hpp` | Ruckig | 多轴同步 `PositionControllerFor<N>`：受位置/速度/加速度/jerk 约束的平滑插补及全段极值防超程校验 |
| 笛卡尔轨迹 | `arm_ctrl/control/cartesian_trajectory.hpp` | — | 直线 + 姿态 slerp 轨迹（movep），时间缩放同时满足平移与转动运动约束 |
| 多臂安全速度 QP | `arm_ctrl/control/safety_velocity_qp.hpp` | DAQP | 同轴多臂 `MultiArmVelocityQP` 与异构多臂 `JointGroupVelocityQP`：支持关节位置/速度硬保护、单臂锁定与软/硬线性约束 |
| 导纳 / 阻抗控制 | `arm_ctrl/control/admittance_controller.hpp`、`arm_ctrl/control/impedance_controller.hpp` | Eigen | 6 维各向异性（逐方向 M/D/K）：导纳输出目标位姿与旋量（速度/漂移限幅、冻结恢复）；阻抗输出关节力矩（重力/可插拔摩擦前馈（内置库仑+粘滞与 Stribeck，可自定义）、零空间姿态项、力矩限幅） |
| 力矩速率限制 | `arm_ctrl/control/torque_rate_limiter.hpp` | — | 抑制摩擦补偿换向与模式切换引起的力矩阶跃 |
| 柔顺扩展与监督层 | `arm_ctrl/control/*`、`arm_ctrl/supervision/*` | Eigen | 外力矩观测、关节导纳、参数渐变（在线改参）、平滑摩擦；模式交接、漂移冻结、QP 门控与受约束停止 |
| 演示辅助 | `arm_ctrl/demo/joint_demo.hpp` | — | J2 正弦轨迹参考与关节 PD + 重力补偿示例 |
| URDF 导入（可选组件） | `arm_ctrl/io/urdf_model.hpp` | TinyXML2 | 任意 URDF 串联链 -> `RobotModelData<N>`；可导出为只依赖 `model_data.hpp` 的 C++ 头文件，供 core-only 下位机编译 |

详细接口签名、坐标系约定与调用示例见 [ArmControl 接口调用手册](third_party/ArmControl/ArmControl接口调用手册.md)；柔顺扩展与监督层的组合用法见 [ArmControl README](third_party/ArmControl/README.md)。

---

## 三、双臂仿真

<a id="omnibot-sim"></a>

### OmniBot 控制算法试验台（arm_sim）

`arm_sim` 在本机运行。每隔 **2 ms 仿真时间**，控制器读取 14 个关节的实际位置、速度和驱动力矩，生成下一拍指令。HAL 执行限幅和故障处理，虚拟驱动把指令转换成电机力矩，MuJoCo 再推进一步。暂停或降低播放倍率时，控制器和轨迹共用仿真时钟。试验使用内存中的虚拟驱动，无需连接板卡或 CAN 总线。

#### 编译与启动

按[依赖环境](#六依赖环境)安装仿真 SDK，准备 Python 3.9 或更高版本。场景生成只使用 Python 标准库。在仓库根目录用 PowerShell 运行以下命令。示例使用单配置构建目录 `build-release`。

```powershell
cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release -DARM_BUILD_SIMULATION=ON -DARM_MUJOCO_NATIVE_VIEWER=ON
cmake --build build-release --target arm_sim --parallel 4
.\build-release\arm_sim.exe
```

默认打开 **MuJoCo Simulate**，窗口标题为 `MuJoCo : OmniBot`。构建时，[场景生成脚本](tools/omnibot_mjcf.py)读取[整机 URDF](models/omnibot_config/description/scene.urdf)，生成 `build-release/omnibot_scene.xml`。修改 URDF 后重新构建即可。底盘、升降机构和头部固定，夹爪随手臂运动，左右臂各控制 7 轴。

模型中每轴的力矩上限为 **5 N·m**。双臂水平伸直时，两侧肩关节抵抗重力分别需要约 5.54 和 5.68 N·m，因此复位时将左右 J2 的**模型角**设为 0.85 rad（约 48.7°），其余关节为零。位置和速度模式使用近似伺服与偏置力补偿，力矩模式直接施加限幅后的控制器输出。

#### 手动施加干扰

1. 按 **F8** 进入点目标跟踪，等双臂停稳。若界面处于暂停状态，按空格继续。
2. 用鼠标左键双击前臂或夹爪，确认窗口下方出现所选连杆名称。
3. 按住 **Ctrl + 鼠标右键** 拖动施加外力，或按住 **Ctrl + 鼠标左键** 拖动施加力矩。拖动时加按 **Shift** 可以切换操作方向。下方显示外力大小（N）和力矩大小（N·m）。
4. 松开鼠标撤力，观察实际角度偏离目标多少、多久恢复。按空格暂停后可以回看运动过程。

| 原生界面操作 | 用途 |
| --- | --- |
| **F8** | 点目标跟踪。用 Ctrl + ← / → 选择关节，Ctrl + ↑ / ↓ 每次调整目标 5° |
| **F9** | 执行 6 秒双臂轨迹，依次屈肘、移动肩关节、返回起姿 |
| **F10** | 暂停并清空控制输入。用右侧 **Control** 面板手动给电机力矩，再单步或继续运行 |
| **F11** | 从起姿运行自定义算法，默认示例让左右 J4 周期性屈伸 |
| **F12** | 向终端打印关节状态、执行器输入、偏置力矩和末端位置 |
| **空格 / Backspace** | 暂停或继续 / 复位当前试验 |
| **← / → / History** | 回看历史、前进一帧或拖动历史滑块。暂停在最新帧时，→ 执行一拍控制和仿真 |
| **Joint / Watch** | 暂停时调整关节姿态，或按下标查看位置 `qpos`、速度 `qvel` 和电机输入 `ctrl` |

#### 测试自己的算法

打开 [user_control.hpp](src/simulation/user_control.hpp)，选择位置、速度或力矩模式，在 `compute()` 中读取关节反馈并填写相应指令和有效标志。轴序为左 J1～J7、右 J1～J7。角度用 rad，速度用 rad/s，力矩用 N·m。**算法、窗口下方的电机反馈和 CSV 使用电机坐标，原生 Joint 面板使用模型坐标**，左臂 J2、J4、J6 的符号相反，虚拟驱动负责转换。

修改后关闭正在运行的程序，重新构建 `arm_sim`，打开窗口按 F11。需要比较不同参数时，也可以无窗口运行。下面三个命令分别指定试验模式、仿真秒数和可选的 CSV 输出路径。

```powershell
.\build-release\arm_sim.exe --run point 4 point.csv
.\build-release\arm_sim.exe --run trajectory 8 trajectory.csv
.\build-release\arm_sim.exe --run user 10 user.csv
```

每拍记录 14 行，每行对应一个关节。`time_s` 是积分后的仿真时间，`axis` 是关节编号，`mode` 的 1、2、3 分别表示位置、速度和力矩模式。根据模式选择 `ref_rad`、`ref_rad_s` 或 `ref_Nm` 作为该拍指令，`q_rad` 和 `dq_rad_s` 是实际位置与速度，`torque_Nm` 是驱动施加的力矩。轨迹运行 8 秒时，最后 2 秒可用于观察末点保持误差。

### 学校双臂机器人系统（arm_demo）

主工程基于 `ArmControl` 完成了从模型导入到仿真闭环控制的完整链路：

1. **URDF 模型与惯性导入（`arm_ctrl::urdf` 可选组件）**
   * [urdf_model.hpp](third_party/ArmControl/include/arm_ctrl/io/urdf_model.hpp) / [urdf_model.cpp](third_party/ArmControl/src/urdf_model.cpp) 使用 TinyXML2 解析指定 `base_link -> tip_link` 串联链，自动合并 `fixed` 关节坐标变换。
   * 支持解析 `<inertial>` 并递归合并固连下游子树的刚体质量、质心与惯性张量（平行轴定理 + 特征分解转为主轴四元数），生成 `RobotModelData<N>`（若 URDF 未提供 `<inertial>` 则安全置零）。
   * `urdf_to_header` 可把导入结果导出为只依赖 `arm_ctrl/model/model_data.hpp` 的 C++ 头文件；下位机只链接 `arm_ctrl::core` 即可使用，运行时不再读取 URDF。
2. **双臂仿真与控制（`arm_demo`）**
   * [src/school_arm.hpp](src/school_arm.hpp) 封装 MuJoCo 14 轴双臂状态读取（`q`、`dq`、`bias`、`massMatrix`、左右末端位姿）与位置/力矩双模式指令下发。
   * [src/main.cpp](src/main.cpp) 从 [models/school/school.urdf](models/school/school.urdf) 加载左臂 7 轴运动学模型，驱动左臂末端保持初始朝向在 YZ 平面做圆周运动（右臂保持零位）：
     * **位置模式（`Mode::Position`）**：结合笛卡尔前馈速度与位姿反馈，通过单步 `FixedDLS` 求解关节速度，经转速上限比例缩放及 URDF 非对称限位夹持后积分下发。
     * **力矩模式（`Mode::Torque`）**：开启 `enforce_limits = true` 与 `time_budget_us = 2000.0` 调用 `inverseKinematics` 求解关节目标，再叠加 `arm.bias()` 偏置力补偿与关节 PD 力矩控制。
3. **自碰撞胶囊监控（`school_collision` / `self_collision`）**
   * [src/collision/self_collision.hpp](src/collision/self_collision.hpp) 是与 MuJoCo 解耦的几何算法库：点云球/胶囊包络拟合（PCA 主轴 + 半径扫描，可按体积收益拆两段）、线段-线段最短距离（Ericson）、胶囊表面距离（负值即穿透深度）与预筛胶囊对的逐拍监控器（构造后不再堆分配，可在实时环复用）。
   * [src/collision/school_collision.hpp](src/collision/school_collision.hpp) 把监控器接到学校模型。两臂本体使用按 STL 外形和关节限位调出的薄胶囊，圆柱两端各封一个同半径半球。直接接合处内收，末端工具、肩座和机身沿用各自的拟合方式。当前有 76 个胶囊与 2313 个有效距离对，计算时跳过同刚体、固定体之间及直接相连的段，同臂隔节连杆仍参与检查。 [关节包络对照图](docs/school_capsule_refit.png)
   * 薄胶囊用于距离提示，接合处有些 STL 表面超出包络。两个非相邻运动臂段若产生 MuJoCo 接触，窗口会另列接触信息并把对应胶囊标红。胶囊距离的着色阈值为黄 < 50 mm、红 < 20 mm。
   * `arm_demo` 每拍同步运行监控并显示包络；`collision_demo` 为独立原型演示。**注意：当前仅做检测与显示，不干预控制**——距离告警不会停机或修改指令。

---

## 四、真实机械臂接入：硬件抽象层（`arm_hal`）

[src/hal/](src/hal/) 是面向真实机械臂（当前为睿尔曼关节模块，CANFD 总线）的硬件抽象层。它**只依赖 C++17 标准库与线程库**，不依赖 MuJoCo、Eigen 或 ArmControl；配置 `-DARM_BUILD_SIMULATION=OFF` 时仍会完整编译，可直接部署到嵌入式 Linux 目标板。分层结构：

```text
上位机（Mini PC / Jetson，ABCP 协议，协议定义见第五节）
        │
        ▼
┌──────────────────────────────────────────────────────────────┐
│ ArmHal：安全状态机 + 1 kHz 实时循环 + 批量收发 + 快照发布        │
├──────────────────────────────────────────────────────────────┤
│ IJointDriver：品牌无关单关节接口（RealManJointDriver 实现）      │
├──────────────────────────────────────────────────────────────┤
│ ICanFdTransport：CANFD 传输抽象（SocketCAN / 测试环回模拟）      │
└──────────────────────────────────────────────────────────────┘
```

### 1. 统一状态与指令（[hal_types.hpp](src/hal/hal_types.hpp)）

* `JointState`：关节输出端位置 [rad]、速度 [rad/s]、力矩 [N·m]、温度 [℃]、电压 [V]、使能/故障/有效标志、实际控制模式、故障码与单调时钟采样时间戳。
* `JointCommand`：目标位置/速度/力矩（按 `mode` 只生效对应字段）、`valid` 标志与生成时间戳（用于指令超时保护）。
* `ControlMode`：`Idle` / `Position` / `Velocity` / `Torque`；`DriverStatus`：`Ok` / `Timeout` / `TransportError` / `ProtocolError` / `Rejected` / `Unsupported` / `NotInitialized`，所有驱动接口统一返回，避免布尔值掩盖失败原因。

### 2. 睿尔曼关节 CANFD 驱动（[realman_joint_driver.hpp](src/hal/realman_joint_driver.hpp)）

* 问答式协议：指令帧 CAN-ID = 模块 ID，应答 = ID + 0x100；周期伺服帧 ID+0x200（位置）/ +0x300（速度）/ +0x400（电流），统一以 ID+0x500 的 16 字节反馈帧回应；状态查询 ID+0x600 → 反馈 ID+0x700。
* 读写通过模块内存控制表完成；驱动把协议原始单位（0.0001°、0.002 RPM、mA、0.01 V、0.1 ℃）统一换算为 SI 单位（rad、rad/s、N·m、℃、V），力矩经力矩常数 [N·m/A] 由电流折算。
* 提供 16 位故障码位定义（过压/欠压/过温/过流/编码器/跟踪误差/位置阶跃等），支持故障读取与复位、工作模式切换、设零位、存 Flash，并遵守协议要求的去使能 5 ms、存 Flash 50 ms 等待间隔。
* 单次应答超时必须小于控制周期（默认 500 µs），保证一个关节超时不会吃掉整拍。

### 3. 固定周期实时循环（[realtime_loop.hpp](src/hal/realtime_loop.hpp)）

* 单调时钟时基，按固定周期反复调用无状态回调；Windows 下使用高精度可等待定时器 + 自旋补齐，并可提升线程/进程优先级。
* 统计周期抖动（最大/最小周期）、超时次数与单拍执行耗时，运行时可修改控制周期（下限 100 µs，下一拍生效且不产生追赶突发）。
* 实时线程启动后不分配堆内存、不加锁；回调同样受此约束。

### 4. HAL 门面与安全约束（[arm_hal.hpp](src/hal/arm_hal.hpp)）

**安全状态机**：只有 `Ready` 允许下发运动指令，其余状态一律只读监测。

```text
Uninitialized --initializeAll()--> Idle --enableAll()--> Ready --disableAll()--> Idle
Ready --通信超时/驱动器故障/状态过期/指令异常--> Fault
任意状态 --emergencyStopAll()--> EmergencyStop
Fault / EmergencyStop --clearSafetyTrip()--> Idle
```

**单拍流程**：外部安全请求（急停/去使能）→ 反馈有效性与数据年龄检查 → 周期回调计算指令 → 指令超时/数值检查与安全限幅 → 批量或逐关节下发并取回反馈 → 无锁三缓冲发布状态与通信统计快照。

**指令安全约束**（`ArmHalConfig::limits[]`，逐关节配置）：

* 位置模式：按非对称限位夹持；速度模式：对称幅值限幅 + 相邻两拍变化不超过 `max_acceleration × 周期`；
* 位置边界拥有最终否决权：按「含控制延迟的制动距离」收缩速度，要求 `|v|·T + v²/(2a) + margin ≤ 剩余行程`，解析解 `v_max = -aT + √(a²T² + 2a(d − margin))`；其中 `T = control_delay_s + 实测状态年龄`，不重复计算已测行程；
* 力矩模式：幅值限幅；指令超时（`command_timeout_ns`）按 `Hold`（沿用上一拍有效指令）或 `Stop`（安全停机）策略处理；
* 连续通信失败超过 `max_comm_failures`、状态年龄超过 `state_max_age_ns` 或驱动器故障时进入 `Fault`，全部去使能。

**通信策略**：

* 批量异步通道：先向全部关节下发指令帧，再统一收帧并按 CAN-ID 分发；要求所有驱动共享同一条传输链路，否则自动退回逐关节一问一答。
* 诊断轮询异步化：每 `diagnostics_interval_cycles` 拍向一个关节（轮流）发起状态查询（温度/电压），只发不等，应答由接收循环顺带吸收，不占用控制周期等待预算。
* `commStats()` 提供逐关节通信耗时（最近/最大/累计）用于定位拖慢周期的关节。

**并发与实时性**：实时线程是驱动对象的唯一调用者；对外状态快照与外部注入指令均通过无锁三缓冲交换，实时线程从不获取锁；非实时侧多读者由互斥量串行化。实时循环运行期间，读状态、刷新诊断等非周期接口返回 `Rejected`，使能/初始化等必须停机后调用。

### 5. 验证程序与板上工具

| 程序 | 说明 |
| --- | --- |
| `hal_test` | 在环回模拟总线上核对睿尔曼协议打包/解析、单位换算、单关节驱动接口、多关节统一 HAL 与 1 kHz 循环行为；实时性指标仅在 Release 构建下校验 |
| `ik_hal_integration_test` | 差分 IK 输出关节速度 → HAL 限幅/加速度/制动约束 → 驱动伺服帧 → 环回反馈 → 正运动学末端速度，验证整链收敛与约束行为 |
| `hal_no_heap_test` | 链接器 `--wrap` 拦截 `malloc/calloc/realloc/operator new`，要求实时循环运行期分配次数为 0（仅 MinGW x64 构建） |
| `board_probe` | 板上**只读**探针：Linux SocketCAN 初始化单个关节并周期读取状态；不使能、不发运动指令、不修改参数 |
| `board_build.sh` | RK3506（armv7l，无 CMake）板上直接 `g++` 编译探针、小范围移动测试与 ABCP 服务的脚本 |
| [`gripper_force_control.py`](tools/gripper_force_control.py) | 读取 GEN4 高速板四槽合力，以夹爪全开为位置和接触力基准 |

在接有高速板的 Mini PC 上运行下列命令，Python 环境需有 PySerial 和串口读取权限。

```bash
python3 tools/gripper_force_control.py monitor --seconds 5
python3 tools/gripper_force_control.py hold --side right --slot "$SLOT" --max-close "$MAX_CLOSE" --target 1.0 --speed 5
```

`SLOT` 是已经按压验证的物理槽号（1–4），`MAX_CLOSE` 是已经核实的机械闭合上限（全开为 0%，全闭为 100%）。`hold` 在全开时用 2 秒 Fz 中位数建立力零点，默认进入容差后保持 5 秒，然后回到全开。`--target` 的单位是 N，`--drive-force` 是驱动力度档位（20–100%）。左爪使用 `--side left --url` 指向可达的、已连接实机的网页网关。

高速板接在 Windows 时，使用 `python tools/gripper_force_control.py --port COM3 monitor --seconds 5`，端口号以本机枚举为准。右爪桥需要经 Mini PC 转发时，在单独的终端运行 `ssh -N -L 17900:192.168.3.182:7900 minipc`，在原控制命令的 `hold` 参数中增加 `--url http://127.0.0.1:17900`。

环回模拟传输（[tests/realman_loopback_transport.hpp](tests/realman_loopback_transport.hpp)）在内存中模拟 CANFD 总线与若干关节模块（寄存器读写、伺服指令与反馈、状态查询、故障注入、应答丢弃），可在无硬件环境验证全部驱动与实时循环行为。

---

## 五、ABCP V1.0 与网页上位机

[src/communication/upper/protocol/upper_protocol.hpp](src/communication/upper/protocol/upper_protocol.hpp) 定义了 ArmBot 上位机通信协议 V1.0 的线路格式、消息类型与安全规则。[网页上位机](tools/upper-web/README.md)可通过 ABCP 显示双臂关节遥测，并在位置模式下进行单轴点动。RK3506 实机服务端 [tools/abcp_board_service.cpp](tools/abcp_board_service.cpp) 已在双臂执行板上运行，并直接控制左夹爪。

* **通道布局**：TCP 5700 管理通道（HELLO/心跳/能力与状态查询/模式与使能请求/夹爪指令/执行结果/故障事件）；UDP 5701 运动指令（14 关节位置或速度目标，最新值语义）；UDP 5702 状态反馈（50 Hz 运动遥测 / 10 Hz 夹爪遥测 / 1~5 Hz 关节诊断 / 10~50 Hz 系统诊断）。
* **夹爪扩展**：`0x0040` 夹爪指令（TCP，16 字节负载：手号/速度/力度/保留 + f64 目标开度）；`0x0203` 夹爪遥测（UDP，40 字节负载：在线与运动标志、错误码、开度/目标/力度、反馈年龄）。两组消息暂由板端服务与网页网关定义（[tools/abcp_board_service.cpp](tools/abcp_board_service.cpp)、[tools/upper-web/abcp.mjs](tools/upper-web/abcp.mjs)），尚未并入 `upper_protocol.hpp`。页面提供左/右两个夹爪面板：
  - **左夹爪**：由板端服务经 RS-485 Modbus RTU 直接控制（`/dev/ttyS4`，115200 8N1，从站 1，寄存器映射与换算依据厂商驱动反汇编，见 [tools/gripper_modbus.hpp](tools/gripper_modbus.hpp)）。
  - **右夹爪**：由 3.182 板上自研的 Python Modbus 桥（[tools/gripper_modbus_bridge.py](tools/gripper_modbus_bridge.py)，systemd 单元 `armbot-gripper`）直接控制（`/dev/ttyS3`，从站 2），对网关暴露 `http://<板>:7900` 的 `/state`、`/move`、`/init`；厂商 `parm-gripper` 服务已停用并禁用。
  - **TG9801 实机要点**：位置指令约 2.5 s 无刷新后设备会自行缓慢闭合，桥按 10 Hz 周期性重发当前目标；写 `0x000E=1` 会触发回零（先闭合再全开），正常控制不写，仅在设备重新上电后通过 `/init` 显式触发；设备到位死区约 ±1%。
  - **实测性能（右爪，115200 8N1）**：位置反馈与指令重发 20 Hz（参数块/力度回读 10 Hz），HTTP 指令到首次运动约 20 ms；位置寄存器分辨率 0.1%（满行程），0.2% 步进可稳定执行，重复定位约 ±0.4%，到位死区 ±1%；速度档位 1–100%，最大约 32%/s（≥50% 饱和），40% 行程耗时 1.26 s（速度 100）至 2.14 s（速度 5）。网页滑块已支持 0.1% 分辨率。

* **线路格式**：统一 32 字节包头（magic、版本、消息类型、负载长度、序号、会话 ID、时间戳）+ 负载 + CRC32C；控制类消息（全部 TCP 消息与两条 UDP 运动指令）附加 32 字节 HMAC-SHA256 认证标签；UDP 单包总长不超过 1200 字节。
* **会话规则**：白名单内的 Mini PC 才能申请会话（Jetson 仅观测），HELLO 认证成功后由 RK3506 分配 `session_id`；TCP 断开立即废止会话与运动权限；UDP 运动指令必须携带有效会话、序号严格递增、旧包/重包丢弃，并按本地收到时刻计算有效期；超时进入本地受控停止，重连后不自动恢复旧运动。
* **联调约定**：CRC32C 使用标准 Castagnoli，HMAC-SHA256 覆盖包头与负载（共享密钥两端配置）；14 轴顺序为左臂 J1~J7、右臂 J1~J7，网关与板端对左臂 J2/J4/J6 统一按 URDF 方向处理符号；遥测为板卡向网关单播。详见 [tools/upper-web/README.md](tools/upper-web/README.md)。
* 遥测负载只带 CRC 不带认证标签；安全状态码与 `ArmHal::SafetyState` 一一对应。

---

## 六、依赖环境

* **编译器与工具链**：支持 C++17 的编译器（Windows MinGW-w64 GCC / MSVC 或 Linux GCC/Clang）、CMake >= 3.20、Ninja
* **算法库依赖**：`Eigen3`、`RBDL`、`Ruckig`（>= 0.19）、`DAQP`；`tinyxml2` 仅在使用可选 URDF 组件时需要
* **HAL 依赖**：仅 C++17 标准库与线程库；SocketCAN 传输仅在 Linux 有效（其他平台编译为空实现，便于在 Windows 上做编译检查）
* **仿真依赖（可选）**：Windows MuJoCo 4.0.1 SDK（需要 SDK 内的 `simulate/` 源码）、GLFW 3.5.1；构建目录首次配置时下载并校验官方查看器使用的 LodePNG。若只用精简窗口，配置 `-DARM_MUJOCO_NATIVE_VIEWER=OFF`；只构建计算、HAL 与导入模块（含不依赖 MuJoCo 的测试）时使用 `-DARM_BUILD_SIMULATION=OFF`。找不到 SDK 内的 `simulate/` 源码时配置会给出警告并自动降级为精简窗口；离线环境可用 `-DFETCHCONTENT_SOURCE_DIR_LODEPNG=<已下载的 lodepng 源码目录>` 跳过下载。

---

## 七、构建与运行

### 1. Windows 本地快速启动

工程根目录提供了 [run.cmd](run.cmd)（依赖统一由共享环境脚本 `C:\coding\env\env.cmd` 提供，换机器只需修改该脚本）：

```cmd
run.cmd
```

也可在 VS Code 中使用 `.vscode/tasks.json` 预置任务直接进行增量编译或启动仿真。

### 2. 标准 CMake 构建

```bash
# 完整构建（含 MuJoCo 仿真 demo、URDF 导入库、HAL 与全部验证程序）
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build

# 若部署至嵌入式 Linux（不需要 MuJoCo/GLFW），关闭仿真目标：
# HAL、URDF 导入与不依赖 MuJoCo 的验证测试仍会构建，可直接在目标板上使用
cmake -S . -B build-ctrl -G Ninja -DCMAKE_BUILD_TYPE=Release -DARM_BUILD_SIMULATION=OFF
cmake --build build-ctrl
```

本工程根配置会打开 `ARM_CTRL_BUILD_URDF`，从而构建 `arm_ctrl::urdf` 和 `urdf_to_header`；单独构建 ArmControl 时该选项默认关闭，core-only 工程完全不依赖 TinyXML2。生成的模型头文件可以直接编译进只链接 `arm_ctrl::core` 的程序，运行时不需要 URDF 文件。

> 若依赖安装在非默认位置，可通过 `-DARM_ENV_ROOT=...` 或分别传入 `-DEigen3_DIR=...`、`-Dtinyxml2_DIR=...`、`-DRBDL_DIR=...`、`-DCUSTOM_RBDL_PATH=...`、`-Druckig_DIR=...`、`-Ddaqp_DIR=...`、`-DLAB_SDK=...` 指定。

### 3. 运行应用与验证程序

```bash
# 1. 启动官方 MuJoCo Simulate 窗口（默认场景可省略）
./build/arm_demo models/school/scene.xml

# 2. 打印 MuJoCo 模型关节范围、力矩上限与初始状态
./build/arm_demo models/school/scene.xml --info

# 3. 离屏运行 1.6 s 并导出 PPM 预览截图
./build/arm_demo models/school/scene.xml --preview preview.ppm

# 4. 校验左右 7 轴臂 URDF 导入与零位正运动学
./build/school_urdf_fk

# 5. 运行 URDF 惯性解析、固定子树平行轴合并与动力学测试
./build/urdf_inertia_test

# 6. 启动自碰撞监控原型演示（胶囊包络 + 最近距离统计）
./build/collision_demo models/school/scene.xml

# 7. 自碰撞监控验证（解析距离、相邻限位间隙、非相邻碰撞与单拍耗时）
./build/self_collision_test

# 8. 验证生成头文件可在仅链接 arm_ctrl::core 的程序中直接使用
./build/generated_model_test

# 9. HAL 全链路验证（环回模拟总线，无需硬件与 MuJoCo；Release 下校验实时性）
./build/hal_test

# 10. 差分 IK + HAL + 睿尔曼驱动整链验证
./build/ik_hal_integration_test

# 11. 实时线程零堆分配验证（仅 MinGW x64 构建产出）
./build/hal_no_heap_test

# 12. 板上只读探针（Linux SocketCAN；不使能、不发运动指令）
./build/board_probe --iface can0 --id 1 --count 10 --interval-ms 50

# 13. URDF 变更后重新生成左右臂模型头文件（写入 models/school/generated/）
cmake --build build --target regenerate_school_models

# 14. 手工导出任意构型的模型头文件
./build/third_party/ArmControl/urdf_to_header --urdf models/school/school.urdf \
    --base base_link --tip left_eef --dof 7 \
    --out models/school/generated/left_arm_model.hpp \
    --namespace school_model --symbol left_arm
```

在 RK3506 目标板上没有 CMake 时，可用 [tools/board_build.sh](tools/board_build.sh) 直接编译板上工具（只读探针、小范围移动测试与 ABCP 服务）：`sh board_build.sh`，产物在 `build/`。

**学校双臂演示的官方仿真窗口**（OmniBot 的快捷键见[控制算法试验台](#omnibot-sim)）

| 操作 | 用途 |
| --- | --- |
| `Space`、`Backspace`、`-` / `=` | 暂停或继续、复位、降低或提高仿真倍率 |
| 暂停时按 `→` / `←`，或拖动 **History** | 前进一拍、回看历史。回到最新帧后，`→` 执行一拍当前控制 |
| `F8` / `F9` / `F10` | 位置控制 / 力矩控制 / 手动控制。进入手动模式会暂停并清除控制器的执行器输入 |
| **Joint** / **Control** | 暂停时拖动 Joint 摆姿。手动模式下通过 Control 设置电机输入 [N·m]，再按 `→` 或 `Space` |
| `F11` / `F12` | 开关项目胶囊与距离文字 / 向终端打印关节、执行器输入和末端位置 |
| `F3` / `F4` | 查看求解器与计时图 / 左右末端世界系 XYZ 传感器柱状图，前 3 项为左臂 |
| **Watch** | 按数组下标查看 `qpos`、`qvel`、`ctrl` 或 `sensordata` 等 MuJoCo 数据 |
| **Physics** / **Rendering** / **Visualization** | 调整仿真与渲染选项、显示关节轴和接触点/力。胶囊距离由项目独立计算 |
| `F1`、`Tab` / `Shift+Tab`、`Ctrl+P` | 官方帮助、显示或隐藏左右面板、保存截图 |

项目控制器与启动时的场景绑定。编辑 XML 后重启程序即可读取更新；单独检查任意模型时，可用 SDK 内的 `bin/simulate.exe` 打开文件。若需要轻量显示，可用 `run.cmd --simple`，沿用 `1` / `2`、`R`、`P` 和 `Esc` 快捷键。实时运行优先使用 Release 构建，便于给胶囊距离计算和渲染留出时间。

手工调整胶囊及其他参考几何可用 [碰撞几何工作台](tools/capsule-editor/README.md)。工具将学校模型和当前胶囊表打包为可离线打开的 HTML。

---

## 八、运行 `ArmControl` 核心库全量单元测试

当通过主工程 `add_subdirectory` 构建时，默认不会编译 `ArmControl` 自带的单元测试。若修改了计算库源码，建议独立构建并运行全部 15 项核心模块测试（涵盖模型/IK/插补/QP/导纳阻抗/柔顺扩展/监督层）；启用 URDF 组件时另有 `urdf_model` 测试，MinGW x64 下还有基于 `EIGEN_RUNTIME_NO_MALLOC` 与链接器 `--wrap` 的实时零堆分配校验：

```bash
cmake -S third_party/ArmControl -B build-armctrl-test -G Ninja -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=ON
cmake --build build-armctrl-test
ctest --test-dir build-armctrl-test --output-on-failure
```

---

## 九、开发规范

新增或修改代码、测试时，请遵循 [AGENTS.md](AGENTS.md) 中的目录组织约定（主源码放 `src/`，独立测试放 `tests/`）及强制中文注释规范。
