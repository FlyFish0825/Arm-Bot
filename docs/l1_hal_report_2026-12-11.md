# Arm-Bot L1 硬件抽象层架构与实现报告

日期：2026-12-11
范围：`src/hal/` 的全部源码、对外接口、内部实现、线程与实时性设计、测试与实测数据。
定位：L1 是**异步、非阻塞、只负责硬件通信与数据搬运**的底层层。

---

## 1. 设计原则

1. **只搬运，不做策略**：L1 负责发送、接收、时间戳、有效性、漏帧与通信质量统计；
   通信异常原样报告，是否降级/制动/停机由 L3 决定。
2. **控制线程绝不等硬件**：反馈接收走异步线程 + 缓存，控制拍零超时取帧；
   实时拍内不执行任何 `transact`（等应答）操作：
   - 模式切换只在循环停止时通过 `setModeAll()` 预设；发送时模式不符则降级为查询并计数；
   - 去使能/急停采用“只发不等”，失败仅报告，guard 期内直接跳过发送；
   - 使能/清障/切模式请求运行中一律拒绝，只在停循环时同步执行；
   - 诊断查询只发不等，guard 期内跳过。
3. **固定内存、零堆分配**：全部缓冲定长预分配，实时线程不分配堆内存（有专门测试验证）。
4. **最新值优先**：周期性设定值用单槽 mailbox，新指令替换未被取走的旧指令，
   避免通信落后时电机执行过时指令；管理操作走有界 FIFO。
5. **数据契约稳定**：上层只依赖 `JointState/JointCommand/CommandFrame/FeedbackFrame/IoDiagnostics`，
   不感知 CAN FD、RS485、驱动器品牌。
6. **急停独立**：软件通信机制不能替代独立硬件急停通路。

**过渡说明**：当前 `ArmHal` 内仍保留安全状态机（`SafetyState`）、通信失败自动去使能、
指令过期 `Hold/Stop` 策略，属于历史设计，板端 ABCP 服务依赖这些行为。
按“L1 只报告、L3 决策”的目标，这些策略后续应上移到 L3；在此之前，
`ArmHal` 应视为 **L1+L3 合并体**。

---

## 2. 总体架构

### 2.1 分层与模块关系

```
┌─────────────────────────────────────────────────────────────┐
│ L2 控制算法 / L3 状态管理 / L4 上位机                        │
│   只使用：CommandFrame / FeedbackFrame / IoDiagnostics       │
│            HardwareRequest / TripInfo / HalSnapshot          │
└──────────────────────────▲──────────────────────────────────┘
                           │ 非阻塞提交 / 非阻塞读取
┌──────────────────────────┴──────────────────────────────────┐
│ ArmHal（机器人门面，L1 对外边界）                             │
│   · 14 轴统一管理、按传输链路分组                             │
│   · 指令 mailbox（三缓冲，最新值优先，序号/截止时间）          │
│   · 硬件请求 FIFO（SPSC，16 槽，一拍一条）                    │
│   · 状态三缓冲快照、通信诊断计数、过渡期安全状态机             │
└──────────┬───────────────────────────────────┬──────────────┘
           │ 每拍调用                          │ 每拍取帧
┌──────────▼─────────────┐        ┌────────────▼──────────────┐
│ RealtimeLoop           │        │ ICanFdTransport            │
│ 固定周期/优先级/绑核     │        │  · SocketCanFdTransport    │
│ 超时重对齐/统计         │        │  · 异步 RX 线程 + SPSC 环   │
└──────────┬─────────────┘        │  · 帧时间戳 / 丢帧计数      │
           │ sendCommand/parseFeedback                ▲
┌──────────▼─────────────────────────────────────────┴──────┐
│ IJointDriver（MotorDriver 边界）                            │
│   · RealManJointDriver：CANFD 协议、寄存器、单位换算、模式    │
│   · 后续品牌只需新增实现，不改 HAL/上层                       │
└─────────────────────────────────────────────────────────────┘
```

### 2.2 文件清单

| 文件 | 职责 |
| --- | --- |
| `src/hal/hal_types.hpp/.cpp` | `JointState`、`JointCommand`、`ControlMode`、`DriverStatus` |
| `src/hal/joint_driver.hpp` | `IJointDriver` 单关节驱动接口 |
| `src/hal/realman_joint_driver.hpp/.cpp` | 睿尔曼 CANFD 驱动实现 |
| `src/hal/can_transport.hpp/.cpp` | `CanFdFrame`、`ICanFdTransport` |
| `src/hal/socketcan_transport.hpp/.cpp` | Linux SocketCAN CANFD 实现与异步收帧 |
| `src/hal/realtime_loop.hpp/.cpp` | 固定周期实时调度器 |
| `src/hal/triple_buffer.hpp` | 单写者/单读者无锁三缓冲 |
| `src/hal/arm_hal.hpp/.cpp` | 机器人门面、mailbox、请求队列、诊断、快照 |
| `src/hal/hal_time.hpp` | 单调时钟工具 |
| `src/hal/force_sensor.hpp` | 六维力接口预留（无实现、未接入流程） |

### 2.3 线程模型

| 线程 | 创建方 | 优先级/绑核 | 职责 |
| --- | --- | --- | --- |
| 控制线程 | `RealtimeLoop::start` | `SCHED_FIFO`（服务用 40），可绑 CPU | 单拍流水线：收帧、请求、计算、约束、下发、发布 |
| 收帧线程 | `SocketCanFdTransport::startAsyncReceiver` | `SCHED_FIFO 39`，可绑 CPU | `poll` 套接字、打时间戳、写 SPSC 环形缓存 |
| 调用线程（L2/L3/L4） | 上层 | 普通线程 | 提交指令帧/请求、读取反馈与诊断 |

收帧优先级低于控制线程：控制拍可随时打断收帧，收帧在控制线程睡眠期间运行。
时间基准统一为 `std::chrono::steady_clock`，不受系统时间调整影响。

### 2.4 单拍执行流水线（`ArmHal::cycleStep`）

1. 处理外部急停/去使能标志（原子交换，无锁）。
2. **取帧**（管线模式）：零超时取走全部已到反馈，更新状态、新鲜度、漏帧。
3. **执行一条非阻塞硬件请求**（若有）：当前只可能是去使能（只发不等）；
   使能/清障/切模式不会进入实时队列。
4. **有效性检查**（仅 `Ready`）：连续通信失败、驱动故障、反馈过期。
5. **生成指令**：外部指令帧（校验序号/截止时间）或周期回调。
6. **指令安全约束**：有限性、超时策略、位置/速度/加速度/制动距离/力矩限幅。
7. **诊断轮询**：每 N 拍向一个关节发状态查询（只发不等）。
8. **下发**：管线错峰发送 / 批量先发后收 / 逐关节同步退路。
9. 数据接收完成回调 → 发布三缓冲快照。

---

## 3. 数据契约

### 3.1 `JointState`（单关节状态，SI 单位）

| 字段 | 含义 | 单位/取值 |
| --- | --- | --- |
| `position` | 关节输出端实测位置 | rad |
| `velocity` | 关节输出端实测角速度 | rad/s |
| `torque` | 电流折算力矩；未配置力矩常数时为 0 | N·m |
| `temperature` / `voltage` | 驱动器温度 / 电压 | ℃ / V |
| `enabled` | 驱动器使能状态 | bool |
| `fault` / `fault_code` | 是否有故障 / 原始错误码 | bool / uint16 |
| `valid` | 本拍数据是否有效 | bool |
| `mode` | 驱动器实际工作模式 | `ControlMode` |
| `timestamp_ns` | 数据采样时刻（单调时钟） | ns |
| `missed_cycles` | 连续未收到预期反馈的拍数，收到清零 | 拍（HAL 维护） |

### 3.2 `JointCommand`（单关节指令）

`position [rad]`、`velocity [rad/s]`、`torque [N·m]`、`mode`、`valid`、`timestamp_ns`。
只有与 `mode` 对应的字段生效；`valid=false` 表示本拍不下发运动指令（发状态查询）。

### 3.3 `CommandFrame`（整机指令帧）

| 字段 | 含义 |
| --- | --- |
| `sequence` | 指令序号，从 1 单调递增；0 非法 |
| `timestamp_ns` | 生成时刻 [ns] |
| `deadline_ns` | 失效时刻 [ns]；0 表示不检查 |
| `joints[kMaxHalJoints]` | 各关节指令，按 `jointCount()` 有效 |

整帧提交保证左右臂指令来自同一控制时刻。单槽 mailbox 最新值优先。

### 3.4 `FeedbackFrame`（整机反馈帧）

| 字段 | 含义 |
| --- | --- |
| `snapshot_sequence` | 快照序号，每发布一次 +1 |
| `valid_mask` | bit i = 关节 i 最近一次反馈有效（≤16 轴） |
| `timestamp_ns` | 快照发布时刻 [ns] |
| `joints[]` | 各关节 `JointState`（含 `missed_cycles`） |

### 3.5 `IoDiagnostics`（通信诊断聚合）

| 字段 | 来源 |
| --- | --- |
| `tx_frames` | 发送尝试累计（伺服/查询/寄存器写） |
| `rx_frames` | 成功解析的反馈帧累计 |
| `tx_errors` | 发送失败累计 |
| `rx_timeouts` | 预期反馈未到达累计（按关节拍） |
| `crc_errors` | 恒为 0：睿尔曼协议无应用层 CRC（CAN 硬件 CRC） |
| `sequence_gaps` | 指令帧序号缺口累计 |
| `dropped_commands` | 未被取走即被新帧替换的指令帧数 |
| `expired_commands` | 因 deadline 过期被丢弃的指令帧数 |
| `last_tx_sequence` | 最近进入下发流程的指令序号 |
| `last_ack_sequence` | 恒为 0：当前协议无指令确认 |
| `consecutive_misses` | 读取时全部关节中的最大连续漏帧拍数 |
| `rx_dropped_frames` | 传输层环形缓存丢帧数（扩展字段） |

### 3.6 `HardwareRequest` / `SubmitResult`

`HardwareRequestKind`：`Enable / Disable / ResetFault / SetMode`；`SetMode` 时 `mode` 生效。
`SubmitResult`：`Accepted / ReplacedPending / QueueFull / NotRunning / Invalid`。

### 3.7 `TripInfo` / `TripReason`

原因：`EmergencyStop / DriveFault / CommunicationTimeout / StateStale /
CommandExpired / CommandInvalid`；含触发关节下标与发生时刻。
只保留首次事件，`clearSafetyTrip()` 清除。

### 3.8 `HalSnapshot`

`states[] + comm[] + safety + timestamp_ns + snapshot_sequence`，一次读取拿到一致性视图。

---

## 4. 接口规范

### 4.1 `IJointDriver`（MotorDriver 边界）

| 方法 | 语义 | 调用线程/阻塞 |
| --- | --- | --- |
| `initialize()` | 建链、校验 ID/型号、清 IAP、建立缓存 | 非实时，允许阻塞 |
| `enable()` | 清错、切位置模式、写使能并回读确认 | 仅停循环，允许阻塞（约 50 ms 上限） |
| `disable()` | 写去使能帧后立即返回，之后 5 ms guard | 只发不等，可入实时队列 |
| `readState()` | 状态查询 + 速度寄存器补读 | 非实时 |
| `setPosition/setVelocity/setTorque` | 写目标寄存器（模式不符时自动切换） | 非实时 |
| `readFault()` / `resetFault()` | 读错误码 / 写清错标志 | 非实时 |
| `emergencyStop()` | 写去使能帧并本地锁定，立即返回 | 只发不等，实时可用 |
| `exchange()` | 同步一问一答（非实时退路） | 非实时 |
| `sendCommand()` | **非阻塞**下发一帧；模式不符降级为状态查询，绝不同步写 0x30 | 实时线程 |
| `parseFeedback()` | 解析 0x500/0x700 反馈帧，返回 Servo/State/None | 实时线程，无阻塞 |
| `transport()` | 暴露总线，供 HAL 统一收帧 | 任意 |
| `queryDiagnostics()` / `sendDiagnosticsQuery()` | 同步/异步诊断查询 | 非实时 / 实时（只发） |
| `setMode()` / `supportsMode()` | 显式模式切换（同步等应答）/ 本地能力查询 | 停循环时 / 任意 |
| `mode()` / `jointId()` / `setReplyTimeoutUs()` | 缓存查询与超时配置 | 任意 |

### 4.2 `ICanFdTransport`（BusManager 边界）

| 方法 | 语义 |
| --- | --- |
| `open()` / `close()` / `isOpen()` | 链路生命周期 |
| `send(frame, timeout_us)` | 发送一帧（SocketCAN 原始套接字写入不阻塞） |
| `receive(frame, timeout_us)` | 接收一帧；0 表示立即返回 |
| `receiveTimed(frame, rx_ns, timeout_us)` | 接收并返回收帧时间戳 |
| `startAsyncReceiver()` / `stopAsyncReceiver()` | 启动/停止内部收帧线程 |
| `flushReceive()` | 丢弃已到旧帧（最多 256 帧） |
| `droppedFrames()` | 累计丢帧计数（默认 0） |

### 4.3 `ArmHal` 对外接口

| 接口 | 语义 | 阻塞性 |
| --- | --- | --- |
| 构造 `ArmHal(config, drivers, n)` | 配置、分组、下发超时 | 启动前 |
| `initializeAll()` | 初始化全部驱动 | 需停循环 |
| `enableAll()` / `resetFaultAll()` / `setModeAll()` | 同步管理操作 | 需停循环，运行中返回 `Rejected` |
| `disableAll()` / `emergencyStopAll()` | 登记请求，下一拍执行 | 非阻塞（任意线程） |
| `start(callback,user)` / `stop()` | 启停实时循环；启动前预读状态 | 允许阻塞 |
| `submitCommandFrame(frame)` | 提交整机指令帧（序号/截止时间） | **非阻塞** |
| `readFeedbackFrame(frame)` | 读反馈帧 + 漏帧统计 | **非阻塞**（三缓冲） |
| `ioDiagnostics()` | 读诊断聚合 | **非阻塞**（原子） |
| `trySubmitRequest(request)` | 提交管理请求：运行中仅接受 `Disable`；其余停循环同步执行 | **非阻塞** |
| `lastRequestStatus()` / `lastRequestKind()` | 最近请求结果 | 非阻塞 |
| `copyStates()` / `copySnapshot()` | 读状态/统一快照 | 非阻塞（读侧互斥） |
| `tripInfo()` / `safetyState()` / `safetyTripped()` | 安全事件与状态 | 非阻塞 |
| `commStats(i)` / `stats()` / `rxDroppedFrames()` | 统计 | 非阻塞 |
| `setPeriod()` | 运行中改周期，下一拍生效 | 任意线程 |
| `clarifySafetyTrip()`（`clearSafetyTrip`） | 解除锁定并清事件信息 | 任意线程 |

读侧用 `reader_mutex_` 串行化多个非实时读者；实时线程从不获取该锁。

### 4.4 `RealtimeLoop`

- 配置：`period_s`（<100 µs 按 100 µs）、`thread_priority`（Linux `SCHED_FIFO`）、
  `cpu_affinity`、`spin_margin_ns`（默认 50 µs）。
- 统计：周期数、超时数、最大/最小周期、最大/累计单拍耗时。

---

## 5. 内部实现细节

### 5.1 睿尔曼 CANFD 协议（`realman_joint_driver.cpp`）

**帧 ID 约定**（模块 ID 为 1~30）：

| 功能 | CAN-ID | 数据 |
| --- | --- | --- |
| 寄存器读/写 | `ID` | `[0x01/0x02, index, count, ...]` |
| 读/写应答 | `ID+0x100` | 回显类型/索引 + 数据/成功标志 |
| 位置/速度/电流伺服 | `ID+0x200/0x300/0x400` | 4 字节 int32 小端目标值 |
| 伺服反馈 | `ID+0x500` | 16 字节：电流/速度/位置/使能/错误 |
| 状态查询 | `ID+0x600` | 空 |
| 状态反馈 | `ID+0x700` | 16 字节：错误/电压/温度/使能/位置/电流 |

**寄存器与单位**：

| 寄存器 | 含义 | 单位 |
| --- | --- | --- |
| `0x01/0x02/0x03` | ID / 型号 / 固件版本 | — |
| `0x04` | 错误代码 | 位定义 |
| `0x05` / `0x06` | 电压 / 温度 | 0.01 V / 0.1 ℃ |
| `0x0A` / `0x0B` | 使能 / 上电使能 | 1/0 |
| `0x0C` / `0x0E` / `0x0F` | 存 Flash / 置零 / 清错 | 写 1 触发 |
| `0x10/0x11` | 当前电流（32 位，低字在前） | 配置单位（1 mA 或 2 mA） |
| `0x12/0x13` | 当前速度（32 位） | 0.02 RPM/LSB |
| `0x14/0x15` | 当前位置（32 位） | 0.0001°/LSB |
| `0x30` | 工作模式 | 1 电流 / 2 速度 / 3 位置 |
| `0x32/0x33` | 目标电流 | 配置单位 |
| `0x34/0x35` | 目标速度 | 0.002 RPM/LSB |
| `0x36/0x37` | 目标位置 | 0.0001°/LSB |

**关键流程**：

- `initialize()`：必要时打开链路 → 读 ID 校验 → 读型号/固件（可校验期望型号）→
  写 `0x49=0` 清 IAP → 缓存模式/故障/使能。
- `enable()`：读故障，非 0 则清错并复查；模式为 `Idle` 时切位置模式；
  写使能=1 后**回读轮询**（最多 10 次 × 5 ms，约 50 ms）。仅停循环时使用。
- `disable()` / `emergencyStop()`：通过 `sendWriteNoReply()` **只发不等**，
  设置 5 ms guard；急停额外锁定 `estopped_`，之后运动指令一律 `Rejected`，
  直到重新 `enable()`。发送失败只报告，不重试、不等待。
- `sendCommand()`：运动许可 = `valid && enabled && !estopped && mode != Idle`；
  力矩模式要求 `torque_constant > 0`，否则降级状态查询；
  **模式不符时降级为状态查询，不同步写 `0x30`**；
  guard 期内直接返回、不发送也不等待；否则写 4 字节伺服帧或空状态查询帧。
- `sendDiagnosticsQuery()`：只发不等；guard 期内直接跳过。
- `parseFeedback()`：`0x500` 解析电流/速度/位置/使能/错误，温度电压沿用缓存；
  `0x700` 解析错误/电压/温度/使能/位置/电流，速度置 0 并更新温度电压缓存。
- `transact()`（仅非实时路径）：先等 guard，再发送；循环收帧直到期望 ID 或超时；
  寄存器应答共用 `ID+0x100`，因此额外校验**命令字与索引**，
  自动跳过此前 fire-and-forget 写入遗留的旧应答；
  **总线上其他模块的帧会被丢弃**——周期反馈不走 `transact`。
- 单位换算集中在一组纯函数中（位置/速度/电流↔力矩），全部四舍五入并钳位到 int32。

### 5.2 SocketCAN 传输（`socketcan_transport.cpp`）

- `open()`：`PF_CAN/SOCK_RAW/CAN_RAW` + `bind(ifindex)` + `CAN_RAW_FD_FRAMES=1`。
- `send()`：11 位标准帧，按字节数映射 DLC，`write(CANFD_MTU)`，BRS 可选。
- `readSocket()`：兼容 CANFD（`CANFD_MTU`）与经典 CAN（`CAN_MTU`）两种长度；
  收帧时刻取 `steadyNowNs()`。
- 异步接收：RX 线程 `poll(fd, 50 ms)`，`SCHED_FIFO 39`，可绑核；
  写 4096 项 SPSC 环形缓存（`uint32` 单调 head/tail，索引取模）；
  缓存满时**丢最新帧**并累加 `rx_dropped_`。
- `receiveTimed()`：异步模式从缓存弹出，无帧则 100 µs 粒度睡眠到超时；
  同步模式以 `poll(0)` + 100 µs 睡眠轮询。超时为 0 时只做一次非阻塞检查。
- `flushReceive()` 默认实现：零超时最多丢 256 帧，防止异常实现死循环。

### 5.3 实时调度器（`realtime_loop.cpp`）

- 周期最小 100 µs；非法周期回退 1 ms。
- 绝对时间栅格：`next_deadline += period`；
  距截止小于 50 µs 时自旋，压缩唤醒抖动。
- 运行中改周期：从当前拍起点重新对齐，不产生追赶。
- **任何超时都不补拍**：`next_deadline = end + period`，丢弃已错过的时隙，
  避免连续补拍形成“追拍风暴”拖垮系统线程。
- Linux 下 `pthread_setschedparam(SCHED_FIFO)` + `pthread_setaffinity_np`；
  Windows 下高精度可等待定时器 + `TIME_CRITICAL`（跨平台开发用）。

### 5.4 HAL 分组与三条收发路径（`arm_hal.cpp`）

构造时按 `driver->transport()` 指针分组；同一链路内的应答可重叠返回。
请求管线模式时，任一链路异步接收启动失败都会让 `start()` 返回 false，
**不静默降级**到会等待应答的批量/同步路径——管线模式即零等待保证。
批量与同步退路只用于显式配置、测试或无异步能力平台，它们按协议一问一答，
不属于 500 Hz 零等待路径。

**管线路径（500 Hz 生产路径）**

- `drainPipeline()`：`++cycle_index`；每条链路零超时弹出至多 1024 帧；
  按关节分发：
  - `Servo` → 主反馈，时间戳取收帧时刻，`missed_cycles=0`，失败计数清零；
  - `State` → 若本拍发的就是状态查询或此前无有效数据，作为主反馈；
    否则只合并温度/电压/故障位，避免覆盖伺服帧的位置/速度。
  - 本拍无新反馈的关节：失败计数 +1、`missed_cycles` +1、`rx_timeouts` +1。
- `sendPipeline()`：`Ready` 以外的状态强制 `valid=false`（只读查询）；
  **发送前预检**：指令模式与驱动器当前模式不符的关节当拍降级为只读查询，
  并累加 `mode_mismatch_commands`，实时线程绝不为切模式执行同步写；
  多轴按槽位错峰（默认 140 µs），同一槽位各链路并行发送；
  `expect_state_` 记录本拍等待伺服帧还是状态帧；统计每关节发送次数与错误。

**批量路径**（`batch_feedback=true`）

- 先向全部关节非阻塞发帧，再按链路分组统一收帧；
  每组独立使用 `exchange_timeout_us` 预算（避免两条总线共享导致发送耗时挤占等待）。
- 按本拍实际帧类型匹配反馈：伺服帧等伺服反馈，查询帧等状态反馈；
  其余状态帧只合并慢变量。未到的关节计失败、漏帧、超时。

**同步退路**（无异步能力时）

- 逐关节 `exchange()` 一问一答；`Unsupported` 时退化为只读查询；记录通信耗时。

### 5.5 指令 mailbox（最新值优先）

- 存储：`TripleBuffer<CommandSnapshot>`，单写者（提交线程）/单读者（实时线程），无锁。
- 传统 `setExternalCommands()`：支持部分关节更新（写者私有缓存合并），
  自动补时间戳与本写者序号，deadline=0；被替换时计 `dropped_commands`。
- 帧级 `submitCommandFrame()`：
  - `sequence` 必须非 0 且严格递增（重复/回退拒绝，缺失计入 `sequence_gaps`）；
  - `deadline_ns` 提交时已过 → 拒绝并计 `expired_commands`；
  - 写入快照后 `pending_sequence_` 交换：若上一帧尚未被取走 → `ReplacedPending`；
  - 实时线程取走后用 CAS 清除待取标记；到截止时间仍未取走 → 本拍全部指令置无效，
    计 `expired_commands`，只发查询帧。
- 结果：电机永远执行“最新且未过期”的一帧，通信落后时不会堆积历史设定值。

### 5.6 硬件请求 FIFO

- 容量 16 的 SPSC 环形队列（`uint32` 单调 head/tail），提交线程写、实时线程读。
- 提交门控：
  - **运行中只接受 `Disable`**（只发不等）；`Enable`/`SetMode`/`ResetFault`
    需要等待驱动器应答，一律返回 `Invalid`；
  - 循环停止：四类请求均直接同步执行（非实时线程允许阻塞）；
  - 未初始化为 `Invalid`；队列满为 `QueueFull`。
- 执行：实时线程每拍最多一条，在取帧之后、生成运动指令之前执行；
  队列中只可能是 `Disable`，执行不会阻塞控制拍。
- 结果写入 `last_request_kind_/last_request_status_`；`stop()` 清空未执行请求。
- 循环未运行时，`trySubmitRequest()` 直接同步执行（非实时线程允许阻塞）。

### 5.7 安全状态机与事件记录（过渡实现）

状态迁移：

```
Uninitialized --initializeAll()--> Idle --enableAll()/Enable请求--> Ready
Ready --disableAll()/Disable请求--> Idle
Ready --通信超时/驱动故障/状态过期/指令异常--> Fault
任意 --emergencyStopAll()--> EmergencyStop
Fault/EmergencyStop --clearSafetyTrip()--> Idle
```

- 触发 Fault 时：全部去使能、指令置无效、记录首个事件（原因/关节/时刻）。
- `CommandTimeoutPolicy`：`Hold` 沿用上一拍有效指令；`Stop` 触发 `CommandExpired/Invalid`。
- 该策略属于目标架构中的 L3；当前保留在 HAL 以兼容板端服务，后续迁移。

### 5.8 指令安全约束（`applyCommandSafety`）

1. 超时检查：`command_timeout_ns` 到期或数值非有限（NaN/Inf）→ 按 `Handle/Stop` 策略处理。
2. 位置模式：钳位到 `[position_min, position_max]`。
3. 速度模式：
   - 对称钳位 `max_velocity`；
   - 加速度限制：每拍速度变化 ≤ `max_acceleration · dt`（无历史时以反馈速度为基准）；
   - 位置边界拥有最终否决权：按含控制延迟的制动距离
     `d = |v|·T + v²/(2a) + margin`，其中 `T = control_delay_s + 状态数据年龄`，
     解析求最大允许速度 `v_max = -aT + √(a²T² + 2a(d − margin))`；
     余量不足时压到 0。
4. 力矩模式：对称钳位 `max_torque`（<=0 表示不限制，由 L2 力矩变化率模块负责）。
5. 各关节最近一次有效指令缓存，供 Hold 回退。

### 5.9 快照发布

- 实时线程发布：状态 + 通信统计 + 安全状态 + 发布时间 + 快照序号，一次 `publish()`。
- 读取：三缓冲拷贝 + 读侧互斥；`copyStates`/`copySnapshot`/`readFeedbackFrame` 共用。
- `FeedbackFrame.valid_mask` 由各关节 `valid` 位拼装；最多 16 轴（`uint16`）。

### 5.10 诊断计数点

| 计数 | 增加位置 |
| --- | --- |
| `tx_frames` | 每条下发路径的每次发送尝试 |
| `rx_frames` | 每次解析成功的 Servo/State 反馈帧 |
| `tx_errors` | `sendCommand/exchange` 返回非 Ok |
| `rx_timeouts` | 管线/批量本拍无新反馈、同步超时 |
| `protocol_errors` | 返回 `ProtocolError` |
| `sequence_gaps` | 提交帧序号跳跃 |
| `dropped_commands` | mailbox 待取帧被替换 |
| `expired_commands` | 提交时或消费时超过 deadline |
| `mode_mismatch_commands` | 指令模式与驱动器模式不符、降级为查询的关节拍数 |
| `last_tx_sequence` | 消费到未过期指令帧时写入 |
| `consecutive_misses` | 读取时各关节 `missed_cycles` 最大值 |

---

## 6. 测试与验证

### 6.1 测试桩 `RealManLoopbackTransport`

内存模拟一条 CANFD 总线与最多 31 个关节模块：寄存器读写、三类伺服指令与反馈、
状态查询与状态反馈、1 ms 运动仿真（位置跟随、速度/电流反馈）。
测试辅助：丢全部应答、只丢状态反馈、注入/持久故障、读寄存器、读最后伺服目标、
设置当前位置、统计发送帧数。内部固定数组 + 互斥锁（测试代码允许加锁）。

### 6.2 `hal_test` 覆盖分组

1. 单关节协议：初始化/ID/型号校验、单位换算、使能/模式寄存器、目标位置/速度/力矩、
   无力矩常数、故障读取/复位、伺服往返收敛、超时、急停锁定与恢复。
2. 多关节门面：统一初始化/使能/读取、实时循环统计、故障与急停、指令超时策略。
3. 14 关节：统一下发、时间戳同步（同一拍跨度 <3 ms）、时间戳单调。
4. 安全状态机：状态迁移、通信超时、状态过期、锁定与解除。
5. 实时性修复：超时预算、每关节通信耗时、模式同步、线程安全、使能回滚。
6. 批量通道：先发后收、单关节丢应答、同步退路。
7. 运行时周期修改与接收完成回调。
8. 含控制延迟的制动距离约束。
9. 诊断并发与三缓冲（并发读取 200 万次一致）。
10. L1 接口补充：模式能力/显式切换、运行中拒绝同步切换、安全事件原因、
    统一快照、丢帧统计。
11. 帧级接口：指令帧序号/重复/过期、模式不符降级与计数、反馈帧漏帧、
    诊断聚合、运行中请求门控（仅 `Disable` 可入队）与停循环同步执行。

### 6.3 零堆分配测试 `hal_no_heap_test`

链接器 `--wrap` 拦截 `malloc/calloc/realloc/operator new`；
循环稳定 50 ms 后开启统计窗口 300 ms，要求分配次数为 0、周期数 >200、无安全事件。

本次结果：**356 拍，堆分配 0，最大单拍 76 µs**。

### 6.4 IK+HAL 集成测试 `ik_hal_integration_test`

差分 IK 输出经 HAL 限幅后实际下发，验证偏差、限位、长时间闭环：
5 s / 5001 拍，超时率 <1%，无安全事件；本次全部通过。

### 6.5 板端实测（2026-12-10，3 核 RK3506，SMP PREEMPT 内核）

- 7 轴/总线、500 Hz、140 µs 错峰：逐拍反馈新鲜度 **99.5–99.96%**，
  RTT P99 **0.6–1.14 ms**，应用层零丢帧；伺服保持模式 99.76–99.84%。
- 板端 ABCP 服务（纯位置直通）：**475–484 Hz**，1–2 次超时/2 s，
  最大单拍约 0.9 ms。上述不含 L2 控制计算。

### 6.6 构建与运行

```bash
# 仅 L1 与测试（无仿真依赖）
cmake -S . -B build -G Ninja -DARM_BUILD_SIMULATION=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build --target hal_test hal_no_heap_test ik_hal_integration_test
./build/hal_test
./build/hal_no_heap_test
./build/ik_hal_integration_test
```

---

## 7. 已知限制与后续路线

| 项 | 状态 | 说明 |
| --- | --- | --- |
| `IRobotHardware` 抽象 + MuJoCo 后端 | 未做 | `ArmHal` 仍是具体类；仿真走 `SchoolArm` 另一套 |
| 独立 BusThread | 未做 | 发送在控制拍内执行，但不等待任何应答；拆分总线线程属于扩展，不是零等待前提 |
| 批量/同步退路 | 保留 | 仅显式配置或测试使用；按协议一问一答，不属于零等待保证范围 |
| L1/L3 策略拆分 | 未做 | 安全状态机与自动去使能仍在 `ArmHal`（过渡） |
| 协议级 CRC/确认/设备序号 | N/A | 睿尔曼协议无应用 CRC/确认；字段保留恒为 0 |
| 六维力传感器 | 接口预留 | `force_sensor.hpp` 仅类型与接口，无实现 |
| 硬件急停 | 系统外部 | 软件通信机制不能替代独立电气通路 |
| RS485 电机驱动 | 未实现 | 当前 L1 面向 CAN FD；夹爪 Modbus 走独立 20 Hz 轮询，不在 500 Hz 环内 |

后续优先级建议：

1. 抽出 `IRobotHardware` 并让 MuJoCo 实现同一接口（先验证接口不破坏仿真）。
2. 将 L3 策略（超时/降级/保护）从 `ArmHal` 上移，保留 HAL 只报告。
3. 评估独立 BusThread：把寄存器写与伺服发送从控制拍分离。
4. 硬件到位后实现 `IForceSensor` 与相应驱动。

---

## 8. 附：关键常量

| 常量 | 值 | 位置 |
| --- | --- | --- |
| 最大关节数 | 16（双臂 14 轴使用） | `kMaxHalJoints` |
| 请求队列容量 | 16 | `kRequestCapacity` |
| RX 环形缓存 | 4096 帧 | `SocketCanFdTransport::kRxCapacity` |
| 控制周期下限 | 100 µs | `kMinPeriodNs` |
| 自旋余量 | 50 µs（默认） | `RealtimeLoop::Config` |
| 收帧线程优先级 | `SCHED_FIFO 39` | `socketcan_transport.cpp` |
| 默认错峰 | 140 µs（配置项） | `send_stagger_us` |
| 去使能 guard | 5 ms | `kDisableGuardNs` |
| 存 Flash guard | 50 ms | `kFlashGuardNs` |
| 位置分辨率 | 0.0001°/LSB | `kPositionUnitDeg` |
| 反馈速度分辨率 | 0.02 RPM/LSB | `kFeedbackSpeedUnitRpm` |
| 目标速度分辨率 | 0.002 RPM/LSB | `kTargetSpeedUnitRpm` |
| 电压/温度分辨率 | 0.01 V / 0.1 ℃ | `kVoltageUnitV` / `kTemperatureUnitC` |
