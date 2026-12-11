# Arm-Bot L2 实时控制层架构与实现报告

日期：2026-12-11
范围：`src/control/` 全部源码、对外接口、内部实现、线程与时序、测试与验证。
定位：L2 是**关节空间位置参考生成层**，把上层目标转换为受速度/加速度约束的逐拍关节位置参考。
本报告对应第一版最小实现（C++17、无 Ruckig、无逆解、无碰撞、无安全策略）。

---

## 1. 设计原则

1. **只生成参考，不做决策**：L2 输出位置参考与有效性；限位、通信超时、故障停机等
   安全决策仍由 L1（过渡期）或后续 L3 负责。
2. **零等待、零分配**：`control()` 在 L1 实时线程内执行，不分配堆内存、不加锁、不阻塞。
3. **左右臂完全独立**：两个 `ArmController<7>` 实例，各自的目标、参考状态、参数互不共享；
   同一个回调内顺序执行，为后续加入双臂互碰撞约束保留一致性基础。
4. **模式单一**：第一版只做位置模式；使能后驱动器默认进入位置闭环，L2 不切换模式。
5. **时间最优放在 PC**：Ruckig 继续留在 ArmControl 库中供 PC 侧离线/在线规划使用，
   板端不引入 Ruckig，从而回避板端 gcc 7.5 的 C++20 工具链问题。
6. **接口可替换**：`ArmController` 内部插值算法可替换（后续换 jerk 限制或时间最优），
   对外 `setTarget()/control()` 契约保持不变。

---

## 2. 总体架构

### 2.1 模块关系

```
┌──────────────────────────────────────────────────────────────┐
│ L3 状态管理 / L4 上位机（本版未接入）                          │
│   只调用：setTarget() / jointFinished() / allFinished()        │
└──────────────────────────▲───────────────────────────────────┘
                           │ 目标（无锁三缓冲，最新值优先）
┌──────────────────────────┴───────────────────────────────────┐
│ DualArmControl<7>（L2 门面）                                  │
│   ├── ArmController<7> left_                                 │
│   │     · 7 轴参考状态 q_ref/v_ref                            │
│   │     · 7 轴目标快照（三缓冲）                               │
│   │     · 梯形速度包络 + 加速度限幅                            │
│   └── ArmController<7> right_                                │
│         · 与左臂完全独立的数据与参数                           │
│   static callback()  ← 直接传给 ArmHal::start                 │
└──────────────────────────▲───────────────────────────────────┘
                           │ 每拍回调：states → commands
┌──────────────────────────┴───────────────────────────────────┐
│ L1 arm_hal（现有）                                            │
│   500 Hz 管线、反馈快照、指令安全钳位、CAN FD 收发             │
└──────────────────────────────────────────────────────────────┘
```

### 2.2 文件清单

| 文件 | 职责 |
| --- | --- |
| `src/control/arm_controller.hpp` | 单臂 `ArmController<JointCount>`：目标快照、参考状态、限幅插值、到位标志 |
| `src/control/dual_arm_control.hpp` | `DualArmControl<JointCount>`：双实例管理 + L1 回调适配 |
| `tests/dual_arm_control_test.cpp` | 单臂限幅/冻结/重对齐测试 + 双臂 HAL 环回集成测试 |
| `CMakeLists.txt`（新增目标） | `dual_arm_control_test`，链接 `arm_hal`，C++17 |

### 2.3 线程模型

| 线程 | 职责 | 约束 |
| --- | --- | --- |
| L1 实时线程 | 每拍调用 `DualArmControl::callback` → 左右臂 `control()` | 不得分配、不得阻塞 |
| L2 调用线程（外部） | `setTarget()` 写目标三缓冲 | 只允许单一写者线程 |
| 任意线程 | `jointFinished()` / `allFinished()` 读原子标志 | 无锁 |

本版不创建任何新线程：L2 完全寄生在 L1 的 `RealtimeLoop` 回调上，避免重复定时器。

---

## 3. 数据契约

### 3.1 输入：`arm_hal::JointState`

L2 只消费以下字段：

| 字段 | 用途 |
| --- | --- |
| `position` [rad] | 参考初始化与重对齐基准 |
| `valid` | 本拍反馈是否有效 |
| `missed_cycles` | 连续漏帧拍数；与 `valid` 一起判定"新鲜反馈" |
| （其余字段） | 本版不使用；留给后续导纳/阻抗阶段 |

**新鲜反馈判定**：`fresh = state.valid && state.missed_cycles == 0`。
该判定同时兼容 L1 的两条路径：

- 管线模式：超时后 `valid` 仍为真、`missed_cycles` 累加 → `fresh=false`；
- 批量模式：超时后 `valid` 直接置假 → `fresh=false`。

### 3.2 输出：`arm_hal::JointCommand`

每个关节固定填写：

| 字段 | 值 |
| --- | --- |
| `mode` | `ControlMode::Position` |
| `position` | 参考位置 `q_ref` [rad] |
| `velocity` / `torque` | 0（位置模式下不生效，显式清零） |
| `valid` | `fresh`；无新鲜反馈时为 false，L1 会改发状态查询 |
| `timestamp_ns` | 不填；L1 在回调返回后统一打本拍时间戳 |

### 3.3 配置：`ArmController<JointCount>::Config`

| 字段 | 默认值 | 含义 |
| --- | --- | --- |
| `period_s` | 0.002 | 控制周期 [s]，必须与 L1 一致 |
| `max_velocity[i]` | 0（必须显式配置） | 关节 i 参考最大速度 [rad/s] |
| `max_acceleration[i]` | 0（必须显式配置） | 关节 i 参考最大加速度 [rad/s²] |
| `resync_error_rad` | 0.10 | 实测与参考偏差超过该值时重对齐 [rad] |
| `position_epsilon_rad` | 1e-4 | 到达判定位置阈值 [rad] |
| `velocity_epsilon_rad_s` | 1e-3 | 到达判定速度阈值 [rad/s] |

构造时校验：周期、全部速度/加速度上限必须为有限正值，阈值必须有限且非负；
否则抛出 `std::invalid_argument`（构造发生在实时启动前，允许异常）。

### 3.4 目标快照：`TargetSnapshot`（内部）

```cpp
struct TargetSnapshot {
    std::array<double, JointCount> q{};  // 目标位置 [rad]
    bool valid = false;                  // 是否已收到过目标
};
```

`valid=false` 时 L2 **保持当前位置不动**，不会默认跑向零位。

---

## 4. 接口规范

### 4.1 `ArmController<JointCount>`

| 接口 | 语义 | 线程/阻塞 |
| --- | --- | --- |
| 构造 `ArmController(config)` | 校验配置并初始化标志 | 启动前，允许异常 |
| `bool setTarget(const std::array<double,N>&)` | 更新整臂目标；非有限值拒绝并返回 false | 单一外部线程，无锁写 |
| `void control(const JointState*, JointCommand*)` | 执行一拍，填写 N 个关节指令 | 仅 L1 实时线程，零堆零锁 |
| `bool jointFinished(size_t)` | 关节是否已到达目标并停住 | 任意线程，原子读 |
| `bool allFinished()` | 全部关节是否完成 | 任意线程，原子读 |

### 4.2 `DualArmControl<JointCount>`

| 接口 | 语义 |
| --- | --- |
| 构造 `DualArmControl(Config{left,right})` | 创建两个独立 `ArmController` |
| `left()` / `right()` | 访问单臂控制器（设目标、查状态） |
| `control(states, commands)` | 左右臂顺序执行，输出前 `2N` 轴指令 |
| `static callback(void*, states, commands, count)` | L1 回调适配：关节数不足时全部置无效；多余关节置无效 |

回调签名与 `arm_hal::ArmControlCallback` 完全一致，可直接：

```cpp
hal.start(&arm_control::DualArmControl<7>::callback, &control);
```

---

## 5. 内部实现细节

### 5.1 初始化（上电不跳变）

每个关节独立初始化：

1. 未初始化且无新鲜反馈：本拍指令无效，不做任何动作；
2. 收到首个新鲜反馈：`q_ref = 实测位置`，`v_ref = 0`，标记已初始化；
3. 初始化后如果目标有效，从静止开始朝目标加速。

因此即使目标在使能前就写入，首拍也是从**实测位置**出发，而不是从零位跳向目标。

### 5.2 目标更新（最新值优先）

- 三缓冲 `arm_hal::TripleBuffer<TargetSnapshot>`，单写者/单读者，无锁。
- 外部线程每次 `setTarget()` 覆盖整个目标帧；实时线程每拍读取最新已发布帧。
- 通信/调度延迟时不会积压历史目标，电机永远追最新目标。

### 5.3 单拍参考推进（梯形速度包络）

每个关节每拍执行 `stepJoint()`，核心公式（误差 `e = q_target − q_ref`）：

1. 到达判定：`|e| ≤ pos_eps` 且 `|v| ≤ vel_eps` → `q_ref=target, v=0, finished=true`。
2. 允许速度包络：

   ```
   v_allow = min( vmax, sqrt(2 · a · |e|) )
   ```

   `sqrt(2a|e|)` 是"以加速度 a 从当前速度制动到 0 所需距离"的反解，
   保证参考不会因为速度过大而冲过目标。
3. 速度增量限幅：

   ```
   v_des = sign(e) · v_allow
   Δv = clamp(v_des − v, −a·dt, +a·dt)
   v_next = clamp(v + Δv, −vmax, +vmax)
   ```

4. 位置积分与防穿越：

   ```
   q_next = q_ref + v_next·dt
   若朝目标方向跨过 target：q_ref = target, v_ref = 0, finished = true
   否则：q_ref = q_next, v_ref = v_next
   ```

5. 整个过程只做浮点运算，无分支分配、无锁、无 Eigen 依赖。

位置轨迹是**分段二次**（速度分段线性、加速度分段常值）；加速度在相位切换处有台阶，
没有 jerk 限制——这是第一版刻意保留的简单性，见第 8 节限制。

### 5.4 新鲜度、冻结与重对齐

| 情形 | 行为 |
| --- | --- |
| `fresh && target.valid` | 正常推进参考 |
| `fresh && !target.valid` | 保持 `q_ref`（首次已按实测初始化），指令有效 |
| `!fresh` | 冻结参考、`finished=false`、指令 `valid=false`（L1 改发查询） |
| `fresh && |实测 − q_ref| > resync_error_rad` | `q_ref=实测`、`v_ref=0`，再朝目标重新加速 |

重对齐用于两类场景：反馈中断恢复后参考已超前；或有人手动拖动了关节。
阈值过小会在正常跟踪误差下频繁触发，过大则拖动后恢复慢。默认 0.1 rad（约 5.7°）。

### 5.5 双臂组装

```cpp
void control(states, commands) {
    left_.control(states, commands);                    // 左臂写 commands[0..6]
    right_.control(states + JointCount, commands + 7);  // 右臂写 commands[7..13]
}
```

回调兜底：

- `user/states/commands` 为空或 `count < 14`：把 `count` 范围内指令全部置无效；
- `count > 14`：前 14 轴交给双臂控制器，其余置无效。

### 5.6 到位标志

- `finished_[i]` 为 `std::atomic<bool>`，实时线程写、任意线程读；
- 只在"已进入误差阈值"或"离散积分跨过目标"时置真；
- 无新鲜反馈、无目标、重新加速时清零；
- `allFinished()` 要求全部关节为真（未初始化的关节为假）。

---

## 6. 时序与实时性

L1 单拍中的调用位置：

```
L1 取帧 → 硬件请求 → 有效性检查
        → 控制回调（L2：读目标快照 → 7×2 关节推进 → 写 14 轴指令）
        → L1 指令钳位 → 错峰发送 → 快照发布
```

- L2 不引入等待：目标读取是三缓冲拷贝，参考推进是纯浮点运算；
- L2 不创建线程、不创建定时器，周期完全由 L1 `RealtimeLoop` 决定；
- L2 不分配内存：`ArmController` 内部全部为定长数组与原子量；构造期一次性初始化；
- 与 L1 的周期一致性：`Config::period_s` 必须与 `ArmHal::period()` 相同。
  运行中若修改 L1 周期，需要重建 L2 配置（本版不支持热更新）。

---

## 7. 与 L1 的边界

| 职责 | L1 | L2 |
| --- | --- | --- |
| 反馈接收、时间戳、漏帧统计 | ✓ | 只消费 |
| 位置/速度/加速度最终安全钳位 | ✓ | 生成参考，不拥有否决权 |
| 通信超时、故障、急停策略 | ✓（过渡期） | 不做 |
| 指令模式 | 位置（默认） | 固定 Position |
| 参考平滑 | 不做 | ✓ |
| 逆解、碰撞、力矩控制 | 不做 | 本版不做 |

注意：位置模式下 L1 只做位置边界钳位，**不**对位置指令做速度/加速度成形；
因此 L2 是这一版唯一的参考平滑层，`max_velocity/max_acceleration` 必须按整机能力保守配置。

---

## 8. 测试与验证

### 8.1 单臂参考生成器（`checkReferenceGenerator`）

用 1 ms 步长、`vmax=1 rad/s`、`a=2 rad/s²`、目标 0.4 rad 仿真 1.5 s：

| 检查 | 结果 |
| --- | --- |
| 设置目标成功 / 非法（NaN）目标被拒绝 | 通过 |
| 参考位置始终有限 | 通过 |
| 参考速度不超限（逐拍差分） | 通过 |
| 参考加速度不超限（远离目标段） | 通过 |
| 到达目标（误差 ≤ 1e-4 rad） | 通过 |
| 全部关节标记完成 | 通过 |
| 漏帧时指令无效 / 参考冻结 / 完成标志清除 | 通过 |
| 实测偏差 0.5 rad 时参考重对齐 | 通过 |

### 8.2 双臂 + HAL 环回集成（`checkDualArmWithHal`）

两条环回 CAN 总线各 7 个模拟关节，14 驱动接入 `ArmHal`，500 Hz，
左右目标 +0.05 / −0.04 rad，运行 0.5 s：

| 检查 | 结果 |
| --- | --- |
| HAL 初始化/使能成功 | 通过 |
| 左右目标设置成功 | 通过 |
| 双臂回调启动成功 | 通过 |
| 左臂收敛到 +0.05 rad（±0.01） | 通过 |
| 右臂收敛到 −0.04 rad（±0.01） | 通过 |
| 运行期间无安全事件 | 通过 |

### 8.3 回归

- `hal_test`：全部通过
- `hal_no_heap_test`：356 拍、堆分配 0、最大单拍 76 µs（L1 数据，L2 未接入该测试）
- `ik_hal_integration_test`：全部通过

### 8.4 构建与运行

```bash
cmake -S . -B build -G Ninja -DARM_BUILD_SIMULATION=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build --target dual_arm_control_test
./build/dual_arm_control_test
```

---

## 9. 已知限制与后续

| 项 | 现状 | 说明 |
| --- | --- | --- |
| jerk 限制 | 无 | 加速度在相位切换处有台阶；需要时替换 `stepJoint` 为七段式 S 曲线 |
| 时间最优 | 无 | 各关节独立包络，不同距离的关节不会同时到达；需要时 PC 侧 Ruckig 生成后流式下发 |
| 多轴同步 | 无 | 同上；本版目标是"平滑、有界、可验证" |
| 逆解 / 碰撞 / 力矩 | 无 | 属于后续 L2 阶段与 ArmControl 组件 |
| 位置限位 | 不检查 | 最终由 L1 钳位；目标越限时参考会贴限位而实测被钳位，可能触发重对齐 |
| 目标写者 | 单线程 | 多线程更新需外部串行化 |
| 周期热更新 | 不支持 | 修改 L1 周期需重建 L2 配置 |
| 板端编译 | 未接入 | 头文件仅依赖 C++17 与 L1 头文件，可直接用于 `board_build.sh` |
| 服务接入 | 未接入 | 板端 ABCP 服务仍走原位置直通；接入时用 `hal.start(&DualArmControl<7>::callback, &control)` |

后续建议顺序：

1. 把 L2 接入板端服务（替换直通位置指令，保留 ABCP 目标接口）；
2. 增加 jerk 限制或 S 曲线，消除加速度台阶；
3. 接入 ArmControl 的逆解/导纳/阻抗模块，`ArmController` 内部扩展，接口不变；
4. 若引入时间最优需求，由 PC 侧 Ruckig 生成 ServoJ 流，板端仍只做 L2 执行与 L1 安全。

---

## 10. 参数配置建议

| 参数 | 建议 |
| --- | --- |
| `period_s` | 与 `ArmHalConfig.period_s` 完全一致（500 Hz → 0.002） |
| `max_velocity` | 不超过关节额定速度的 50–70%，首版建议 0.5–1.0 rad/s |
| `max_acceleration` | 首版建议 1–2 rad/s²；与 L1 速度模式下的 `max_acceleration` 保持同量级 |
| `resync_error_rad` | 0.05–0.2 rad；太小会因跟踪误差频繁重对齐，太大拖动恢复慢 |
| `position_epsilon_rad` | 1e-4 rad 足够；仅影响完成标志与终点吸附 |
| `velocity_epsilon_rad_s` | 1e-3 rad/s；与位置阈值配合避免终点微动 |

---

## 11. 使用示例

```cpp
// 1) 构造（启动前，允许抛异常）
arm_control::DualArmControl<7>::Config cfg;
cfg.left.period_s = cfg.right.period_s = 0.002;  // 与 L1 一致
for (int i = 0; i < 7; ++i) {
    cfg.left.max_velocity[i] = cfg.right.max_velocity[i] = 0.5;      // [rad/s]
    cfg.left.max_acceleration[i] = cfg.right.max_acceleration[i] = 2.0;  // [rad/s²]
}
arm_control::DualArmControl<7> control(cfg);

// 2) 赋予目标（外部单一线程；可运行中随时更新）
std::array<double, 7> left_q = {/* ... */};
std::array<double, 7> right_q = {/* ... */};
control.left().setTarget(left_q);
control.right().setTarget(right_q);

// 3) 交给 L1 实时循环
hal.start(&arm_control::DualArmControl<7>::callback, &control);

// 4) 查询到位
if (control.left().allFinished() && control.right().allFinished()) { /* ... */ }
```

---

## 12. 与 PC 侧 Ruckig 的关系

| | 本版 L2 | PC 侧 Ruckig |
| --- | --- | --- |
| 语言标准 | C++17 | 需要 C++20（Ruckig 0.19.6） |
| 轨迹形状 | 分段二次（梯形速度） | 分段三次（jerk 分段常值） |
| 时间最优 | 否 | 是 |
| 多轴同步 | 否 | 是 |
| 在线重规划 | 目标覆盖即生效 | 是 |
| 部署位置 | RK3506 板端 | PC / 上位机 |

两者接口互补：板端 L2 负责"执行与平滑"，PC 侧负责"规划与时间最优"。
若后续需要 MoveJ 级的严格同步轨迹，由 PC 生成 500 Hz 设定值流，板端 L2 可直接退化为
"接收流式目标并保持限幅"，或在 L4 层接收 ServoJ。
