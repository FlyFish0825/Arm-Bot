#pragma once

// ============================================================================
// 第 1 层：编译期常量配置
//
// 本文件只定义固定维度与容量常量，不含任何逻辑，也不依赖第三方库。
// 模板接口由调用方指定关节数与臂数。这些常量提供默认尺寸与旧接口兼容。
// ============================================================================

namespace arm_ctrl {

// 单臂关节自由度：UR5e 为 6。
inline constexpr int kArmDof = 6;

// 旧双臂接口的兼容尺寸。
inline constexpr int kNumArms = 2;

// 旧双臂关节向量的总尺寸。
inline constexpr int kTotalDof = kArmDof * kNumArms;

// 速度 QP 的默认约束行容量。调用方可以随实例类型指定其他容量。
inline constexpr int kMaxActiveContacts = 16;

// 笛卡尔任务空间维度：三维平动 + 三维转动。
inline constexpr int kCartesianDof = 6;

}  // namespace arm_ctrl
