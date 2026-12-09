// 笛卡尔 6 维各向异性导纳控制器：
// 输入世界系 6 维广义力（力 + 力矩），按各方向独立的等效质量/阻尼/刚度（对角 M/D/K）
// 积分出目标工具位姿与笛卡尔旋量，供上层与逆运动学、速度 QP 组合实现"力→运动"顺应。
// 设计约束：构造与运行期均不分配堆内存；非线程安全（在所属控制线程内独占使用）。
// 坐标系与单位：世界系；平移 [m]/[m/s]、转动向量 [rad]/[rad/s]、力 [N]、力矩 [N·m]。
#pragma once

#include "arm_ctrl/ctrl_types.hpp"

namespace arm_ctrl {

// 导纳增益为世界系 6 维对角元（前 3 轴平移、后 3 轴转动）。
// 构造和在线改参时，各轴须满足 K·dt²/M + 2D·dt/M < 4；允许无阻尼试验和自由质量模型。
struct AdmittanceParams {
    Vec6 M = Vec6::Constant(1.0);  // 各方向等效质量 [kg] / [kg·m²]；须全部 > 0。
    Vec6 D = Vec6::Zero();         // 各方向阻尼 [N·s/m] / [N·m·s/rad]；须全部 >= 0。
    Vec6 K = Vec6::Zero();         // 各方向刚度 [N/m] / [N·m/rad]；须全部 >= 0。
    double dt_s = 0.002;           // 控制周期 [s]；须 > 0。
    double max_vel_trans = 0.1;    // 平移速度限幅 [m/s]；须 > 0。
    double max_vel_rot = 0.5;      // 转动速度限幅 [rad/s]；须 > 0。
    double leash_trans = 0.0;      // 平移漂移限幅（牵引绳）[m]；0 表示不限。
    double leash_rot = 0.0;        // 转动漂移限幅 [rad]；0 表示不限。
    // ---- 虚拟状态回拉（需调用带可行参考位姿的 update 重载才生效）----
    double pullback_gain = 0.0;       // 回拉增益 [1/s]；0 表示关闭回拉。
    double pullback_vel_trans = 0.05; // 平移回拉速度上限 [m/s]；须 >= 0。
    double pullback_vel_rot = 0.2;    // 转动回拉速度上限 [rad/s]；须 >= 0。
    double lag_freeze_trans = 0.02;   // 平移滞后冻结阈值 [m]；0 表示不因平移滞后冻结。
    double lag_freeze_rot = 0.0;      // 转动滞后冻结阈值 [rad]；0 表示不因转动滞后冻结。
    double lag_freeze_time_s = 0.5;   // 滞后持续超限多久后冻结积分 [s]；须 >= 0，0 表示不冻结。
};

// 单拍 update 的返回状态。
enum class AdmittanceStatus {
    Ok,            // 正常更新，目标位姿有效。
    Leashed,       // 本拍漂移触发限幅（目标位姿仍有效，已被裁到限幅内）。
    Pullback,      // 本拍虚拟状态因滞后被回拉修正（目标位姿仍有效）。
    Frozen,        // 已冻结：导纳状态不更新，输出保持冻结时目标，旋量为零。
    NotReady,      // 尚未成功调用 reset()，本次未更新。
    InvalidInput   // 输入含非有限值，本次未更新（状态保持上一拍）。
};

// 6 维各向异性导纳控制器：x/v 为相对 reset 时基准位姿的漂移（6 维）及其速度。
// 积分采用半隐式欧拉：v += (F - D·v - K·x)·M⁻¹·dt；逐轴先限速度、再限漂移。
// 目标位姿 = 基准位姿复合漂移（平移世界系叠加；姿态绕世界系旋转 exp(r)）。
class AdmittanceController {
public:
    // 功能：构造导纳控制器并校验参数。
    // 输入：params - 各方向 M/D/K、周期、速度与漂移限幅。
    // 输出：未就绪的控制器（调用 reset 后才可 update）；参数非法时抛出 std::invalid_argument。
    explicit AdmittanceController(const AdmittanceParams& params);

    // 功能：以当前工具位姿建立基准（清零漂移与速度），置为就绪并解除冻结。
    // 输入：current_tool_pose_in_world - 当前工具在世界系的位姿（平移 [m]）。
    // 输出：位姿含非有限值时返回 false（保持原基准与就绪状态），否则返回 true。
    bool reset(const Pose& current_tool_pose_in_world);

    // 功能：在线更新增益与限幅（保留当前漂移/速度状态），用于上层按方向调整 M/D/K。
    // 输入：params - 新参数（校验规则同构造）。
    // 输出：无；参数非法时抛出 std::invalid_argument（原参数保持不变）。
    void setGains(const AdmittanceParams& params);

    // 功能：推进一个控制周期，由外力计算目标工具位姿与笛卡尔旋量（不启用回拉）。
    // 输入：wrench_world - 世界系 6 维广义外扰：[力 N; 力矩 N·m]（导纳模型输入）。
    // 输出：
    //   target_tool_pose_out - 目标工具位姿（NotReady/InvalidInput 时不写入）。
    //   twist_out            - 世界系旋量：本拍实际平移 [m] 和最短相对转动向量 [rad] 各除以周期，冻结时全零。
    //                          在线缩小行程限幅时目标当拍被裁回新边界，平移/旋转速度都可能出现
    //                          超过常规上限的瞬态（如实反映位姿变化的接口约定，消费方需自行限幅）。
    //   返回值               - AdmittanceStatus（Ok / Leashed / Frozen / NotReady / InvalidInput）。
    //                          输入或积分/输出出现非有限值时返回 InvalidInput：该拍不写任何输出，
    //                          内部状态保持上一拍，下一拍可继续使用（无需 reset）。
    AdmittanceStatus update(const WrenchVec& wrench_world, Pose& target_tool_pose_out,
                            TwistVec& twist_out);

    // 功能：推进一个控制周期，并按"可实现参考位姿"回拉虚拟状态（用于安全 QP/差分 IK 限制运动时）。
    //   每拍计算滞后 e_lag = X_virtual − feasible（平移 [m] 与转动向量 [rad]）；
    //   滞后超过 lag_freeze_trans / lag_freeze_rot 时，按 pullback_gain 与回拉速度上限把虚拟状态
    //   拉回可行参考，并清除继续远离可行参考的速度分量；持续超限 lag_freeze_time_s 后冻结积分。
    // 输入：
    //   wrench_world  - 世界系 6 维广义外扰：[力 N; 力矩 N·m]；
    //   feasible_pose - 可实现参考工具位姿（世界系，如 FK(q_ref) 或安全 QP 修正后的位姿）。
    // 输出：与不带 feasible_pose 的 update 相同；本拍发生回拉时返回 Pullback，持续超限冻结时返回 Frozen。
    //       feasible_pose 含非有限值时返回 InvalidInput（状态与输出保持上一拍）。
    AdmittanceStatus update(const WrenchVec& wrench_world, const Pose& feasible_pose,
                            Pose& target_tool_pose_out, TwistVec& twist_out);

    // 功能：冻结导纳（失败兜底用）：停止积分，输出保持冻结时目标；速度清零。
    void freeze();

    // 功能：解除冻结：保留漂移、速度从零重新积分。
    void resume();

    // 功能：查询是否已成功 reset。
    bool ready() const { return ready_; }
    // 功能：查询是否处于冻结状态。
    bool frozen() const { return frozen_; }
    // 功能：返回当前 6 维漂移（平移 [m] + 转动向量 [rad]），只读。
    const Vec6& displacement() const { return x_; }
    // 功能：读取最近一拍输出的世界系旋量（线速度 [m/s]、角速度 [rad/s]）；复位、冻结和恢复时为零。
    const TwistVec& velocity() const { return output_twist_; }
    // 功能：返回 reset 时记录的基准工具位姿，只读。
    const Pose& basePose() const { return base_; }
    // 功能：返回滞后持续超限的累计时间 [s]（未超限时为 0），供诊断与日志使用。
    double lagExceedTime() const { return lag_exceed_time_; }

private:
    // 功能：参数合法性校验，非法时抛出 std::invalid_argument。
    static void validate(const AdmittanceParams& params);
    // 功能：按当前漂移与基准位姿组合目标工具位姿。
    void composeTarget(Pose& out) const;
    // 功能：单拍推进的公共实现；feasible 为空指针时不启用回拉。
    AdmittanceStatus updateImpl(const WrenchVec& wrench_world, const Pose* feasible,
                                Pose& target_tool_pose_out, TwistVec& twist_out);

    AdmittanceParams params_;                 // 当前生效参数（增益 + 限幅）。
    Pose base_;                               // 基准工具位姿（世界系）。
    Vec6 x_ = Vec6::Zero();                   // 相对基准的漂移：[平移 m; 转动向量 rad]。
    Eigen::Matrix3d drift_rotation_ = Eigen::Matrix3d::Identity(); // 上一目标的世界系漂移旋转，复位时为单位阵。
    TwistVec v_ = TwistVec::Zero();           // 平移和转动向量变化率 [m/s, rad/s]；到达各自边界时移除向外分量。
    TwistVec output_twist_ = TwistVec::Zero(); // 对外的世界系旋量：[本拍平均线速度 m/s; 转动速度 rad/s]。
    double lag_exceed_time_ = 0.0;            // 滞后持续超限的累计时间 [s]。
    bool ready_ = false;                      // 是否已成功 reset。
    bool frozen_ = false;                     // 是否处于冻结状态。
};

}  // namespace arm_ctrl
