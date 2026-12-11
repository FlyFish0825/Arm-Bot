// L2 固定关节轨迹播放器：校验、系数缓存、状态机、500 Hz 采样与进度查询。
// 输入是上位机已完成规划和时间参数化的关节轨迹视图；提交接口在非实时线程把
// 五次 Hermite 系数复制/预计算到固定容量缓存，调用方随后可释放原始轨迹数据。
// 实时阶段只做多项式求值，不分配内存、不加锁、不等待、不修改轨迹。
// 设计边界：本模块不做碰撞、避障、限速、限加速度、jerk 限制或轨迹重规划；
//           只做数据完整性与缓存边界检查（指针、容量、时间顺序、NaN/Inf）。
#pragma once

#include "control/motion/trajectory/quintic_hermite.hpp"
#include "control/motion/trajectory/trajectory_limits.hpp"
#include "control/motion/trajectory/trajectory_types.hpp"
#include "hal/triple_buffer.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>

namespace arm_control {

// 轨迹播放状态机：Empty → Loaded → Scheduled → Running → Finished，Finished 可清除回 Empty。
enum class TrajectoryState : uint8_t {
    Empty = 0,   // 无轨迹，可提交新轨迹。
    Loaded = 1,  // 已提交并预计算完成，等待启动。
    Scheduled = 2,  // 已指定开始时间，等待到达开始时刻。
    Running = 3,    // 正在按本地时间采样。
    Finished = 4    // 参考已采样完成，保持最终位置；需清除后才能提交新轨迹。
};

// 功能：轨迹视图的数据完整性检查（不判断运动是否安全或是否超限）。
// 输入：view - 待检查的轨迹视图。
// 输出：合法返回 nullptr；否则返回静态错误描述。
template <std::size_t N>
const char* validateTrajectory(const JointTrajectoryView<N>& view) {
    if (view.points == nullptr) {
        return "轨迹指针为空";
    }
    if (view.point_count < 2) {
        return "轨迹点数量不足";
    }
    if (view.point_count > kMaxTrajectoryPoints) {
        return "轨迹点数量超过容量";
    }
    if (view.points[0].time_from_start_ns != 0) {
        return "首点时间必须为 0";
    }
    for (uint32_t i = 0; i < view.point_count; ++i) {
        for (std::size_t j = 0; j < N; ++j) {
            if (!std::isfinite(view.points[i].position[j]) ||
                !std::isfinite(view.points[i].velocity[j]) ||
                !std::isfinite(view.points[i].acceleration[j])) {
                return "轨迹数据包含 NaN/Inf";
            }
        }
    }
    for (uint32_t i = 1; i < view.point_count; ++i) {
        if (view.points[i].time_from_start_ns <= view.points[i - 1].time_from_start_ns) {
            return "时间戳必须严格递增";
        }
    }
    if (view.points[view.point_count - 1].time_from_start_ns == 0) {
        return "轨迹持续时间必须为正";
    }
    return nullptr;
}

namespace detail {

// 功能：把 SourceN 维轨迹点按关节偏移切片复制成 DestN 维轨迹点。
// 输入：source - 源轨迹点；offset - 起始关节下标；target - 目标轨迹点。
// 输出：无。调用方需保证 offset + DestN <= SourceN。
template <std::size_t DestN, std::size_t SourceN>
void copyJointSlice(const JointTrajectoryPoint<SourceN>& source, std::size_t offset,
                    JointTrajectoryPoint<DestN>& target) {
    target.time_from_start_ns = source.time_from_start_ns;
    for (std::size_t j = 0; j < DestN; ++j) {
        target.position[j] = source.position[offset + j];
        target.velocity[j] = source.velocity[offset + j];
        target.acceleration[j] = source.acceleration[offset + j];
    }
}

}  // namespace detail

// 固定关节轨迹播放器（单臂实例）。
// 线程约定：submitTrajectory/startNow/startAt/clearTrajectory 只允许单一非实时线程调用；
//           update 只由实时线程调用；查询接口可在任意线程读取（查询互斥锁不进入实时路径）。
template <std::size_t N>
class FixedTrajectoryPlayer {
public:
    // 功能：构造播放器并在非实时阶段一次性分配固定容量的段系数缓存。
    // 输入：无。输出：Empty 状态的播放器；内存分配失败时抛出 std::bad_alloc。
    FixedTrajectoryPlayer()
        : segments_(std::make_unique<QuinticSegment<N>[]>(kMaxTrajectorySegments)) {}

    // 功能：提交一条轨迹：校验、切片复制并在提交阶段预计算全部五次多项式系数。
    // 输入：view - 轨迹视图（SourceN 维，通常为 N 或双臂 2N）；
    //       joint_offset - 本播放器从 view 中取的起始关节下标。
    // 输出：成功返回 true 并进入 Loaded；状态非 Empty、参数非法或数据不完整时返回 false。
    // 说明：非实时线程调用；提交完成后调用方可释放原始轨迹内存。
    template <std::size_t SourceN>
    bool submitTrajectory(const JointTrajectoryView<SourceN>& view,
                          std::size_t joint_offset = 0) {
        if (state_.load(std::memory_order_acquire) != static_cast<uint8_t>(TrajectoryState::Empty)) {
            return false;
        }
        if (joint_offset + N > SourceN) {
            return false;
        }
        if (validateTrajectory(view) != nullptr) {
            return false;
        }
        const uint32_t segment_count = view.point_count - 1;
        JointTrajectoryPoint<N> p0;
        JointTrajectoryPoint<N> p1;
        for (uint32_t i = 0; i < segment_count; ++i) {
            detail::copyJointSlice(view.points[i], joint_offset, p0);
            detail::copyJointSlice(view.points[i + 1], joint_offset, p1);
            if (!computeQuinticSegment(p0, p1, segments_[i])) {
                segment_count_ = 0;
                return false;
            }
        }
        segment_count_ = segment_count;
        total_duration_ns_ = view.points[view.point_count - 1].time_from_start_ns;
        sampler_index_ = 0;
        progress_permille_.store(0, std::memory_order_relaxed);
        elapsed_ns_.store(0, std::memory_order_relaxed);
        has_reference_.store(false, std::memory_order_relaxed);
        trajectory_id_.store(view.trajectory_id, std::memory_order_relaxed);
        state_.store(static_cast<uint8_t>(TrajectoryState::Loaded), std::memory_order_release);
        return true;
    }

    // 功能：以当前单调时钟为起点启动已加载的轨迹。
    // 输入：无。输出：成功进入 Scheduled 返回 true；状态非 Loaded 返回 false。
    bool startNow() { return startAt(nowNs()); }

    // 功能：指定 RK3506 本地开始时间（steady_clock 纳秒）启动已加载的轨迹。
    // 输入：start_time_ns - 本地开始时间 [ns]。
    // 输出：成功进入 Scheduled 返回 true；状态非 Loaded 返回 false。
    bool startAt(uint64_t start_time_ns) {
        if (state_.load(std::memory_order_acquire) != static_cast<uint8_t>(TrajectoryState::Loaded)) {
            return false;
        }
        start_time_ns_.store(start_time_ns, std::memory_order_relaxed);
        state_.store(static_cast<uint8_t>(TrajectoryState::Scheduled), std::memory_order_release);
        return true;
    }

    // 功能：清除轨迹，回到 Empty；运行中或已排程时拒绝。
    // 输入：无。输出：清除成功返回 true；Running/Scheduled 状态返回 false。
    bool clearTrajectory() {
        const TrajectoryState state = this->state();
        if (state == TrajectoryState::Running || state == TrajectoryState::Scheduled) {
            return false;
        }
        segment_count_ = 0;
        total_duration_ns_ = 0;
        sampler_index_ = 0;
        progress_permille_.store(0, std::memory_order_relaxed);
        elapsed_ns_.store(0, std::memory_order_relaxed);
        has_reference_.store(false, std::memory_order_relaxed);
        state_.store(static_cast<uint8_t>(TrajectoryState::Empty), std::memory_order_release);
        return true;
    }

    // 功能：执行一拍轨迹推进（实时线程每拍调用一次）。
    // 输入：now_ns - 本拍单调时钟时刻 [ns]（双臂同步时两臂传入同一个值）。
    // 输出：out - 成功输出参考状态时写入本拍 q/dq/ddq；
    //       返回值 - 有可用轨迹参考返回 true；Empty/Loaded/未到开始时间返回 false。
    // 说明：根据本地时间计算进度，不用每拍累加，避免周期抖动造成时间漂移。
    bool update(uint64_t now_ns, JointReference<N>& out) {
        TrajectoryState state = this->state();
        if (state == TrajectoryState::Empty || state == TrajectoryState::Loaded) {
            return false;
        }
        if (state == TrajectoryState::Scheduled) {
            if (now_ns < start_time_ns_.load(std::memory_order_relaxed)) {
                return false;
            }
            state_.store(static_cast<uint8_t>(TrajectoryState::Running), std::memory_order_release);
            state = TrajectoryState::Running;
        }
        if (state == TrajectoryState::Finished) {
            out = final_reference_;
            return true;
        }

        const uint64_t start = start_time_ns_.load(std::memory_order_relaxed);
        const uint64_t elapsed = now_ns > start ? now_ns - start : 0;
        if (segment_count_ == 0 || elapsed >= total_duration_ns_) {
            // 到达终点：采样最终点并保持位置（速度/加速度清零）。
            JointReference<N> final_reference;
            sampleAt(total_duration_ns_, final_reference);
            final_reference.velocity.fill(0.0);
            final_reference.acceleration.fill(0.0);
            final_reference_ = final_reference;
            out = final_reference;
            elapsed_ns_.store(total_duration_ns_, std::memory_order_relaxed);
            progress_permille_.store(1000, std::memory_order_relaxed);
            publishReference(out);
            state_.store(static_cast<uint8_t>(TrajectoryState::Finished), std::memory_order_release);
            return true;
        }

        JointReference<N> reference;
        sampleAt(elapsed, reference);
        out = reference;
        elapsed_ns_.store(elapsed, std::memory_order_relaxed);
        const uint64_t permille = elapsed * 1000ULL / total_duration_ns_;
        progress_permille_.store(
            static_cast<uint32_t>(permille > 1000ULL ? 1000ULL : permille),
            std::memory_order_relaxed);
        publishReference(out);
        return true;
    }

    // 功能：查询当前执行状态。
    // 输入：无。输出：TrajectoryState 枚举值。
    TrajectoryState state() const {
        return static_cast<TrajectoryState>(state_.load(std::memory_order_acquire));
    }

    // 功能：查询执行进度。
    // 输入：无。输出：0~1000 的千分比进度。
    uint32_t progressPermille() const {
        return progress_permille_.load(std::memory_order_relaxed);
    }

    // 功能：查询当前（或最近一次）轨迹编号。
    // 输入：无。输出：trajectory_id。
    uint64_t trajectoryId() const {
        return trajectory_id_.load(std::memory_order_relaxed);
    }

    // 功能：查询轨迹参考是否已采样完成（不代表真实机械臂已到位）。
    // 输入：无。输出：状态为 Finished 返回 true。
    bool isReferenceFinished() const { return state() == TrajectoryState::Finished; }

    // 功能：查询已执行时间。
    // 输入：无。输出：相对轨迹起点的已执行时间 [ns]。
    uint64_t elapsedNs() const { return elapsed_ns_.load(std::memory_order_relaxed); }

    // 功能：读取最近一次发布的参考状态（供状态查询/上报）。
    // 输入：无。输出：reference - 参考状态副本；尚无参考时返回 false。
    // 说明：读侧互斥锁只串行化非实时查询者，实时线程从不获取该锁。
    bool copyCurrentReference(JointReference<N>& reference) const {
        if (!has_reference_.load(std::memory_order_acquire)) {
            return false;
        }
        std::lock_guard<std::mutex> lock(reference_reader_mutex_);
        published_reference_.read(reference);
        return true;
    }

private:
    // 功能：读取单调时钟当前时刻。
    // 输入：无。输出：steady_clock 纳秒数。
    static uint64_t nowNs() {
        return static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch())
                .count());
    }

    // 功能：按执行时间定位轨迹段并求值（实时线程私有）。
    // 输入：elapsed_ns - 相对轨迹起点的时间 [ns]；out - 输出参考状态。
    // 输出：有轨迹段返回 true。
    bool sampleAt(uint64_t elapsed_ns, JointReference<N>& out) {
        if (segment_count_ == 0) {
            return false;
        }
        uint32_t index = sampler_index_;
        if (index >= segment_count_) {
            index = segment_count_ - 1;
        }
        // 正常只向前播放：优先顺序查找下一段。
        while (index + 1 < segment_count_ && elapsed_ns >= segments_[index].end_ns) {
            ++index;
        }
        // 时间异常跳变回退：二分查找兜底。
        if (elapsed_ns < segments_[index].start_ns) {
            uint32_t low = 0;
            uint32_t high = segment_count_ - 1;
            while (low < high) {
                const uint32_t mid = low + (high - low) / 2;
                if (elapsed_ns < segments_[mid].end_ns) {
                    high = mid;
                } else {
                    low = mid + 1;
                }
            }
            index = low;
        }
        sampler_index_ = index;
        evaluateQuinticSegment(segments_[index], elapsed_ns, out);
        return true;
    }

    // 功能：发布本拍参考到查询三缓冲（实时线程唯一写者）。
    // 输入：reference - 本拍参考。输出：无。
    void publishReference(const JointReference<N>& reference) {
        JointReference<N>& snapshot = published_reference_.write();
        snapshot = reference;
        published_reference_.publish();
        has_reference_.store(true, std::memory_order_release);
    }

    std::unique_ptr<QuinticSegment<N>[]> segments_;  // 固定容量段系数缓存（构造期分配）。
    uint32_t segment_count_ = 0;                     // 当前轨迹段数（提交后只读）。
    uint64_t total_duration_ns_ = 0;                 // 当前轨迹总时长 [ns]。
    uint32_t sampler_index_ = 0;                     // 采样段索引（实时线程私有）。
    JointReference<N> final_reference_{};            // 终点保持参考（实时线程私有）。
    std::atomic<uint8_t> state_{static_cast<uint8_t>(TrajectoryState::Empty)};  // 状态机。
    std::atomic<uint64_t> start_time_ns_{0};         // 本地开始时间 [ns]。
    std::atomic<uint64_t> trajectory_id_{0};         // 当前轨迹编号。
    std::atomic<uint64_t> elapsed_ns_{0};            // 已执行时间 [ns]。
    std::atomic<uint32_t> progress_permille_{0};     // 执行进度（0~1000）。
    std::atomic<bool> has_reference_{false};         // 是否已发布过参考。
    mutable std::mutex reference_reader_mutex_;      // 仅串行化非实时查询者。
    mutable arm_hal::TripleBuffer<JointReference<N>> published_reference_;  // 参考快照。
};

}  // namespace arm_control
