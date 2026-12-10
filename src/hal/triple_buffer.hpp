// 三缓冲快照：单写者 + 单读者，无锁、无堆分配、读取结果始终一致。
// 写者（通常是实时线程）写 write() 返回的缓冲区后调用 publish()；
// 读者（通常是非实时线程）调用 read() 取最新已发布快照。
// 约定：同一实例的 read() 不要求多线程安全，多读者需调用方自行串行化；
//       write()/publish() 只能由同一个写线程调用。
#pragma once

#include <atomic>
#include <cstdint>

namespace arm_hal {

// 定长三缓冲快照容器。
template <typename T>
class TripleBuffer {
public:
    // 功能：构造三缓冲；初始中间缓冲为 2 号，尚无已发布数据。
    // 输入：无。输出：可用的三缓冲实例。
    TripleBuffer() : shared_(pack(2, false)) {}

    // 功能：取写缓冲区（写者专用）；写入后需调用 publish() 才对读者可见。
    // 输入：无。输出：写缓冲区引用。
    T& write() noexcept { return buffers_[write_index_]; }

    // 功能：发布写缓冲区（写者专用，无锁）；旧中间缓冲成为新的写缓冲区。
    // 输入：无。输出：无。
    void publish() noexcept {
        const uint8_t old =
            shared_.exchange(pack(write_index_, true), std::memory_order_acq_rel);
        write_index_ = static_cast<int>(old & kIndexMask);
    }

    // 功能：读取最新已发布快照（读者专用，无锁）；没有新数据时返回上一次的快照。
    // 输入：无。输出：out - 快照副本；至少在发布过一次后内容有效。
    void read(T& out) noexcept {
        uint8_t old = shared_.load(std::memory_order_acquire);
        if ((old & kNewData) != 0) {
            // 取走最新快照：把中间缓冲换给读者，读者旧缓冲成为新的中间缓冲。
            if (shared_.compare_exchange_strong(old, pack(read_index_, false),
                                                std::memory_order_acq_rel,
                                                std::memory_order_acquire)) {
                read_index_ = static_cast<int>(old & kIndexMask);
            }
        }
        out = buffers_[read_index_];
    }

private:
    static constexpr uint8_t kNewData = 0x04;   // 共享字中的“有新数据”标志位（bit2）。
    static constexpr uint8_t kIndexMask = 0x03;  // 共享字低两位保存缓冲索引。

    // 功能：把缓冲索引与“新数据”标志打包成一个共享字。
    // 输入：index - 缓冲索引（0~2）；new_data - 是否发布新数据。输出：打包后的字节。
    static constexpr uint8_t pack(int index, bool new_data) noexcept {
        return static_cast<uint8_t>((static_cast<uint8_t>(index) & kIndexMask) |
                                    (new_data ? kNewData : 0));
    }

    T buffers_[3];                        // 三个固定大小的快照缓冲，无动态内存。
    int write_index_ = 0;                 // 写者私有：当前写缓冲索引。
    int read_index_ = 1;                  // 读者私有（多读者需外部串行化）。
    std::atomic<uint8_t> shared_;         // [新数据标志 | 中间缓冲索引]。
};

}  // namespace arm_hal
