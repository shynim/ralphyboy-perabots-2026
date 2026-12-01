#pragma once

#include <atomic>
#include <cstdint>

namespace perabot::core {

/**
 * @brief Lock-free single-producer, single-consumer triple buffer for large frames.
 * Writer owns slot write_idx_, consumer owns read_idx_, and middle_idx_ holds
 * the newest completed frame.
 */
template <typename T>
class triple_buffer {
public:
    triple_buffer()
        : slots_{},
          write_idx_(0u),
          middle_idx_(1u),
          read_idx_(2u),
          has_new_(false) {}

    /**
     * @brief Returns the buffer currently owned by the single writer.
     */
    T& acquire_write() {
        return slots_[write_idx_];
    }

    /**
     * @brief Publishes the writer's buffer into the middle slot without blocking.
     */
    void publish() {
        const uint8_t prev_mid = middle_idx_.exchange(write_idx_, std::memory_order_acq_rel);
        write_idx_ = prev_mid;
        has_new_.store(true, std::memory_order_release);
    }

    /**
     * @brief Swaps in a newly published frame if available.
     * @param out_ptr Set to point to the consumer's current stable frame.
     * @return true if a new frame was swapped in, false if no new frame was ready.
     */
    bool acquire_read(const T*& out_ptr) {
        if (has_new_.exchange(false, std::memory_order_acq_rel)) {
            const uint8_t cur_read = read_idx_;
            const uint8_t fresh_mid = middle_idx_.exchange(cur_read, std::memory_order_acq_rel);
            read_idx_ = fresh_mid;
        }
        out_ptr = &slots_[read_idx_];
        return true;
    }

private:
    T slots_[3];
    uint8_t write_idx_;
    std::atomic<uint8_t> middle_idx_;
    uint8_t read_idx_;
    std::atomic<bool> has_new_;
};

}  // namespace perabot::core