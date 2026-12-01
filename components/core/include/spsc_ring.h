#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace perabot::core {

/**
 * @brief Lock-free single-producer, single-consumer ring buffer for streaming data.
 * Uses Capacity + 1 storage slots so full vs. empty is unambiguous without locks.
 */
template <typename T, size_t Capacity>
class spsc_ring {
public:
    static_assert(Capacity > 0u, "spsc_ring Capacity must be > 0");

    spsc_ring()
        : buf_{},
          head_(0u),
          tail_(0u) {}

    /**
     * @brief Pushes an item from the single producer.
     * @return true on success, false if the ring is full.
     */
    bool push(const T& item) {
        const size_t h = head_.load(std::memory_order_relaxed);
        const size_t next = increment(h);
        if (next == tail_.load(std::memory_order_acquire)) {
            return false;
        }
        std::memcpy(&buf_[h], &item, sizeof(T));
        head_.store(next, std::memory_order_release);
        return true;
    }

    /**
     * @brief Pops an item from the single consumer.
     * @return true if an item was popped into out, false if empty.
     */
    bool pop(T& out) {
        const size_t t = tail_.load(std::memory_order_relaxed);
        if (t == head_.load(std::memory_order_acquire)) {
            return false;
        }
        std::memcpy(&out, &buf_[t], sizeof(T));
        tail_.store(increment(t), std::memory_order_release);
        return true;
    }

    /**
     * @brief Returns current number of queued items (approximate across threads).
     */
    size_t size() const {
        const size_t h = head_.load(std::memory_order_acquire);
        const size_t t = tail_.load(std::memory_order_acquire);
        if (h >= t) {
            return h - t;
        }
        return (k_slot_count - t) + h;
    }

    /**
     * @brief Resets head and tail pointers to empty.
     * @note Call only when producer and consumer are idle or synchronized.
     */
    void clear() {
        tail_.store(0u, std::memory_order_relaxed);
        head_.store(0u, std::memory_order_release);
    }

private:
    static constexpr size_t k_slot_count = Capacity + 1u;

    static size_t increment(size_t idx) {
        ++idx;
        return (idx >= k_slot_count) ? 0u : idx;
    }

    T buf_[k_slot_count];
    std::atomic<size_t> head_;
    std::atomic<size_t> tail_;
};

}  // namespace perabot::core