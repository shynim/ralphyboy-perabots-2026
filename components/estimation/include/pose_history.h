#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "types.h"

namespace perabot::estimation {

class pose_history {
public:
    static constexpr size_t k_capacity = 256;

    pose_history() noexcept;

    void clear() noexcept;
    void push(const core::pose& current_pose) noexcept;
    bool sample_at(uint64_t time_us, core::pose& out_pose) const noexcept;

    size_t size() const noexcept;
    bool newest(core::pose& out_pose) const noexcept;
    bool oldest(core::pose& out_pose) const noexcept;

private:
    struct slot {
        std::atomic<uint32_t> seq_guard{0};
        core::pose_history_entry entry{};
    };

    slot ring_[k_capacity]{};
    std::atomic<uint64_t> write_count_{0};
};

}  // namespace perabot::estimation
