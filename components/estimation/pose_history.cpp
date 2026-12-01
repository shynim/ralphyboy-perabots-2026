#include "pose_history.h"

#include <cmath>

#include "units.h"

namespace perabot::estimation {

namespace {

float lerp_float(float a, float b, float alpha) noexcept {
    return a + (b - a) * alpha;
}

core::pose interpolate_pose(const core::pose& p0, const core::pose& p1, float alpha) noexcept {
    const float clamped_alpha = core::clamp_float(alpha, 0.0f, 1.0f);
    const float delta_angle = core::wrap_angle_rad(p1.angle_rad - p0.angle_rad);

    core::pose out{};
    out.timestamp_us = static_cast<uint64_t>(
        static_cast<long double>(p0.timestamp_us) +
        static_cast<long double>(clamped_alpha) *
            static_cast<long double>(p1.timestamp_us - p0.timestamp_us));
    out.seq = (clamped_alpha < 0.5f) ? p0.seq : p1.seq;
    out.x_m = lerp_float(p0.x_m, p1.x_m, clamped_alpha);
    out.y_m = lerp_float(p0.y_m, p1.y_m, clamped_alpha);
    out.angle_rad = core::wrap_angle_rad(p0.angle_rad + delta_angle * clamped_alpha);
    out.speed_mps = lerp_float(p0.speed_mps, p1.speed_mps, clamped_alpha);
    out.turn_rate_radps = lerp_float(p0.turn_rate_radps, p1.turn_rate_radps, clamped_alpha);
    out.quality = lerp_float(p0.quality, p1.quality, clamped_alpha);
    return out;
}

}  // namespace

pose_history::pose_history() noexcept {
    clear();
}

void pose_history::clear() noexcept {
    write_count_.store(0, std::memory_order_relaxed);
    for (size_t i = 0; i < k_capacity; ++i) {
        ring_[i].seq_guard.store(0, std::memory_order_relaxed);
        ring_[i].entry = core::pose_history_entry{};
    }
    std::atomic_thread_fence(std::memory_order_release);
}

void pose_history::push(const core::pose& current_pose) noexcept {
    const uint64_t idx = write_count_.load(std::memory_order_relaxed);
    const size_t slot_idx = static_cast<size_t>(idx % k_capacity);
    slot& s = ring_[slot_idx];

    const uint32_t prev_guard = s.seq_guard.load(std::memory_order_relaxed);
    const uint32_t write_guard = prev_guard + 1u;
    s.seq_guard.store(write_guard, std::memory_order_release);

    s.entry.timestamp_us = current_pose.timestamp_us;
    s.entry.seq = current_pose.seq;
    s.entry.state = current_pose;

    s.seq_guard.store(write_guard + 1u, std::memory_order_release);
    write_count_.store(idx + 1u, std::memory_order_release);
}

bool pose_history::sample_at(uint64_t time_us, core::pose& out_pose) const noexcept {
    for (int attempt = 0; attempt < 4; ++attempt) {
        const uint64_t end_count = write_count_.load(std::memory_order_acquire);
        if (end_count == 0) {
            return false;
        }

        const uint64_t start_count =
            (end_count > static_cast<uint64_t>(k_capacity))
                ? (end_count - static_cast<uint64_t>(k_capacity))
                : 0;

        auto read_slot = [&](uint64_t abs_idx, core::pose_history_entry& out_entry,
                             uint32_t& out_guard) -> bool {
            const slot& s = ring_[static_cast<size_t>(abs_idx % k_capacity)];
            const uint32_t g1 = s.seq_guard.load(std::memory_order_acquire);
            if ((g1 & 1u) != 0u) {
                return false;
            }
            out_entry = s.entry;
            std::atomic_thread_fence(std::memory_order_acquire);
            const uint32_t g2 = s.seq_guard.load(std::memory_order_acquire);
            if (g1 != g2) {
                return false;
            }
            out_guard = g2;
            return true;
        };

        core::pose_history_entry oldest_entry{};
        uint32_t oldest_guard = 0;
        if (!read_slot(start_count, oldest_entry, oldest_guard)) {
            continue;
        }

        core::pose_history_entry newest_entry{};
        uint32_t newest_guard = 0;
        if (!read_slot(end_count - 1u, newest_entry, newest_guard)) {
            continue;
        }

        if (time_us < oldest_entry.timestamp_us || time_us > newest_entry.timestamp_us) {
            return false;
        }

        if (time_us == oldest_entry.timestamp_us) {
            out_pose = oldest_entry.state;
            return true;
        }
        if (time_us == newest_entry.timestamp_us || end_count - start_count == 1u) {
            out_pose = newest_entry.state;
            return true;
        }

        uint64_t lo = start_count;
        uint64_t hi = end_count - 1u;
        while (lo + 1u < hi) {
            const uint64_t mid = lo + (hi - lo) / 2u;
            core::pose_history_entry mid_entry{};
            uint32_t mid_guard = 0;
            if (!read_slot(mid, mid_entry, mid_guard)) {
                lo = start_count;
                break;
            }
            if (mid_entry.timestamp_us <= time_us) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        if (lo == start_count && (end_count - start_count) > 2u) {
            core::pose_history_entry check_entry{};
            uint32_t check_guard = 0;
            if (!read_slot(lo, check_entry, check_guard)) {
                continue;
            }
        }

        core::pose_history_entry left_entry{};
        uint32_t left_guard = 0;
        core::pose_history_entry right_entry{};
        uint32_t right_guard = 0;
        if (!read_slot(lo, left_entry, left_guard) ||
            !read_slot(hi, right_entry, right_guard)) {
            continue;
        }

        const uint64_t post_count = write_count_.load(std::memory_order_acquire);
        if (post_count - end_count > static_cast<uint64_t>(k_capacity) - (hi - start_count)) {
            continue;
        }
        if (right_entry.timestamp_us <= left_entry.timestamp_us) {
            out_pose = left_entry.state;
            return true;
        }

        const uint64_t span_us = right_entry.timestamp_us - left_entry.timestamp_us;
        const uint64_t offset_us =
            (time_us > left_entry.timestamp_us) ? (time_us - left_entry.timestamp_us) : 0;
        const float alpha = static_cast<float>(offset_us) / static_cast<float>(span_us);
        out_pose = interpolate_pose(left_entry.state, right_entry.state, alpha);
        return true;
    }

    return false;
}

size_t pose_history::size() const noexcept {
    const uint64_t count = write_count_.load(std::memory_order_acquire);
    return (count < static_cast<uint64_t>(k_capacity)) ? static_cast<size_t>(count) : k_capacity;
}

bool pose_history::newest(core::pose& out_pose) const noexcept {
    const uint64_t count = write_count_.load(std::memory_order_acquire);
    if (count == 0) {
        return false;
    }
    const slot& s = ring_[static_cast<size_t>((count - 1u) % k_capacity)];
    const uint32_t g1 = s.seq_guard.load(std::memory_order_acquire);
    if ((g1 & 1u) != 0u) {
        return false;
    }
    out_pose = s.entry.state;
    const uint32_t g2 = s.seq_guard.load(std::memory_order_acquire);
    return (g1 == g2) && ((g2 & 1u) == 0u);
}

bool pose_history::oldest(core::pose& out_pose) const noexcept {
    const uint64_t count = write_count_.load(std::memory_order_acquire);
    if (count == 0) {
        return false;
    }
    const uint64_t idx =
        (count > static_cast<uint64_t>(k_capacity)) ? (count - static_cast<uint64_t>(k_capacity)) : 0;
    const slot& s = ring_[static_cast<size_t>(idx % k_capacity)];
    const uint32_t g1 = s.seq_guard.load(std::memory_order_acquire);
    if ((g1 & 1u) != 0u) {
        return false;
    }
    out_pose = s.entry.state;
    const uint32_t g2 = s.seq_guard.load(std::memory_order_acquire);
    return (g1 == g2) && ((g2 & 1u) == 0u);
}

}  // namespace perabot::estimation
