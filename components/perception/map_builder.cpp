#include "map_builder.h"

#include <cmath>

#include "units.h"

namespace perabot::perception {

namespace {

constexpr uint8_t k_flag_valid = 0x01u;  // lidar_driver: not invalid and range in 0.15..6 m
constexpr size_t k_points_per_packet = 4u;

// When point i was measured: its packet's time (lidar_driver stamps each packet) + 1 deg per point at the
// sector's rpm. Without packet times, spread evenly over the sector.
uint64_t point_time_us(const core::lidar_sector& s, size_t i) noexcept {
    const size_t pkt = i / k_points_per_packet;
    if (pkt < s.packet_count && pkt < config::tuning::max_sector_packets && s.packet_time_us[pkt] > 0u) {
        const float us_per_deg = (s.rpm > 1.0f) ? 60000000.0f / (s.rpm * 360.0f) : 0.0f;
        return s.packet_time_us[pkt] +
               static_cast<uint64_t>(static_cast<float>(i % k_points_per_packet) * us_per_deg);
    }
    if (s.point_count <= 1u || s.end_time_us <= s.start_time_us) {
        return s.end_time_us;
    }
    return s.start_time_us + (s.end_time_us - s.start_time_us) * i / (s.point_count - 1u);
}

}  // namespace

bool map_builder::init(float origin_x_m, float origin_y_m, float cell_m, uint8_t cols, uint8_t rows,
                       bool border_walls, const map_builder_params& params) noexcept {
    p_ = params;
    stats_ = map_builder_stats{};
    last_n_ = 0u;
    prev_n_ = 0u;
    return grid_.init(origin_x_m, origin_y_m, cell_m, cols, rows, border_walls);
}

size_t map_builder::add_sector(const core::lidar_sector& sector, const estimation::pose_history& history) noexcept {
    ++stats_.sectors;
    last_n_ = 0u;
    const size_t n = (sector.point_count < k_max_points) ? sector.point_count : k_max_points;
    core::pose newest{};
    const bool have_newest = history.newest(newest);
    core::pose end_pose{};
    bool have_end = history.sample_at(sector.end_time_us, end_pose);
    if (!have_end && have_newest) {
        end_pose = newest;
        have_end = true;
    }
    auto valid = [&](size_t i) {
        const float r = sector.range_m[i];
        return (sector.flags[i] & k_flag_valid) != 0u && std::isfinite(r) && r >= config::tuning::lidar_min_range_m &&
               r <= config::tuning::lidar_max_range_m;
    };
    // Noise filter: does beam i have min_support agreeing beams among its 4 nearest (+-2 deg)?
    constexpr float k_max_gap_rad = 2.6f * core::k_deg_to_rad;
    auto supported = [&](size_t i) {
        const float r = sector.range_m[i];
        const float a = sector.angle_rad[i];
        const float tol = std::fmax(p_.support_tol_m, p_.support_tol_rel * r);
        int cands = 0;
        int agree = 0;
        auto check = [&](float rj, float aj) {
            if (std::fabs(core::wrap_angle_rad(aj - a)) > k_max_gap_rad) return;
            ++cands;
            if (std::fabs(rj - r) <= tol) ++agree;
        };
        for (int d = -2; d <= 2; ++d) {
            if (d == 0) continue;
            const long j = static_cast<long>(i) + d;
            if (j >= 0 && j < static_cast<long>(n)) {
                if (valid(static_cast<size_t>(j))) check(sector.range_m[j], sector.angle_rad[j]);
                else if (std::fabs(core::wrap_angle_rad(sector.angle_rad[j] - a)) <= k_max_gap_rad) ++cands;
            } else if (j < 0 && static_cast<long>(prev_n_) + j >= 0) {
                const size_t k = static_cast<size_t>(static_cast<long>(prev_n_) + j);  // -1 -> newest carried
                check(prev_r_[k], prev_a_[k]);
            }
        }
        // At a sector's end the next beams are not here yet: one agreeing neighbour is enough there.
        const int need = (cands >= 3) ? p_.min_support : 1;
        return agree >= need;
    };
    size_t used = 0u;
    for (size_t i = 0u; i < n; ++i) {
        const float range = sector.range_m[i];
        if (!valid(i)) {
            ++stats_.points_invalid;
            continue;
        }
        const bool keep = p_.min_support == 0u || supported(i);
        core::pose pp{};
        bool ok = false;
        if (p_.deskew) {
            const int64_t t = static_cast<int64_t>(point_time_us(sector, i)) + p_.time_offset_us;
            const uint64_t tu = (t > 0) ? static_cast<uint64_t>(t) : 0u;
            ok = history.sample_at(tu, pp);
            if (!ok && have_newest && tu > newest.timestamp_us && tu - newest.timestamp_us <= p_.max_extrapolate_us) {
                pp = newest;  // CTRL is at most a tick behind the LiDAR
                ok = true;
            }
        } else {
            pp = end_pose;
            ok = have_end;
        }
        if (!ok) {
            ++stats_.points_no_pose;
            continue;
        }
        if (std::fabs(pp.turn_rate_radps) > p_.max_turn_rate_radps) {
            ++stats_.points_turning;
            continue;
        }
        const float c = std::cos(pp.angle_rad);
        const float s = std::sin(pp.angle_rad);
        const float lx = pp.x_m + c * p_.lidar_x_m - s * p_.lidar_y_m;  // LiDAR centre in the map frame
        const float ly = pp.y_m + s * p_.lidar_x_m + c * p_.lidar_y_m;
        const float a = pp.angle_rad + sector.angle_rad[i];
        const float px = lx + range * std::cos(a);
        const float py = ly + range * std::sin(a);
        if (keep) {
            grid_.add_ray(lx, ly, px, py);
            ++used;
        } else {
            ++stats_.points_lone;  // a lone return: neither a hit nor a free ray
        }
        last_x_[last_n_] = px;
        last_y_[last_n_] = py;
        last_r_[last_n_] = range;
        last_k_[last_n_] = keep;
        ++last_n_;
    }
    // Carry the last two valid beams into the next sector's filter.
    uint8_t got = 0u;
    float cr[2]{};
    float ca[2]{};
    for (size_t i = n; i > 0u && got < 2u; --i) {
        if (!valid(i - 1u)) continue;
        cr[got] = sector.range_m[i - 1u];
        ca[got] = sector.angle_rad[i - 1u];
        ++got;
    }
    if (got == 2u) {  // oldest first
        prev_r_[0] = cr[1]; prev_a_[0] = ca[1];
        prev_r_[1] = cr[0]; prev_a_[1] = ca[0];
        prev_n_ = 2u;
    } else if (got == 1u) {
        if (prev_n_ == 2u) { prev_r_[0] = prev_r_[1]; prev_a_[0] = prev_a_[1]; prev_n_ = 1u; }
        prev_r_[prev_n_] = cr[0]; prev_a_[prev_n_] = ca[0];
        prev_n_ = static_cast<uint8_t>(prev_n_ + 1u);
    }
    stats_.points_used += static_cast<uint32_t>(used);
    return used;
}

}  // namespace perabot::perception
