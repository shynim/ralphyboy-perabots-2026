#include "deskew.h"

#include <cmath>

#include "units.h"

namespace perabot::perception {

namespace {

uint64_t estimate_point_time_us(const core::lidar_sector& sector,
                               size_t point_idx,
                               size_t total_points) noexcept {
    if (sector.packet_count > 0) {
        const size_t pkt_idx = point_idx / 4u;
        if (pkt_idx < sector.packet_count && sector.packet_time_us[pkt_idx] > 0) {
            const uint64_t base_us = sector.packet_time_us[pkt_idx];
            const size_t sub_idx = point_idx % 4u;
            if (sector.rpm > 1.0f) {
                const float deg_per_pt = 1.0f;
                const float us_per_deg = 60000000.0f / (sector.rpm * 360.0f);
                const uint64_t sub_offset_us =
                    static_cast<uint64_t>(static_cast<float>(sub_idx) * deg_per_pt * us_per_deg);
                return base_us + sub_offset_us;
            }
            return base_us;
        }
    }

    if (total_points <= 1u || sector.end_time_us <= sector.start_time_us) {
        return sector.start_time_us;
    }

    const uint64_t span_us = sector.end_time_us - sector.start_time_us;
    const float alpha = static_cast<float>(point_idx) / static_cast<float>(total_points - 1u);
    return sector.start_time_us +
           static_cast<uint64_t>(static_cast<long double>(alpha) *
                                 static_cast<long double>(span_us));
}

bool lookup_pose_with_fallback(const estimation::pose_history& history,
                               uint64_t query_us,
                               core::pose& out_pose) noexcept {
    if (history.sample_at(query_us, out_pose)) {
        return true;
    }
    core::pose oldest{};
    core::pose newest{};
    if (!history.oldest(oldest) || !history.newest(newest)) {
        return false;
    }
    if (query_us <= oldest.timestamp_us) {
        out_pose = oldest;
        return true;
    }
    out_pose = newest;
    return true;
}

}  // namespace

void deskew::set_lidar_extrinsics(float lidar_x_m,
                                  float lidar_y_m,
                                  float lidar_yaw_offset_rad,
                                  float lidar_dir_sign) noexcept {
    lidar_x_m_ = lidar_x_m;
    lidar_y_m_ = lidar_y_m;
    lidar_yaw_offset_rad_ = lidar_yaw_offset_rad;
    lidar_dir_sign_ = (lidar_dir_sign < 0.0f) ? -1.0f : 1.0f;
}

size_t deskew::deskew_sector_to_trial_frame(const core::lidar_sector& sector,
                                            const estimation::pose_history& history,
                                            deskewed_point* out_points,
                                            size_t max_out) const noexcept {
    if (out_points == nullptr || max_out == 0) {
        return 0;
    }

    const size_t count =
        (static_cast<size_t>(sector.point_count) < max_out)
            ? static_cast<size_t>(sector.point_count)
            : max_out;

    size_t valid_count = 0;
    for (size_t i = 0; i < count; ++i) {
        deskewed_point& pt = out_points[i];
        pt.timestamp_us = estimate_point_time_us(sector, i, count);
        pt.range_m = sector.range_m[i];
        pt.bearing_rad = core::wrap_angle_rad(lidar_dir_sign_ * sector.angle_rad[i] +
                                              lidar_yaw_offset_rad_);
        pt.flags = sector.flags[i];
        pt.x_world_m = 0.0f;
        pt.y_world_m = 0.0f;
        pt.valid = false;

        const bool flag_invalid = ((pt.flags & 0x80u) != 0u);
        const bool range_ok = (pt.range_m >= k_min_valid_range_m) &&
                              (pt.range_m <= k_max_valid_range_m) &&
                              std::isfinite(pt.range_m);
        if (flag_invalid || !range_ok) {
            continue;
        }

        core::pose pose_at_pt{};
        if (!lookup_pose_with_fallback(history, pt.timestamp_us, pose_at_pt)) {
            continue;
        }

        const float x_lidar = pt.range_m * std::cos(pt.bearing_rad);
        const float y_lidar = pt.range_m * std::sin(pt.bearing_rad);

        const float cos_off = std::cos(lidar_yaw_offset_rad_);
        const float sin_off = std::sin(lidar_yaw_offset_rad_);
        const float x_robot = lidar_x_m_ + (x_lidar * cos_off - y_lidar * sin_off);
        const float y_robot = lidar_y_m_ + (x_lidar * sin_off + y_lidar * cos_off);

        const float cos_yaw = std::cos(pose_at_pt.angle_rad);
        const float sin_yaw = std::sin(pose_at_pt.angle_rad);
        pt.x_world_m = pose_at_pt.x_m + (x_robot * cos_yaw - y_robot * sin_yaw);
        pt.y_world_m = pose_at_pt.y_m + (x_robot * sin_yaw + y_robot * cos_yaw);
        pt.valid = true;
        ++valid_count;
    }

    return valid_count;
}

void deskew::deskew_sector_to_trial_frame(const core::lidar_sector& sector,
                                          const estimation::pose_history& history,
                                          float* out_x_world,
                                          float* out_y_world,
                                          bool* out_valid,
                                          size_t max_pts) const noexcept {
    if (out_x_world == nullptr || out_y_world == nullptr || out_valid == nullptr || max_pts == 0) {
        return;
    }

    const size_t count =
        (static_cast<size_t>(sector.point_count) < max_pts)
            ? static_cast<size_t>(sector.point_count)
            : max_pts;

    for (size_t i = 0; i < count; ++i) {
        out_x_world[i] = 0.0f;
        out_y_world[i] = 0.0f;
        out_valid[i] = false;

        const float range_m = sector.range_m[i];
        const uint8_t flags = sector.flags[i];
        const bool flag_invalid = ((flags & 0x80u) != 0u);
        const bool range_ok = (range_m >= k_min_valid_range_m) &&
                              (range_m <= k_max_valid_range_m) &&
                              std::isfinite(range_m);
        if (flag_invalid || !range_ok) {
            continue;
        }

        const uint64_t pt_time_us = estimate_point_time_us(sector, i, count);
        core::pose pose_at_pt{};
        if (!lookup_pose_with_fallback(history, pt_time_us, pose_at_pt)) {
            continue;
        }

        const float bearing = core::wrap_angle_rad(lidar_dir_sign_ * sector.angle_rad[i] +
                                                   lidar_yaw_offset_rad_);
        const float x_lidar = range_m * std::cos(bearing);
        const float y_lidar = range_m * std::sin(bearing);

        const float cos_off = std::cos(lidar_yaw_offset_rad_);
        const float sin_off = std::sin(lidar_yaw_offset_rad_);
        const float x_robot = lidar_x_m_ + (x_lidar * cos_off - y_lidar * sin_off);
        const float y_robot = lidar_y_m_ + (x_lidar * sin_off + y_lidar * cos_off);

        const float cos_yaw = std::cos(pose_at_pt.angle_rad);
        const float sin_yaw = std::sin(pose_at_pt.angle_rad);
        out_x_world[i] = pose_at_pt.x_m + (x_robot * cos_yaw - y_robot * sin_yaw);
        out_y_world[i] = pose_at_pt.y_m + (x_robot * sin_yaw + y_robot * cos_yaw);
        out_valid[i] = true;
    }
}

}  // namespace perabot::perception
