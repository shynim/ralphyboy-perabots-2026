#pragma once

#include <cstddef>
#include <cstdint>

#include "geometry.h"
#include "occupancy_grid.h"
#include "pose_history.h"
#include "tuning.h"
#include "types.h"

namespace perabot::perception {

// PERCEPT stage (step 6a): LiDAR sectors -> map. Every point gets the robot pose at its own time from the shared
// pose_history (CTRL writes it on core 1, lock-free), so a scan taken while driving or turning lands where it was
// measured (deskew). Sector angles come from lidar_driver already in the robot frame (it applies the angle
// calibration, set_angle_calib); this adds the LiDAR's mounting position. Points are skipped when their pose is not
// in the history (too old, or newer than the newest pose + max_extrapolate_us) and while the robot turns faster
// than max_turn_rate_radps (a few ms of IMU / LiDAR timing error is degrees there).
struct map_builder_params {
    float lidar_x_m = config::geometry::lidar_pose.x_m;
    float lidar_y_m = config::geometry::lidar_pose.y_m;
    int32_t time_offset_us = config::tuning::lidar_point_time_offset_us;  // + = points were measured later
    uint32_t max_extrapolate_us = 20000u;
    float max_turn_rate_radps = config::tuning::map_max_turn_rate_radps;
    bool deskew = true;
    // Noise filter (7 Dec): a return is kept only if `min_support` of its 4 nearest beams (+-2 deg) are valid and
    // within support_tol (abs or rel x range) of it. A real face gives a run of agreeing beams; a ghost (a beam
    // split over a box edge, landing between the box and the wall behind) is one or two lone beams, and repeats
    // every turn while the robot stands still, so evidence alone latched it.
    uint8_t min_support = config::tuning::lidar_min_support;
    float support_tol_m = config::tuning::lidar_support_tol_m;
    float support_tol_rel = config::tuning::lidar_support_tol_rel;  // false: every point uses the pose at the sector's end (tests: what deskew is worth)
};

struct map_builder_stats {
    uint32_t sectors;
    uint32_t points_used;
    uint32_t points_invalid;  // driver flags / range
    uint32_t points_no_pose;
    uint32_t points_turning;
    uint32_t points_lone;     // dropped by the noise filter
};

class map_builder {
public:
    static constexpr size_t k_max_points = config::tuning::max_sector_points;

    map_builder() noexcept = default;

    bool init(float origin_x_m, float origin_y_m, float cell_m, uint8_t cols, uint8_t rows, bool border_walls,
              const map_builder_params& params) noexcept;
    // Returns the points added to the map.
    size_t add_sector(const core::lidar_sector& sector, const estimation::pose_history& history) noexcept;

    occupancy_grid& grid() noexcept { return grid_; }
    const occupancy_grid& grid() const noexcept { return grid_; }
    const map_builder_stats& stats() const noexcept { return stats_; }
    // The last sector's points in the map frame (telemetry / viewer).
    // ... and each one's range from the LiDAR (m), same order.
    const float* last_ranges() const noexcept { return last_r_; }
    // ... and whether each went into the map (false: dropped by the noise filter, shown grey).
    const bool* last_kept() const noexcept { return last_k_; }
    size_t last_points(const float*& x_m, const float*& y_m) const noexcept {
        x_m = last_x_;
        y_m = last_y_;
        return last_n_;
    }

private:
    occupancy_grid grid_{};
    map_builder_params p_{};
    map_builder_stats stats_{};
    float last_x_[k_max_points]{};
    float last_y_[k_max_points]{};
    float last_r_[k_max_points]{};
    bool last_k_[k_max_points]{};
    // The previous sector's last two valid beams (the filter looks across the sector boundary).
    float prev_r_[2]{};
    float prev_a_[2]{};
    uint8_t prev_n_{0u};
    size_t last_n_{0u};
};

}  // namespace perabot::perception
