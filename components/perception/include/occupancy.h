#pragma once

#include <cstddef>
#include <cstdint>

#include "geometry.h"
#include "tuning.h"
#include "types.h"

namespace perabot::perception {

enum class cell_state : uint8_t {
    cell_unknown = 0,
    cell_free = 1,
    cell_occupied = 2,
    // Only in snapshots taken with mark_unconfirmed (7b+): occupied, but not by the LiDAR (ultrasonic hits only).
    // Cube completion does not grow these; the planner turns them into cell_occupied before inflating.
    cell_unconfirmed = 3
};

/**
 * @brief Initializes a 2D occupancy grid with unknown interior and occupied outer border.
 */
void init_occupancy(core::map_snapshot& map,
                    float origin_x_m,
                    float origin_y_m,
                    float cell_size_m,
                    uint8_t cols,
                    uint8_t rows);

/**
 * @brief Updates occupancy from valid LiDAR hits (marks hit cell occupied and ray cells free).
 * Invalid/weak/blind-zone points are skipped; unknown is never treated as free.
 */
void update_occupancy_from_lidar(core::map_snapshot& map,
                                 const float* pts_x_m,
                                 const float* pts_y_m,
                                 const bool* valid,
                                 size_t count,
                                 float robot_x_m,
                                 float robot_y_m,
                                 float lidar_x_m = config::geometry::lidar_pose.x_m,
                                 float lidar_y_m = config::geometry::lidar_pose.y_m,
                                 float robot_yaw_rad = 0.0f);

/**
 * @brief Updates occupancy from a close, valid ultrasonic sample transformed into world space.
 */
void update_occupancy_from_sonar(core::map_snapshot& map,
                                 const core::sonar_sample& sonar,
                                 const core::pose& robot_pose);

/**
 * @brief Produces an inflated copy of src where occupied cells expand by inflation_radius_m.
 */
void inflate_occupancy(const core::map_snapshot& src,
                       core::map_snapshot& inflated_out,
                       float inflation_radius_m = config::geometry::trial1_obstacle_inflation_m);

/**
 * @brief Builds an 8-sector obstacle summary from LiDAR sector readings and ultrasonic samples.
 */
core::obstacle_summary build_obstacle_summary(const core::lidar_sector* sector,
                                              const core::sonar_sample sonars[5],
                                              uint64_t now_us,
                                              uint32_t seq);

}  // namespace perabot::perception