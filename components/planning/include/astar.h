#pragma once

#include <cstddef>
#include <cstdint>

#include "tuning.h"
#include "types.h"

namespace perabot::planning {

struct astar_result {
    bool found;
    bool exhausted_budget;
    uint16_t path_len;
    float path_x[config::tuning::max_path_points];
    float path_y[config::tuning::max_path_points];
};

/**
 * @brief Runs bounded A* search on an inflated occupancy grid from start to goal.
 * Unknown cells incur a higher traversal cost than known free cells; occupied cells are blocked.
 * Stops early if max_expanded_nodes is reached so planner work stays bounded per cycle.
 */
astar_result plan_astar_bounded(const core::map_snapshot& inflated_grid,
                              float start_x_m,
                              float start_y_m,
                              float goal_x_m,
                              float goal_y_m,
                              uint32_t max_expanded_nodes);

/**
 * @brief Straightens an A* cell path: from each kept point, jumps to the furthest later point in straight line of
 * sight on the inflated grid (no occupied cell on the segment), so 8-connected 45 deg zig-zags become one straight
 * segment and the robot turns on the spot only where it has to. The kept points are then resampled every step_m
 * (wider if the path would not fit max_out). Returns the output count; 0 if n == 0.
 */
uint16_t smooth_path(const core::map_snapshot& inflated_grid,
                     const float* in_x_m,
                     const float* in_y_m,
                     uint16_t n,
                     float step_m,
                     float* out_x_m,
                     float* out_y_m,
                     uint16_t max_out);

/**
 * @brief Computes a fallback steering waypoint toward the open sector nearest the goal bearing.
 */
void plan_gap_fallback(const core::pose& robot_pose,
                       const core::obstacle_summary& lidar_obs,
                       const core::sonar_sample sonars[5],
                       float goal_x_m,
                       float goal_y_m,
                       float lookahead_m,
                       float& out_target_x_m,
                       float& out_target_y_m);

}  // namespace perabot::planning
