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
