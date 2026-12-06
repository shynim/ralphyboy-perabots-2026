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
// Keep-away (Trial 1 v2, 6 Dec): shortest paths hug the margin's edge, so the front sonars hear the box and the robot
// stops to probe. With a keep_away, cells near the margin cost more (A*) and straightening may not bring the path
// nearer to it than A* went: the path takes the middle of a wide gap and squeezes to the margin only where it must.
// clear_thirds: compute_clearance() of the same inflated grid, one byte per cell.
struct keep_away {
    const uint8_t* clear_thirds;
    float comfort_m;  // the band beyond the margin's first free cell that costs extra
    float weight;     // extra cost factor next to the margin, falling linearly to 0 at comfort_m
};

// Each cell's distance to the nearest blocked cell of the inflated grid (3-4 chamfer: thirds of a cell, 255 cap);
// 0 on blocked cells. out has cols * rows bytes.
void compute_clearance(const core::map_snapshot& inflated_grid, uint8_t* out_thirds) noexcept;

astar_result plan_astar_bounded(const core::map_snapshot& inflated_grid,
                              float start_x_m,
                              float start_y_m,
                              float goal_x_m,
                              float goal_y_m,
                              uint32_t max_expanded_nodes,
                              float unknown_penalty = 0.5f,  // extra cost per metre of unknown, x the step
                              const keep_away* keep = nullptr);

/**
 * @brief Distance from a point to the nearest occupied cell's edge, capped at cap_m. The nearest point of that cell
 * goes to near_x/near_y (unchanged when nothing is within cap_m).
 */
float obstacle_clearance_m(const core::map_snapshot& obstacles, float x_m, float y_m, float cap_m,
                           float* near_x_m = nullptr, float* near_y_m = nullptr);

// Optional rule for smooth_path: straightening puts every corner on the margin's edge, but a corner sharper than
// sharp_rad is a stop and turn on the spot, which sweeps radius_m. Such corners are moved away from the nearest
// obstacle (in `obstacles`, the grid before inflation) until radius_m clear, if both segments stay clear.
struct pivot_rule {
    const core::map_snapshot* obstacles;
    float radius_m;
    float sharp_rad;
};

/**
 * @brief Straightens an A* cell path: from each kept point, jumps to the furthest later point in straight line of
 * sight on the inflated grid (no occupied cell on the segment), so 8-connected 45 deg zig-zags become one straight
 * segment and the robot turns on the spot only where it has to. The kept points are then resampled every step_m
 * (wider if the path would not fit max_out). With a pivot_rule, sharp corners are then moved clear (see pivot_rule).
 * Returns the output count; 0 if n == 0.
 */
uint16_t smooth_path(const core::map_snapshot& inflated_grid,
                     const float* in_x_m,
                     const float* in_y_m,
                     uint16_t n,
                     float step_m,
                     float* out_x_m,
                     float* out_y_m,
                     uint16_t max_out,
                     const pivot_rule* pivots = nullptr,
                     const keep_away* keep = nullptr);

/**
 * @brief Replan check: the first path point at or after `from` whose segment from the point before crosses an occupied
 * cell (or leaves the map) on the inflated grid; n if the rest of the path is clear.
 */
uint16_t first_blocked_point(const core::map_snapshot& inflated_grid,
                             const float* x_m,
                             const float* y_m,
                             uint16_t n,
                             uint16_t from);

/**
 * @brief Where A* should start when the robot stands inside the margin (a pose a few mm in after passing a cube at
 * the margin's edge, or a map that grew around it): the centre of the nearest free cell within max_m, so the path
 * first backs out of the margin, away from the obstacle. The caller puts the robot's own position in front of the
 * path. Returns false if there is no free cell that close (the robot is truly boxed in). A free start is returned
 * unchanged.
 */
bool escape_start(const core::map_snapshot& inflated_grid,
                  float x_m,
                  float y_m,
                  float max_m,
                  float& out_x_m,
                  float& out_y_m);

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
