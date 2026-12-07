#pragma once

#include <cstddef>
#include <cstdint>

#include "maze_evidence.h"

namespace perabot::perception {

// Maze lock (Trial 2 start): from LiDAR points of the white maze walls near the robot, find
//  1. the heading error: the rotation (about the robot) that lines the walls up with the x / y axes,
//  2. the pitch: the configured one by default (pitch_min = pitch_max). The start view spans too few wall lines to
//     measure it: in the simulator a fit even within +-2 % ended at its limits. A pitch range is searched only if
//     the caller gives one (e.g. from points gathered over a longer run),
//  3. the grid: the wall lines nearest to where the maze should be (its west boundary and its top (entry side)
//     boundary, which are next to the robot at the start; the far boundary would multiply a pitch error).
// Points must be in beam order (consecutive beams of a scan next to each other): a point's own wall direction comes
// from its neighbours. Wall faces are +-t/2 from the centrelines; the fit lands between (a few mm).
struct maze_lock_params {
    float nominal_pitch_m = config::geometry::maze_cell_pitch_m;
    float pitch_min_m = config::geometry::maze_cell_pitch_m;
    float pitch_max_m = config::geometry::maze_cell_pitch_m;
    float max_rot_rad = 0.105f;      // +-6 deg: the robot is placed by hand
    float west_x_m = config::geometry::maze_origin_x_m;  // where the west boundary should be
    float top_y_m = config::geometry::maze_origin_y_m +
                    static_cast<float>(config::geometry::maze_rows) * config::geometry::maze_cell_pitch_m;
    uint16_t min_points = 20u;       // per direction
    float min_resultant = 0.6f;      // phase agreement (1 = every point on a line)
};

struct maze_lock_result {
    bool ok;
    float rot_rad;    // add to the robot heading (points rotate by this about the pivot)
    maze_grid grid;   // in the corrected frame
    float resultant_x;
    float resultant_y;
    uint16_t n_xwall;  // points on walls across x (vertical lines)
    uint16_t n_ywall;
};

// Scratch space for the fit (36 KB: the caller puts it in PSRAM on the robot). Points past k_points are ignored.
struct maze_lock_work {
    static constexpr size_t k_points = 4096u;
    float rx[k_points];
    float ry[k_points];
    uint8_t kind[k_points];
};

maze_lock_result fit_maze_grid(const float* x, const float* y, size_t n, float pivot_x, float pivot_y,
                               const maze_lock_params& prm, maze_lock_work& work) noexcept;

}  // namespace perabot::perception
