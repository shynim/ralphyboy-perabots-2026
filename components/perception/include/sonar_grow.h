// Sonar growth (7 Dec, user): sonar pings rarely land exactly on the cells the LiDAR found, they land around them.
// A repeated echo (driving or standing still) whose point on the sonar's axis is close to an obstacle the map
// already has (sensed: a LiDAR return or a placed sonar point) grows that obstacle out to it: the cells from the
// obstacle to the point get weight (two pings make a cell an obstacle).
// Limits: never from nothing (needs a sensed cell within max_grow_m; grown cells never anchor, so no creeping),
// never shrinks, echoes explained by an arena wall are ignored.
#pragma once

#include <cstdint>

#include "geometry.h"
#include "occupancy_grid.h"
#include "tuning.h"

namespace perabot::perception {

struct sonar_grow_params {
    float max_range_m = config::tuning::sonar_map_max_m;
    float min_range_m = 0.02f;
    float hear_half_rad = config::tuning::sonar_hear_half_rad;
    float max_grow_m = config::tuning::sonar_grow_max_m;    // a grown cell is at most this far from a sensed cell
    float wall_tol_m = config::tuning::sonar_grow_wall_tol_m;
    int16_t weight = config::tuning::sonar_grow_weight;     // per ping and cell (occupied at map_occupied_evidence)
    float field_w_m = config::geometry::trial1_field_width_m;   // the arena walls (x = 0 / w, y = 0 / l); 0 = none
    float field_l_m = config::geometry::trial1_field_length_m;
};

struct sonar_grow_result {
    bool wall;      // the echo fits an arena wall: not used
    bool anchored;  // a sensed cell is close enough to the echo point
    uint8_t cells;  // cells that got weight
};

// One repeated echo r of a sonar at (sx, sy) looking along axis, all in the map frame.
sonar_grow_result grow_from_echo(occupancy_grid& grid, float sx_m, float sy_m, float axis_rad, float range_m,
                                 const sonar_grow_params& p) noexcept;

}  // namespace perabot::perception
