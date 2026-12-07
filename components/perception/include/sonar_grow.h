// Sonar growth (7 Dec, user): an echo alone is ambiguous (the perpendicular distance to some face within +-42 deg of
// the axis, calibration B), but next to an obstacle the map already has (sensed: a LiDAR return or a placed sonar
// point) it says where that obstacle's face runs. Driving or standing still, a confirmed echo:
//   - explained by an arena wall: ignored;
//   - an anchor = a sensed cell in the cone that a face at distance r can pass through: the face touches the circle
//     of radius r around the sensor at the foot F, so it runs from the anchor P to F;
//   - the anchor nearest its foot wins; another anchor that fits about as well but with a face turned another way:
//     ambiguous, nothing grows;
//   - the cells from P toward F get weight, never further than max_grow_m from a sensed cell (grown cells never
//     anchor), so an obstacle grows by at most max_grow_m all round. A few pings are needed per cell.
// It never creates an obstacle from nothing and never shrinks one: unknown obstacles stay with the probe / scans.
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
    float max_link_m = config::tuning::sonar_grow_link_m;   // anchor to foot along the face (further: not sure)
    float tol_m = config::tuning::sonar_grow_tol_m;         // echo vs geometry
    float turn_apart_rad = 0.26f;                           // 15 deg: faces turned more apart = another face
    int16_t weight = config::tuning::sonar_grow_weight;     // per ping and cell (occupied at map_occupied_evidence)
    float field_w_m = config::geometry::trial1_field_width_m;   // the arena walls (x = 0 / w, y = 0 / l); 0 = none
    float field_l_m = config::geometry::trial1_field_length_m;
};

struct sonar_grow_result {
    bool wall;        // the echo fits an arena wall: not used
    bool anchored;    // a sensed cell explains it
    bool ambiguous;   // two faces fit: not used
    uint8_t cells;    // cells that got weight
    float anchor_x_m;
    float anchor_y_m;
    float foot_x_m;   // where the echo's face is nearest the sensor
    float foot_y_m;
};

// One confirmed echo r of a sonar at (sx, sy) looking along axis, all in the map frame.
sonar_grow_result grow_from_echo(occupancy_grid& grid, float sx_m, float sy_m, float axis_rad, float range_m,
                                 const sonar_grow_params& p) noexcept;

}  // namespace perabot::perception
