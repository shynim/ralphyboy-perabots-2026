#pragma once

#include "geometry.h"
#include "types.h"

namespace perabot::planning {

// Trial 1 start: the robot may stand anywhere in the 25 cm START square at any heading, often closer than its
// turn-in-place radius to a wall, so it must not spin there. This finds the cheapest way out: a straight move along
// its heading (forward +, backward -), a partial turn on the spot whose swept footprint stays off the walls, and a
// second straight move, after which the centre is `clear_m` from both start walls (x = 0, y = 0) and any turn is
// safe. The footprint box (geometry.h footprint_*) stays `margin_m` off both walls the whole way (or no closer
// than it starts, if it starts closer).
struct start_exit {
    bool ok;            // false: no such way within max_m per move (the robot cannot leave the corner safely)
    float first_m;      // signed, along the start heading; 0 = none
    float turn_rad;     // signed (CCW +) turn on the spot after the first move; 0 = none
    float second_m;     // signed, along the new heading
    float clear_m;      // centre clearance from the nearer start wall at the end
};

start_exit plan_start_exit(const core::pose& p,
                           float clear_m = config::geometry::max_safe_turn_in_place_radius_m + 0.01f,
                           float margin_m = 0.005f,
                           float max_m = 0.15f) noexcept;

// Smallest distance from the footprint box's corners to the start walls (negative = through a wall).
float start_footprint_clearance(float x_m, float y_m, float angle_rad) noexcept;

}  // namespace perabot::planning
