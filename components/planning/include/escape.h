#pragma once

#include <cstdint>

#include "geometry.h"
#include "types.h"

namespace perabot::planning {

// Getting unstuck (8a+): the robot must never just stop. When it is too close to something to turn on the spot
// (it pivots on a 10.5 cm radius, the gripper at the rear), or a plan starts there, this finds the cheapest
// straight move / partial turn / straight move (as start_exit, but against any obstacles: map cells and fresh sonar
// echoes as points) after which a full turn on the spot is clear, so the robot can look around and replan. The
// footprint (box geometry.h footprint_* cut by the turn circle) keeps `margin_m` from every point the whole way (or no less than it has now,
// if it is already closer). Backing up is limited to `max_back_m` (the caller's straight stretch of its own track:
// the rear has no sensor, the way it came is known free) and costs more than driving forward.
struct escape_params {
    float spin_clear_m = config::geometry::max_safe_turn_in_place_radius_m + 0.0175f;  // + half a cell + 5 mm
    float margin_m = 0.0175f;     // points are cell centres: half a cell + 5 mm
    float max_forward_m = 0.15f;
    float max_back_m = 0.0f;
    float back_cost = 1.5f;       // a metre backwards counts this much (blind)
    float turn_cost_m_per_rad = 0.05f;
};

struct escape_plan {
    bool ok;            // false: no such way (the caller backs up its track or wiggles, then asks again)
    bool spin_here;     // a full turn on the spot is already clear: no moves
    float first_m;      // signed along the current heading
    float turn_rad;     // signed (CCW +)
    float second_m;     // signed along the new heading
    float end_clear_m;  // centre to the nearest point at the end
};

// Obstacle points near (x, y): the centres of occupied cells (cell_occupied, cell_unconfirmed) within radius_m.
uint16_t gather_obstacle_points(const core::map_snapshot& map, float x_m, float y_m, float radius_m, float* ox_m,
                                float* oy_m, uint16_t max_points) noexcept;

// Footprint clearance from the points at pose (x, y, a): the footprint box cut by the turn-in-place circle (the CAD
// outline is inside both). Negative = a point inside.
float footprint_clearance_m(float x_m, float y_m, float angle_rad, const float* ox_m, const float* oy_m,
                            uint16_t n) noexcept;

escape_plan plan_escape(const core::pose& p, const float* ox_m, const float* oy_m, uint16_t n,
                        const escape_params& prm) noexcept;

}  // namespace perabot::planning
