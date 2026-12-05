#pragma once

#include <cstddef>
#include <cstdint>

#include "geometry.h"
#include "types.h"

namespace perabot::perception {

struct cube_complete_stats {
    uint16_t clusters;     // groups of touching occupied cells
    uint16_t grown;        // clusters made bigger on at least one axis
    uint16_t cells_added;
    bool overflow;         // more clusters than the label type holds: the rest were left as they are
};

/**
 * @brief Grows every group of occupied cells to at least a cube's size, away from the side it was seen from.
 * Trial 1 obstacles are known cubes, but the map only holds the faces the LiDAR saw (black faces echo only near
 * face-on): a cube seen from the front is one cell deep. On each axis where a group is shorter than the cube, it is
 * extended toward the side with fewer free cells next to it (the unseen side); equal = both ways around its centre.
 * Groups longer than two cubes on either axis (walls, an L of walls) are left as they are. Added cells overwrite
 * free ones (the planner errs safe).
 * Uses static work arrays: call from one task only (the planner).
 */
cube_complete_stats complete_cubes(const core::map_snapshot& src,
                                   core::map_snapshot& out,
                                   float cube_size_m = config::geometry::trial1_cube_size_m) noexcept;

}  // namespace perabot::perception
