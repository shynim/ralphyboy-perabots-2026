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
    uint16_t refused;      // cube-sized groups left as they are: every cube box would cover seen-free cells
    uint16_t no_face;      // cube-sized groups left as they are: no straight face seen (require_face)
    uint16_t boxes;        // boxes written to cube_complete_opts::boxes
    bool overflow;         // more clusters than the label type holds: the rest were left as they are
};

// A cube box in cells, inclusive.
struct cube_box {
    int16_t c0;
    int16_t c1;
    int16_t r0;
    int16_t r1;
};

// 8a+: grow a group only when the LiDAR saw a straight face of it, so the back of the cube is known to lie a cube
// behind that face. A face is a row or column of >= face_cells touching cells, or (a cube standing at an angle) a
// thin straight diagonal: cell centres >= face_min_m apart end to end, <= 0.45 cell off their best line.
struct cube_complete_opts {
    bool require_face = true;
    uint8_t face_cells = 4u;      // 4 x 2.5 cm cells: a flat surface > 5 cm long
    float face_min_m = 0.06f;
    cube_box* boxes = nullptr;    // out: every accepted cube box (grown or already cube-sized), for keeping
    uint16_t max_boxes = 0u;
};

// Where the robot is: cells within radius_m of it count as free (it stands there, and the LiDAR is blind there).
struct cube_complete_view {
    float robot_x_m;
    float robot_y_m;
    float radius_m;
};

/**
 * @brief Grows every group of occupied cells to at least a cube's size, away from the side it was seen from.
 * Trial 1 obstacles are known cubes, but the map only holds the faces the LiDAR saw (black faces echo only near
 * face-on): a cube seen from the front is one cell deep, a cube seen only at a corner is one cell. The group is
 * grown to a cube-sized box placed over the fewest FREE cells (cells the LiDAR has seen through, where no cube can
 * stand), i.e. into the unseen side; ties take the box centred nearest the group. (7b, 6 Dec: growing a lone corner
 * cell evenly both ways put half a made-up cube on the robot's side, 3.7 cm from it, and stopped the run.)
 * A group whose best box still covers more than one cube side of free cells is NOT grown (refused): a lone false
 * return in open floor must not become a cube. Only cell_occupied (LiDAR) cells form groups; cell_unconfirmed
 * (ultrasonic only) cells are never grown. Groups longer than two cubes on either axis (walls, an L of walls) are
 * left as they are. Free cells the chosen box still covers are overwritten (the planner errs safe).
 * With opts->require_face, a group without a straight face (a lone cell, a blob) is left as seen (no_face).
 * Uses static work arrays: call from one task only (the planner).
 */
cube_complete_stats complete_cubes(const core::map_snapshot& src,
                                   core::map_snapshot& out,
                                   float cube_size_m = config::geometry::trial1_cube_size_m,
                                   const cube_complete_view* view = nullptr,
                                   const cube_complete_opts* opts = nullptr) noexcept;

}  // namespace perabot::perception
