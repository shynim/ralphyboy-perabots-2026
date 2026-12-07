#pragma once

#include <cstdint>

#include "maze_model.h"

namespace perabot::planning {

// Trial 2 explorer: what to do next at a cell centre, from what is known (maze_model: edges open / wall / unknown,
// visited cells). The robot drives only through edges known open. It needs to know:
//  - every dead end (tiles lie in some of them) and to visit each one (the colour read): a reachable cell that could
//    still be a dead end (at most one known opening, not decided) has its unknown edges looked at;
//  - the shortest entry -> exit path: while the shortest path with unknown edges taken open is shorter than with them
//    taken closed, the unknown edges on such an optimistic shortest path are looked at.
// Everything else stays unknown (fewer cells explored scores better). Among the cells to go to it takes the nearest
// (cells driven + k_turn_cost per turn on the way); a known dead end not yet visited is entered from its neighbour.
// When the robot already stands next to an unknown edge it is told to look (turn so a side sonar faces the edge and
// wait); the caller then decides the edge (still unknown after its wait: take it as a wall, set_edge).
enum class explore_action : uint8_t {
    move,  // one cell towards the target, in `dir`
    look,  // stand here facing `dir` (a side sonar on the edge) until edge (edge_c, edge_r, edge_side) is known
    read,  // enter the dead end in `dir`, read the tile, back out (the robot is at its opening)
    done,  // nothing left that matters (complete = every question answered; false = the rest is out of reach)
};

struct explore_step {
    explore_action action;
    heading4 dir;
    uint8_t target_c;
    uint8_t target_r;
    uint8_t edge_c;
    uint8_t edge_r;
    heading4 edge_side;
    bool complete;
};

inline constexpr float k_turn_cost = 0.5f;  // a 90 deg turn costs about half a cell of driving

// Could cell (c, r) still be a dead end? At most one known opening, not decided (3 walls + 1 opening is decided), not
// the entry or exit cell (their doors are openings).
bool maybe_dead_end(const maze_model& m, uint8_t c, uint8_t r) noexcept;

explore_step explore_next(const maze_model& m, uint8_t c, uint8_t r, heading4 h) noexcept;

// The first step of the shortest known-open route from (c, r) to (tc, tr), straight preferred (false: no route).
bool route_step(const maze_model& m, uint8_t c, uint8_t r, heading4 h, uint8_t tc, uint8_t tr, heading4& dir) noexcept;

}  // namespace perabot::planning
