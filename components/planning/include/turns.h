#pragma once

#include <cstdint>

#include "maze_model.h"

namespace perabot::planning {

// A path of cells, start first.
struct maze_path {
    uint8_t n;
    uint8_t c[maze_model::k_cells];
    uint8_t r[maze_model::k_cells];
};

// Shortest path in cells through open edges (and unknown ones if `unknown_open`), starting in (c0, r0) moving
// `heading0`. Among equal paths it keeps going straight where it can (no rule for ties yet: user, 7 Dec).
// False: no way.
bool shortest_path(const maze_model& m, uint8_t c0, uint8_t r0, heading4 heading0, uint8_t c1, uint8_t r1,
                   bool unknown_open, maze_path& out) noexcept;

// The direction from one cell to the next (they must be neighbours).
heading4 step_heading(uint8_t c0, uint8_t r0, uint8_t c1, uint8_t r1) noexcept;

struct turn_count {
    uint8_t left;
    uint8_t right;
    uint8_t u_turns;  // 180 deg in a cell: never on a shortest path (a sign of a bad path)
};

// Rulebook 3.2: a turn is a 90 deg change of direction within a cell. The robot enters the first cell moving
// `entry`. Turns in the last (exit) cell are never counted; turns in the first (entry) cell only if
// `count_entry_cell` (user, 7 Dec: not for now).
turn_count count_turns(const maze_path& p, heading4 entry, bool count_entry_cell) noexcept;

}  // namespace perabot::planning
