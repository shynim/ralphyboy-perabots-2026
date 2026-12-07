#pragma once

#include <cstdint>

#include "geometry.h"
#include "types.h"

namespace perabot::planning {

// Trial 2 maze as cells and the edges between them (no metres here: perception maps walls to edges).
// Cell (c, r): c 0..cols-1 along +x, r 0..rows-1 along +y (geometry.h maze_*). The outer boundary is wall, except the
// entry (west side of the entry cell) and the exit (east side of the exit cell), which are open.
enum class edge_state : uint8_t { unknown = 0, open, wall };

// Grid headings, counter-clockwise from +x: a left turn is +1, a right turn -1 (mod 4).
enum class heading4 : uint8_t { east = 0, north = 1, west = 2, south = 3 };

inline heading4 turn_left(heading4 h) noexcept { return static_cast<heading4>((static_cast<uint8_t>(h) + 1u) & 3u); }
inline heading4 turn_right(heading4 h) noexcept { return static_cast<heading4>((static_cast<uint8_t>(h) + 3u) & 3u); }
inline heading4 reverse(heading4 h) noexcept { return static_cast<heading4>((static_cast<uint8_t>(h) + 2u) & 3u); }

class maze_model {
public:
    static constexpr uint8_t k_cols = config::geometry::maze_cols;
    static constexpr uint8_t k_rows = config::geometry::maze_rows;
    static constexpr uint8_t k_cells = k_cols * k_rows;
    static constexpr uint8_t k_unreachable = 0xFFu;

    maze_model() noexcept { reset(); }

    // All inner edges unknown, the boundary walled except the entry and exit openings, nothing visited.
    void reset() noexcept;

    static bool in_maze(int c, int r) noexcept { return c >= 0 && r >= 0 && c < k_cols && r < k_rows; }
    static uint8_t index(uint8_t c, uint8_t r) noexcept { return static_cast<uint8_t>(r * k_cols + c); }
    // The neighbour across `side` (false: outside the maze).
    static bool neighbour(uint8_t c, uint8_t r, heading4 side, uint8_t& nc, uint8_t& nr) noexcept;

    edge_state edge(uint8_t c, uint8_t r, heading4 side) const noexcept;
    // Sets the edge shared by the two cells. The boundary (and the entry / exit openings) never changes.
    void set_edge(uint8_t c, uint8_t r, heading4 side, edge_state s) noexcept;

    uint8_t count(uint8_t c, uint8_t r, edge_state s) const noexcept;
    bool known(uint8_t c, uint8_t r) const noexcept { return count(c, r, edge_state::unknown) == 0u; }
    // Exactly one way in: three walls and one opening (the entry and exit cells never are, their openings count).
    bool dead_end(uint8_t c, uint8_t r) const noexcept;

    bool visited(uint8_t c, uint8_t r) const noexcept { return visited_[index(c, r)]; }
    void set_visited(uint8_t c, uint8_t r) noexcept { visited_[index(c, r)] = true; }
    core::colour_class tile(uint8_t c, uint8_t r) const noexcept { return tile_[index(c, r)]; }
    void set_tile(uint8_t c, uint8_t r, core::colour_class col) noexcept { tile_[index(c, r)] = col; }

    // BFS steps from (c, r) to every cell through open edges (and unknown ones too if `unknown_open`);
    // k_unreachable where there is no way.
    void distances(uint8_t c, uint8_t r, bool unknown_open, uint8_t out[k_cells]) const noexcept;

private:
    // Vertical edges: v_[r][c] is the west side of cell (c, r), c = cols is the east boundary.
    // Horizontal edges: h_[r][c] is the south side of cell (c, r), r = rows is the north boundary.
    edge_state v_[k_rows][k_cols + 1u]{};
    edge_state h_[k_rows + 1u][k_cols]{};
    bool visited_[k_cells]{};
    core::colour_class tile_[k_cells]{};
};

}  // namespace perabot::planning
