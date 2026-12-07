#include "turns.h"

namespace perabot::planning {

heading4 step_heading(uint8_t c0, uint8_t r0, uint8_t c1, uint8_t r1) noexcept {
    if (c1 > c0) return heading4::east;
    if (c1 < c0) return heading4::west;
    if (r1 > r0) return heading4::north;
    return heading4::south;
}

bool shortest_path(const maze_model& m, uint8_t c0, uint8_t r0, heading4 heading0, uint8_t c1, uint8_t r1,
                   bool unknown_open, maze_path& out) noexcept {
    out.n = 0u;
    if (!maze_model::in_maze(c0, r0) || !maze_model::in_maze(c1, r1)) return false;
    uint8_t dist[maze_model::k_cells];
    m.distances(c1, r1, unknown_open, dist);  // from the goal: walk downhill from the start
    if (dist[maze_model::index(c0, r0)] == maze_model::k_unreachable) return false;
    uint8_t c = c0;
    uint8_t r = r0;
    heading4 dir = heading0;
    for (;;) {
        out.c[out.n] = c;
        out.r[out.n] = r;
        ++out.n;
        const uint8_t d = dist[maze_model::index(c, r)];
        if (d == 0u) return true;
        // Candidates: straight on first, then the other three sides.
        bool moved = false;
        for (uint8_t k = 0u; k < 4u && !moved; ++k) {
            const heading4 side = (k == 0u) ? dir : static_cast<heading4>((static_cast<uint8_t>(dir) + k) & 3u);
            const edge_state e = m.edge(c, r, side);
            if (e == edge_state::wall || (e == edge_state::unknown && !unknown_open)) continue;
            uint8_t nc = 0u;
            uint8_t nr = 0u;
            if (!maze_model::neighbour(c, r, side, nc, nr)) continue;
            if (dist[maze_model::index(nc, nr)] != d - 1u) continue;
            c = nc;
            r = nr;
            dir = side;
            moved = true;
        }
        if (!moved || out.n >= maze_model::k_cells) return false;  // cannot happen with a consistent BFS
    }
}

turn_count count_turns(const maze_path& p, heading4 entry, bool count_entry_cell) noexcept {
    turn_count t{};
    heading4 in = entry;
    for (uint8_t i = 0u; i + 1u < p.n; ++i) {  // the last cell (exit) is never counted
        const heading4 out = step_heading(p.c[i], p.r[i], p.c[i + 1u], p.r[i + 1u]);
        if (i > 0u || count_entry_cell) {
            const uint8_t d = static_cast<uint8_t>((static_cast<uint8_t>(out) + 4u - static_cast<uint8_t>(in)) & 3u);
            if (d == 1u) ++t.left;
            if (d == 3u) ++t.right;
            if (d == 2u) ++t.u_turns;
        }
        in = out;
    }
    return t;
}

}  // namespace perabot::planning
