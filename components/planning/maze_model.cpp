#include "maze_model.h"

namespace perabot::planning {

namespace g = config::geometry;

void maze_model::reset() noexcept {
    for (uint8_t r = 0u; r < k_rows; ++r) {
        for (uint8_t c = 0u; c <= k_cols; ++c) {
            v_[r][c] = (c == 0u || c == k_cols) ? edge_state::wall : edge_state::unknown;
        }
    }
    for (uint8_t r = 0u; r <= k_rows; ++r) {
        for (uint8_t c = 0u; c < k_cols; ++c) {
            h_[r][c] = (r == 0u || r == k_rows) ? edge_state::wall : edge_state::unknown;
        }
    }
    v_[g::maze_entry_row][g::maze_entry_col] = edge_state::open;     // enter moving +x
    v_[g::maze_exit_row][g::maze_exit_col + 1u] = edge_state::open;  // leave moving +x
    for (uint8_t i = 0u; i < k_cells; ++i) {
        visited_[i] = false;
        tile_[i] = core::colour_class::colour_unknown;
    }
}

bool maze_model::neighbour(uint8_t c, uint8_t r, heading4 side, uint8_t& nc, uint8_t& nr) noexcept {
    int x = c;
    int y = r;
    switch (side) {
        case heading4::east: ++x; break;
        case heading4::north: ++y; break;
        case heading4::west: --x; break;
        case heading4::south: --y; break;
    }
    if (!in_maze(x, y)) return false;
    nc = static_cast<uint8_t>(x);
    nr = static_cast<uint8_t>(y);
    return true;
}

edge_state maze_model::edge(uint8_t c, uint8_t r, heading4 side) const noexcept {
    if (!in_maze(c, r)) return edge_state::wall;
    switch (side) {
        case heading4::east: return v_[r][c + 1u];
        case heading4::north: return h_[r + 1u][c];
        case heading4::west: return v_[r][c];
        case heading4::south: return h_[r][c];
    }
    return edge_state::wall;
}

void maze_model::set_edge(uint8_t c, uint8_t r, heading4 side, edge_state s) noexcept {
    uint8_t nc = 0u;
    uint8_t nr = 0u;
    if (!in_maze(c, r) || !neighbour(c, r, side, nc, nr)) return;  // the boundary is fixed
    switch (side) {
        case heading4::east: v_[r][c + 1u] = s; break;
        case heading4::north: h_[r + 1u][c] = s; break;
        case heading4::west: v_[r][c] = s; break;
        case heading4::south: h_[r][c] = s; break;
    }
}

uint8_t maze_model::count(uint8_t c, uint8_t r, edge_state s) const noexcept {
    uint8_t n = 0u;
    for (uint8_t k = 0u; k < 4u; ++k) {
        if (edge(c, r, static_cast<heading4>(k)) == s) ++n;
    }
    return n;
}

bool maze_model::dead_end(uint8_t c, uint8_t r) const noexcept {
    return count(c, r, edge_state::wall) == 3u && count(c, r, edge_state::open) == 1u;
}

void maze_model::distances(uint8_t c, uint8_t r, bool unknown_open, uint8_t out[k_cells]) const noexcept {
    for (uint8_t i = 0u; i < k_cells; ++i) out[i] = k_unreachable;
    if (!in_maze(c, r)) return;
    uint8_t queue[k_cells];
    uint8_t head = 0u;
    uint8_t tail = 0u;
    out[index(c, r)] = 0u;
    queue[tail++] = index(c, r);
    while (head < tail) {
        const uint8_t i = queue[head++];
        const uint8_t ic = static_cast<uint8_t>(i % k_cols);
        const uint8_t ir = static_cast<uint8_t>(i / k_cols);
        for (uint8_t k = 0u; k < 4u; ++k) {
            const heading4 side = static_cast<heading4>(k);
            const edge_state e = edge(ic, ir, side);
            if (e == edge_state::wall || (e == edge_state::unknown && !unknown_open)) continue;
            uint8_t nc = 0u;
            uint8_t nr = 0u;
            if (!neighbour(ic, ir, side, nc, nr)) continue;  // the entry / exit openings lead out
            const uint8_t j = index(nc, nr);
            if (out[j] != k_unreachable) continue;
            out[j] = static_cast<uint8_t>(out[i] + 1u);
            queue[tail++] = j;
        }
    }
}

}  // namespace perabot::planning
