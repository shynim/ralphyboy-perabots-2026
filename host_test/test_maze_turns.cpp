// Trial 2 step 3: maze_model + shortest path + turn counting, on hand-counted mazes and random perfect mazes.
#include <cassert>
#include <cstdio>

#include "maze_model.h"
#include "turns.h"

using namespace perabot::planning;
namespace g = perabot::config::geometry;

namespace {
constexpr uint8_t C = maze_model::k_cols;
constexpr uint8_t R = maze_model::k_rows;

void all_open(maze_model& m) {
    m.reset();
    for (uint8_t r = 0u; r < R; ++r) {
        for (uint8_t c = 0u; c < C; ++c) {
            m.set_edge(c, r, heading4::east, edge_state::open);
            m.set_edge(c, r, heading4::north, edge_state::open);
        }
    }
}

// Every row is a corridor; the rows connect at alternate ends (8/7 at c 3, 7/6 at c 0, ...).
void serpentine(maze_model& m) {
    all_open(m);
    for (uint8_t r = R - 1u; r >= 1u; --r) {
        const uint8_t gap = ((R - 1u - r) % 2u == 0u) ? C - 1u : 0u;
        for (uint8_t c = 0u; c < C; ++c) {
            m.set_edge(c, r, heading4::south, c == gap ? edge_state::open : edge_state::wall);
        }
    }
}

void check_path(const maze_model& m, const maze_path& p) {
    for (uint8_t i = 0u; i + 1u < p.n; ++i) {
        const heading4 h = step_heading(p.c[i], p.r[i], p.c[i + 1u], p.r[i + 1u]);
        uint8_t nc = 0u, nr = 0u;
        assert(maze_model::neighbour(p.c[i], p.r[i], h, nc, nr));
        assert(nc == p.c[i + 1u] && nr == p.r[i + 1u]);
        assert(m.edge(p.c[i], p.r[i], h) == edge_state::open);
    }
}

uint32_t s_rng = 12345u;
uint32_t rnd() {
    s_rng = s_rng * 1664525u + 1013904223u;
    return s_rng >> 8;
}

// A random perfect maze (depth-first carving), every inner edge known.
void random_maze(maze_model& m) {
    m.reset();
    for (uint8_t r = 0u; r < R; ++r) {
        for (uint8_t c = 0u; c < C; ++c) {
            m.set_edge(c, r, heading4::east, edge_state::wall);
            m.set_edge(c, r, heading4::north, edge_state::wall);
        }
    }
    bool seen[maze_model::k_cells]{};
    uint8_t stack[maze_model::k_cells];
    uint8_t sp = 0u;
    stack[sp++] = maze_model::index(g::maze_entry_col, g::maze_entry_row);
    seen[stack[0]] = true;
    while (sp > 0u) {
        const uint8_t i = stack[sp - 1u];
        const uint8_t c = i % C, r = i / C;
        heading4 opts[4];
        uint8_t n = 0u;
        for (uint8_t k = 0u; k < 4u; ++k) {
            uint8_t nc = 0u, nr = 0u;
            if (maze_model::neighbour(c, r, static_cast<heading4>(k), nc, nr) && !seen[maze_model::index(nc, nr)]) {
                opts[n++] = static_cast<heading4>(k);
            }
        }
        if (n == 0u) {
            --sp;
            continue;
        }
        const heading4 h = opts[rnd() % n];
        uint8_t nc = 0u, nr = 0u;
        (void)maze_model::neighbour(c, r, h, nc, nr);
        m.set_edge(c, r, h, edge_state::open);
        seen[maze_model::index(nc, nr)] = true;
        stack[sp++] = maze_model::index(nc, nr);
    }
}
}  // namespace

int main() {
    const uint8_t ec = g::maze_entry_col, er = g::maze_entry_row, xc = g::maze_exit_col, xr = g::maze_exit_row;
    maze_model m;

    // Boundary: walled except the entry (west of the entry cell) and the exit (east of the exit cell).
    assert(m.edge(ec, er, heading4::west) == edge_state::open);
    assert(m.edge(xc, xr, heading4::east) == edge_state::open);
    assert(m.edge(0, 0, heading4::west) == edge_state::wall && m.edge(0, 0, heading4::south) == edge_state::wall);
    assert(m.edge(1, 4, heading4::east) == edge_state::unknown);
    m.set_edge(0, 0, heading4::west, edge_state::open);  // the boundary never changes
    assert(m.edge(0, 0, heading4::west) == edge_state::wall);
    m.set_edge(1, 4, heading4::east, edge_state::wall);  // shared edge, seen from both cells
    assert(m.edge(2, 4, heading4::west) == edge_state::wall);

    // Unknown edges: no path while they count as walls, one when they count as open.
    maze_path p{};
    m.reset();
    assert(!shortest_path(m, ec, er, heading4::east, xc, xr, false, p));
    assert(shortest_path(m, ec, er, heading4::east, xc, xr, true, p));
    assert(p.n == (C - 1u) + (R - 1u) + 1u);

    // 1. All open: east along the top row, right turn in (3, 8), south to the exit. The turn into the exit door in
    // the exit cell is not counted.
    all_open(m);
    assert(shortest_path(m, ec, er, heading4::east, xc, xr, false, p));
    check_path(m, p);
    assert(p.n == 12u);
    turn_count t = count_turns(p, heading4::east, false);
    assert(t.left == 0u && t.right == 1u && t.u_turns == 0u);

    // 2. Serpentine: every cell, hand-counted 8 right and 8 left.
    serpentine(m);
    assert(shortest_path(m, ec, er, heading4::east, xc, xr, false, p));
    check_path(m, p);
    assert(p.n == maze_model::k_cells);
    t = count_turns(p, heading4::east, false);
    std::printf("serpentine: %u cells, %u left, %u right\n", p.n, t.left, t.right);
    assert(t.left == 8u && t.right == 8u);
    for (uint8_t r = 0u; r < R; ++r) {
        for (uint8_t c = 0u; c < C; ++c) assert(!m.dead_end(c, r));
    }

    // 3. A turn in the entry cell counts only on request: wall east of the entry cell, so it turns south there.
    all_open(m);
    m.set_edge(ec, er, heading4::east, edge_state::wall);
    assert(shortest_path(m, ec, er, heading4::east, xc, xr, false, p));
    t = count_turns(p, heading4::east, false);
    const turn_count t_entry = count_turns(p, heading4::east, true);
    assert(t_entry.right == t.right + 1u && t_entry.left == t.left);

    // 4. Dead end: a pocket open to the north only.
    all_open(m);
    m.set_edge(1, 4, heading4::east, edge_state::wall);
    m.set_edge(1, 4, heading4::west, edge_state::wall);
    m.set_edge(1, 4, heading4::south, edge_state::wall);
    assert(m.dead_end(1, 4));
    assert(!m.dead_end(2, 4));
    m.set_edge(1, 4, heading4::north, edge_state::unknown);  // not sure yet: not a dead end
    assert(!m.dead_end(1, 4));

    // 5. Random perfect mazes: the path is the BFS distance, walks open edges, never U-turns; dead ends exist.
    for (int k = 0; k < 500; ++k) {
        random_maze(m);
        assert(shortest_path(m, ec, er, heading4::east, xc, xr, false, p));
        check_path(m, p);
        uint8_t dist[maze_model::k_cells];
        m.distances(ec, er, false, dist);
        assert(dist[maze_model::index(xc, xr)] == p.n - 1u);
        t = count_turns(p, heading4::east, false);
        assert(t.u_turns == 0u);
        assert(t.left + t.right <= p.n);
        uint8_t dead = 0u;
        for (uint8_t r = 0u; r < R; ++r) {
            for (uint8_t c = 0u; c < C; ++c) dead = static_cast<uint8_t>(dead + (m.dead_end(c, r) ? 1u : 0u));
        }
        assert(dead >= 1u);
    }

    std::printf("test_maze_turns: all passed\n");
    return 0;
}
