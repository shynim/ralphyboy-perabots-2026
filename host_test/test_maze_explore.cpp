// Trial 2 step 5: the explorer (planning/explorer) on random mazes, at cell level.
// Visibility model: at a cell centre facing h the robot knows its left, right and front edges (L / R / F sonars);
// along an open corridor ahead the LiDAR sees each next cell's side edges with 70 % chance, up to 3 cells; a look
// (turn so a side sonar faces the edge) reveals it. Checks: it ends, never drives through an edge not known open,
// visits every reachable dead end, and the known shortest entry -> exit path is as short as the true one.
#include <cassert>
#include <chrono>
#include <cstdio>
#include <cstdlib>

#include "explorer.h"
#include "turns.h"

using namespace perabot;
using planning::edge_state;
using planning::explore_action;
using planning::heading4;
using planning::maze_model;
namespace g = config::geometry;

namespace {
constexpr uint8_t C = maze_model::k_cols;
constexpr uint8_t R = maze_model::k_rows;

uint32_t s_rng = 4242u;
bool s_wide = false;    // LiDAR along all 4 directions (360 deg), not only ahead
bool s_oracle = false;
double s_max_us = 0.0;  // the whole maze known from the start: the best possible run (a lower bound)
uint32_t rnd() {
    s_rng = s_rng * 1664525u + 1013904223u;
    return s_rng >> 8;
}

void random_maze(maze_model& m, int loops) {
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
    for (int k = 0; k < loops; ++k) {
        const uint8_t c = static_cast<uint8_t>(rnd() % (C - 1u)), r = static_cast<uint8_t>(rnd() % R);
        m.set_edge(c, r, heading4::east, edge_state::open);
    }
}

// Rulebook Figure 1 (the home maze).
void figure1(maze_model& m) {
    static constexpr int k_h[][2] = {{0, 8}, {2, 8}, {1, 7}, {2, 7}, {1, 6}, {0, 5}, {2, 5}, {1, 3}, {2, 3}, {3, 2}, {1, 2}};
    static constexpr int k_v[][2] = {{1, 7}, {2, 7}, {3, 6}, {1, 5}, {2, 4}, {3, 4}, {1, 3}, {3, 2}, {1, 1}, {2, 1}, {1, 0}, {3, 0}};
    m.reset();
    for (uint8_t r = 0u; r < R; ++r) {
        for (uint8_t c = 0u; c < C; ++c) {
            m.set_edge(c, r, heading4::east, edge_state::open);
            m.set_edge(c, r, heading4::north, edge_state::open);
        }
    }
    for (const auto& w : k_h) m.set_edge(static_cast<uint8_t>(w[0]), static_cast<uint8_t>(w[1]), heading4::south, edge_state::wall);
    for (const auto& w : k_v) m.set_edge(static_cast<uint8_t>(w[0]), static_cast<uint8_t>(w[1]), heading4::west, edge_state::wall);
}

void reveal(const maze_model& truth, maze_model& k, uint8_t c, uint8_t r, heading4 side) {
    k.set_edge(c, r, side, truth.edge(c, r, side));
}

// What the robot learns standing in (c, r) facing h.
void sense(const maze_model& truth, maze_model& k, uint8_t c, uint8_t r, heading4 h) {
    reveal(truth, k, c, r, h);
    reveal(truth, k, c, r, planning::turn_left(h));
    reveal(truth, k, c, r, planning::turn_right(h));
    for (uint8_t q = 0u; q < (s_wide ? 4u : 1u); ++q) {
        const heading4 a = static_cast<heading4>((static_cast<uint8_t>(h) + q) & 3u);
        uint8_t cc = c, rr = r;
        for (int i = 0; i < 3 && truth.edge(cc, rr, a) == edge_state::open; ++i) {
            uint8_t nc = 0u, nr = 0u;
            if (!maze_model::neighbour(cc, rr, a, nc, nr)) break;
            cc = nc;
            rr = nr;
            if (rnd() % 10u < 7u) reveal(truth, k, cc, rr, planning::turn_left(a));
            if (rnd() % 10u < 7u) reveal(truth, k, cc, rr, planning::turn_right(a));
            if (rnd() % 10u < 7u) reveal(truth, k, cc, rr, a);
        }
    }
}

struct result {
    int steps, moves, cells;
    bool len_ok, turns_ok;
};

result run(const maze_model& truth, bool verbose) {
    maze_model k;
    uint8_t c = g::maze_entry_col, r = g::maze_entry_row;
    heading4 h = heading4::east;
    k.set_visited(c, r);
    sense(truth, k, c, r, h);
    if (s_oracle) {
        for (uint8_t rr = 0u; rr < R; ++rr) {
            for (uint8_t cc = 0u; cc < C; ++cc) {
                for (uint8_t q = 0u; q < 4u; ++q) reveal(truth, k, cc, rr, static_cast<heading4>(q));
            }
        }
    }
    result res{};
    static planning::explore_work w;
    w.commit_key = planning::k_no_commit;
    for (;;) {
        ++res.steps;
        if (res.steps == 330) verbose = true;
        assert(res.steps < 400);
        const auto t0 = std::chrono::steady_clock::now();
        const planning::explore_step s = planning::explore_next(k, c, r, h, w);
        const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
        if (us > s_max_us) s_max_us = us;
        if (verbose) {
            std::printf("  at %u,%u h%u: action %u dir %u target %u,%u stops %u reads %u tour %u%s\n", c, r,
                        static_cast<unsigned>(h), static_cast<unsigned>(s.action), static_cast<unsigned>(s.dir),
                        s.target_c, s.target_r, s.stops, s.reads, s.tour_units, s.exact ? "" : " heur");
        }
        if (s.action == explore_action::done) {
            assert(s.complete);
            // The drive out, as the robot does it: the explorer's done steps to the exit cell, then one cell out.
            uint8_t guard = 0u;
            planning::explore_step d = s;
            while (!(c == g::maze_exit_col && r == g::maze_exit_row)) {
                assert(d.exit_route && ++guard < 40u);
                assert(k.edge(c, r, d.dir) == edge_state::open);
                uint8_t nc = 0u, nr = 0u;
                assert(maze_model::neighbour(c, r, d.dir, nc, nr));
                c = nc;
                r = nr;
                h = d.dir;
                ++res.moves;
                d = planning::explore_next(k, c, r, h, w);
                assert(d.action == explore_action::done);
            }
            ++res.moves;
            break;
        }
        if (s.action == explore_action::look) {
            h = s.dir;
            sense(truth, k, c, r, h);
            // The edge must now be known (a side sonar faces it).
            assert(k.edge(s.edge_c, s.edge_r, s.edge_side) != edge_state::unknown);
            continue;
        }
        assert(k.edge(c, r, s.dir) == edge_state::open);  // only known-open edges are driven
        uint8_t nc = 0u, nr = 0u;
        assert(maze_model::neighbour(c, r, s.dir, nc, nr));
        if (s.action == explore_action::read) {
            assert(nc == s.target_c && nr == s.target_r && k.dead_end(nc, nr));
            k.set_visited(nc, nr);
            sense(truth, k, nc, nr, s.dir);
            res.moves += 2;  // in and back out (reverse): the heading stays
            continue;
        }
        c = nc;
        r = nr;
        h = s.dir;
        ++res.moves;
        k.set_visited(c, r);
        sense(truth, k, c, r, h);
    }
    // Every reachable true dead end was visited.
    uint8_t d[maze_model::k_cells];
    truth.distances(g::maze_entry_col, g::maze_entry_row, false, d);
    for (uint8_t rr = 0u; rr < R; ++rr) {
        for (uint8_t cc = 0u; cc < C; ++cc) {
            if (k.visited(cc, rr)) ++res.cells;
            if (d[maze_model::index(cc, rr)] == maze_model::k_unreachable) continue;
            if (truth.dead_end(cc, rr)) {
                if (!k.visited(cc, rr)) std::printf("  dead end %u,%u not visited\n", cc, rr);
                assert(k.visited(cc, rr));
            }
        }
    }
    planning::maze_path pt{}, pk{};
    const bool ok_t = planning::shortest_path(truth, g::maze_entry_col, g::maze_entry_row, heading4::east,
                                              g::maze_exit_col, g::maze_exit_row, false, pt);
    const bool ok_k = planning::shortest_path(k, g::maze_entry_col, g::maze_entry_row, heading4::east,
                                              g::maze_exit_col, g::maze_exit_row, false, pk);
    assert(ok_t && ok_k);
    res.len_ok = pt.n == pk.n;
    const planning::turn_count tt = planning::count_turns(pt, heading4::east, false);
    const planning::turn_count tk = planning::count_turns(pk, heading4::east, false);
    res.turns_ok = tt.left == tk.left && tt.right == tk.right;
    return res;
}
}  // namespace

int main(int argc, char** argv) {
    const int n = (argc > 1) ? std::atoi(argv[1]) : 300;
    s_wide = argc > 2 && argv[2][0] == 'w';
    s_oracle = argc > 2 && argv[2][0] == 'o';
    {
        maze_model f;
        figure1(f);
        const result rf = run(f, argc > 3);
        std::printf("figure 1: %d steps, %d moves, %d cells visited, path %s, turns %s\n", rf.steps, rf.moves,
                    rf.cells, rf.len_ok ? "ok" : "WRONG", rf.turns_ok ? "ok" : "differ");
        assert(rf.len_ok);
    }
    int sum_cells = 0, sum_moves = 0, max_moves = 0, turn_diff = 0;
    for (int i = 0; i < n; ++i) {
        maze_model t;
        random_maze(t, i % 4);
        const uint32_t seed = s_rng;
        const char* tr = std::getenv("TRACE");
        const result rr = run(t, tr != nullptr && std::atoi(tr) == i);
        if (rr.moves > 75) std::printf("  maze %d: %d moves (seed %u)\n", i, rr.moves, seed);
        assert(rr.len_ok);
        sum_cells += rr.cells;
        sum_moves += rr.moves;
        if (rr.moves > max_moves) max_moves = rr.moves;
        if (!rr.turns_ok) ++turn_diff;  // equal-length paths with other turns (ties: user, 7 Dec, ignored for now)
    }
    std::printf("%d mazes: mean %.1f cells visited, mean %.1f moves (max %d), %d with tied paths' turns differing\n",
                n, static_cast<double>(sum_cells) / n, static_cast<double>(sum_moves) / n, max_moves, turn_diff);
    std::printf("slowest explore_next: %.0f us (host)\n", s_max_us);
    std::printf("test_maze_explore: ok\n");
    return 0;
}
