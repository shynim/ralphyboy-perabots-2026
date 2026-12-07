// Trial 2 step 3: maze lock (wall_fit) + edge evidence (maze_evidence) on simulated mazes.
// The simulator: random perfect mazes with 12 mm thick walls, pitch 25 cm -4..+4 %, the grid a little off its
// nominal place, the robot on the entry marker with a heading error. LiDAR: 1 deg beams, blind < 15 cm, +-2 mm
// noise, and (as on the robot, 7 Dec) walls further than 0.75 m are missed: the beam returns from 2.6 m instead.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <utility>

#include "maze_evidence.h"
#include "maze_model.h"
#include "wall_fit.h"

using namespace perabot;
using planning::edge_state;
using planning::heading4;
using planning::maze_model;
namespace g = config::geometry;

namespace {
constexpr uint8_t C = maze_model::k_cols;
constexpr uint8_t R = maze_model::k_rows;
constexpr float k_t = g::maze_wall_thick_m;

uint32_t s_rng = 777u;
bool s_verbose = false;
int s_trace_maze = -1;
uint32_t rnd() {
    s_rng = s_rng * 1664525u + 1013904223u;
    return s_rng >> 8;
}
float noise_m() { return (static_cast<float>(rnd() % 1001u) / 1000.0f - 0.5f) * 0.004f; }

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
    // A few loops, as real mazes have them.
    for (int k = 0; k < 3; ++k) {
        const uint8_t c = static_cast<uint8_t>(rnd() % (C - 1u)), r = static_cast<uint8_t>(rnd() % R);
        m.set_edge(c, r, heading4::east, edge_state::open);
    }
}

struct rect {
    float x0, y0, x1, y1;
};
struct world {
    rect walls[128];
    int n = 0;
    perception::maze_grid grid;
};

void build_world(const maze_model& m, const perception::maze_grid& gr, world& w) {
    w.n = 0;
    w.grid = gr;
    const float p = gr.pitch_m;
    for (uint8_t r = 0u; r < R; ++r) {  // vertical lines
        for (uint8_t k = 0u; k <= C; ++k) {
            const bool wall = (k < C) ? m.edge(k, r, heading4::west) == edge_state::wall
                                      : m.edge(C - 1u, r, heading4::east) == edge_state::wall;
            if (!wall) continue;
            const float x = gr.x0_m + k * p;
            w.walls[w.n++] = {x - k_t / 2, gr.y0_m + r * p - k_t / 2, x + k_t / 2, gr.y0_m + (r + 1) * p + k_t / 2};
        }
    }
    for (uint8_t k = 0u; k <= R; ++k) {  // horizontal lines
        for (uint8_t c = 0u; c < C; ++c) {
            const bool wall = (k < R) ? m.edge(c, k, heading4::south) == edge_state::wall
                                      : m.edge(c, R - 1u, heading4::north) == edge_state::wall;
            if (!wall) continue;
            const float y = gr.y0_m + k * p;
            w.walls[w.n++] = {gr.x0_m + c * p - k_t / 2, y - k_t / 2, gr.x0_m + (c + 1) * p + k_t / 2, y + k_t / 2};
        }
    }
    assert(w.n <= 128);
}

// Distance along the ray to the first wall (slab test), or a big number.
float cast(const world& w, float ox, float oy, float a) {
    const float dx = std::cos(a), dy = std::sin(a);
    float best = 1e9f;
    for (int i = 0; i < w.n; ++i) {
        const rect& b = w.walls[i];
        float t0 = 0.0f, t1 = 1e9f;
        const float o[2] = {ox, oy}, d[2] = {dx, dy}, lo[2] = {b.x0, b.y0}, hi[2] = {b.x1, b.y1};
        bool miss = false;
        for (int k = 0; k < 2 && !miss; ++k) {
            if (std::fabs(d[k]) < 1e-9f) {
                if (o[k] < lo[k] || o[k] > hi[k]) miss = true;
                continue;
            }
            float ta = (lo[k] - o[k]) / d[k], tb = (hi[k] - o[k]) / d[k];
            if (ta > tb) std::swap(ta, tb);
            t0 = std::fmax(t0, ta);
            t1 = std::fmin(t1, tb);
            if (t0 > t1) miss = true;
        }
        if (!miss && t0 > 0.0f && t0 < best) best = t0;
    }
    return best;
}

// One LiDAR beam as the robot sees it: valid, range.
bool lidar(const world& w, float lx, float ly, float a, float& r) {
    const float d = cast(w, lx, ly, a);
    if (d < 0.15f) return false;            // blind
    if (d > 0.75f) {                        // over the wall (tilt): a far return instead
        r = 2.6f;
        return true;
    }
    r = d + noise_m();
    return true;
}

// The robot's true pose and the pose it believes (only the heading differs here).
struct robot {
    float x, y, th_true, th_believed;
};

// One scan: beams in order, as map-frame points from the believed pose (for the lock) and as beams (evidence).
size_t scan_points(const world& w, const robot& rb, float* px, float* py, size_t cap) {
    size_t n = 0u;
    const float lx = rb.x + std::cos(rb.th_true) * g::lidar_pose.x_m;
    const float ly = rb.y + std::sin(rb.th_true) * g::lidar_pose.x_m;
    for (int b = 0; b < 360 && n < cap; ++b) {
        const float ab = static_cast<float>(b) * 0.0174533f;
        float r = 0.0f;
        if (!lidar(w, lx, ly, rb.th_true + ab, r) || r > config::tuning::maze_lidar_max_m) continue;
        const float bx = rb.x + std::cos(rb.th_believed) * g::lidar_pose.x_m;
        const float by = rb.y + std::sin(rb.th_believed) * g::lidar_pose.x_m;
        px[n] = bx + r * std::cos(rb.th_believed + ab);
        py[n] = by + r * std::sin(rb.th_believed + ab);
        ++n;
    }
    return n;
}

void scan_evidence(const world& w, const robot& rb, perception::maze_evidence& ev) {
    const float lx = rb.x + std::cos(rb.th_true) * g::lidar_pose.x_m;
    const float ly = rb.y + std::sin(rb.th_true) * g::lidar_pose.x_m;
    for (int b = 0; b < 360; ++b) {
        const float a = rb.th_true + static_cast<float>(b) * 0.0174533f;
        float r = 0.0f;
        const bool valid = lidar(w, lx, ly, a, r);
        ev.add_beam(lx, ly, a, r, valid);
    }
    for (uint8_t id = 3u; id <= 4u; ++id) {  // L, R
        const auto& sp = g::sonar_poses[id];
        const float c = std::cos(rb.th_true), s = std::sin(rb.th_true);
        const float sx = rb.x + c * sp.x_m - s * sp.y_m;
        const float sy = rb.y + s * sp.x_m + c * sp.y_m;
        const float axis = rb.th_true + sp.yaw_rad;
        const float d = cast(w, sx, sy, axis);
        const bool echo = d <= 0.60f;
        ev.add_side_ping(sx, sy, axis, echo ? d + noise_m() : 0.0f, echo);
    }
}

struct tally;
bool compare_quiet(const maze_model& truth, const perception::maze_evidence& ev);
struct tally {
    int wrong = 0;
    int unknown = 0;
    int known = 0;
};

tally compare(const maze_model& truth, const perception::maze_evidence& ev) {
    tally t;
    for (uint8_t r = 0u; r < R; ++r) {
        for (uint8_t c = 0u; c < C; ++c) {
            for (uint8_t side = 0u; side < 2u; ++side) {  // east, north: each inner edge once
                uint8_t nc = 0u, nr = 0u;
                if (!maze_model::neighbour(c, r, static_cast<heading4>(side), nc, nr)) continue;
                const perception::edge_vote v = ev.state(c, r, side);
                const edge_state e = truth.edge(c, r, static_cast<heading4>(side));
                if (v == perception::edge_vote::unknown) {
                    ++t.unknown;
                    if (s_verbose) {
                        uint16_t wv = 0u, ov = 0u;
                        ev.votes(c, r, side, wv, ov);
                        std::printf("  unknown edge (%u,%u) side %u (truth %s): votes wall %u open %u\n", c, r, side,
                                    e == edge_state::wall ? "wall" : "open", wv, ov);
                    }
                } else {
                    ++t.known;
                    const bool says_wall = v == perception::edge_vote::wall;
                    if (says_wall != (e == edge_state::wall)) {
                        ++t.wrong;
                        uint16_t wv = 0u, ov = 0u;
                        ev.votes(c, r, side, wv, ov);
                        std::printf("  WRONG edge (%u,%u) side %u: says %s, votes wall %u open %u\n", c, r, side,
                                    says_wall ? "wall" : "open", wv, ov);
                    }
                }
            }
        }
    }
    return t;
}
bool compare_quiet(const maze_model& truth, const perception::maze_evidence& ev) {
    const bool v = s_verbose;
    s_verbose = false;
    const tally t = compare(truth, ev);
    s_verbose = v;
    return t.unknown > 0 || t.wrong > 0;
}
}  // namespace

int main(int argc, char** argv) {
    if (argc > 1) s_trace_maze = std::atoi(argv[1]);
    // The configured pitch is the rulebook's 25 cm; real mazes: the venue +-1 %, a home-built one up to +-4 %.
    const float pitches[5] = {g::maze_cell_pitch_m * 0.96f, g::maze_cell_pitch_m * 0.99f, g::maze_cell_pitch_m,
                              g::maze_cell_pitch_m * 1.01f, g::maze_cell_pitch_m * 1.04f};
    const float headings_deg[3] = {2.0f, -3.5f, 0.0f};
    int total_wrong = 0;
    int total_unknown = 0;
    int lock_fail = 0;
    float worst_rot = 0.0f, worst_pitch = 0.0f, worst_x0 = 0.0f, worst_top = 0.0f, worst_line = 0.0f;
    int runs = 0;
    static float px[4096], py[4096];

    for (int k = 0; k < 100; ++k) {
        maze_model truth;
        random_maze(truth);
        perception::maze_grid gt{};
        gt.pitch_m = pitches[k % 5];
        const float top = g::maze_origin_y_m + R * g::maze_cell_pitch_m + ((k % 5) - 2) * 0.006f;
        gt.x0_m = g::maze_origin_x_m + ((k % 7) - 3) * 0.005f;
        gt.y0_m = top - R * gt.pitch_m;
        world w;
        build_world(truth, gt, w);

        // The start: centre 5.5 cm before the west boundary, middle of the entry row, believing heading 0.
        robot rb{gt.x0_m - 0.055f, top - 0.5f * gt.pitch_m, headings_deg[k % 3] * 0.0174533f, 0.0f};
        size_t n = 0u;
        for (int s = 0; s < 3; ++s) n += scan_points(w, rb, px + n, py + n, 4096u - n);
        static perception::maze_lock_work work;
        const perception::maze_lock_result lk =
            fit_maze_grid(px, py, n, rb.x, rb.y, perception::maze_lock_params{}, work);
        ++runs;
        if (!lk.ok) {
            ++lock_fail;
            std::printf("lock failed: maze %d (n %zu, x-wall %u, y-wall %u, res %.2f %.2f)\n", k, n, lk.n_xwall,
                        lk.n_ywall, lk.resultant_x, lk.resultant_y);
            continue;
        }
        const float e_rot = std::fabs(lk.rot_rad - rb.th_true) / 0.0174533f;
        const float e_pitch = std::fabs(lk.grid.pitch_m - gt.pitch_m);
        const float e_x0 = std::fabs(lk.grid.x0_m - gt.x0_m);
        const float e_top = std::fabs(lk.grid.y0_m + R * lk.grid.pitch_m - top);
        worst_rot = std::fmax(worst_rot, e_rot);
        worst_pitch = std::fmax(worst_pitch, e_pitch);
        worst_x0 = std::fmax(worst_x0, e_x0);
        worst_top = std::fmax(worst_top, e_top);

        // Evidence on the lock's grid while visiting every cell (true pose = the corrected one), facing each way.
        perception::maze_evidence ev;
        ev.reset(lk.grid);
        robot start = rb;
        start.th_believed = start.th_true;
        scan_evidence(w, start, ev);
        const tally first = compare(truth, ev);
        total_wrong += first.wrong;
        // Cells in the order the robot reaches them from the entry (BFS through the real maze).
        uint8_t dist[maze_model::k_cells];
        truth.distances(g::maze_entry_col, g::maze_entry_row, false, dist);
        for (uint8_t d = 0u; d < maze_model::k_cells; ++d) {
            for (uint8_t i = 0u; i < maze_model::k_cells; ++i) {
                if (dist[i] != d) continue;
                const uint8_t c = i % C, r = i / C;
                for (int h = 0; h < 4; ++h) {
                    const float th = static_cast<float>(h) * 1.5707963f + ((k + c + r) % 3 - 1) * 0.03f;
                    robot at{gt.x0_m + (c + 0.5f) * gt.pitch_m, gt.y0_m + (r + 0.5f) * gt.pitch_m, th, th};
                    scan_evidence(w, at, ev);
                }
                if (s_trace_maze == k) {
                    std::printf("  after cell (%u,%u): y line err", c, r);
                    for (uint8_t j = 0u; j <= R; ++j) {
                        std::printf(" %+.0f/%u", (ev.line_y(j) - (gt.y0_m + j * gt.pitch_m)) * 1000.0f, ev.line_hits_y(j));
                    }
                    std::printf("\n");
                }
            }
        }
        float line_err = 0.0f;
        for (uint8_t j = 0u; j <= C; ++j) line_err = std::fmax(line_err, std::fabs(ev.line_x(j) - (gt.x0_m + j * gt.pitch_m)));
        for (uint8_t j = 0u; j <= R; ++j) line_err = std::fmax(line_err, std::fabs(ev.line_y(j) - (gt.y0_m + j * gt.pitch_m)));
        worst_line = std::fmax(worst_line, line_err);
        if (compare_quiet(truth, ev)) {
            std::printf("  line errors mm: x");
            for (uint8_t j = 0u; j <= C; ++j) std::printf(" %+.1f", (ev.line_x(j) - (gt.x0_m + j * gt.pitch_m)) * 1000.0f);
            std::printf("  y");
            for (uint8_t j = 0u; j <= R; ++j) std::printf(" %+.1f", (ev.line_y(j) - (gt.y0_m + j * gt.pitch_m)) * 1000.0f);
            std::printf("\n  line hits: x");
            for (uint8_t j = 0u; j <= C; ++j) std::printf(" %u", ev.line_hits_x(j));
            std::printf("  y");
            for (uint8_t j = 0u; j <= R; ++j) std::printf(" %u", ev.line_hits_y(j));
            std::printf("  (pitch %.4f, maze %d)\n", gt.pitch_m, k);
        }
        s_verbose = true;
        const tally all = compare(truth, ev);
        s_verbose = false;
        total_wrong += all.wrong;
        if (k < 6 || all.wrong > 0 || all.unknown > 0) {
            std::printf("maze %d pitch %.4f: lock rot err %.2f deg, pitch err %.1f mm, x0 err %.1f mm, top err %.1f mm;"
                        " from the start %d known (%d wrong), after all cells %d known %d unknown (%d wrong)\n",
                        k, gt.pitch_m, e_rot, e_pitch * 1000.0f, e_x0 * 1000.0f, e_top * 1000.0f, first.known,
                        first.wrong, all.known, all.unknown, all.wrong);
        }
        // Only trusted walls (7 Dec): a mixed edge stays unknown (the explorer goes closer). A 4 % maze leaves at
        // most a couple (votes cast before the grid was refitted); none may be wrong.
        total_unknown += all.unknown;
        assert(all.unknown <= 2);
    }
    std::printf("unknown edges after all cells: %d over %d mazes\n", total_unknown, runs);
    std::printf("%d runs: lock failed %d, worst rot %.2f deg, pitch %.1f mm, x0 %.1f mm, top %.1f mm, measured lines"
                " %.1f mm, wrong edges %d\n", runs, lock_fail, worst_rot, worst_pitch * 1000.0f, worst_x0 * 1000.0f,
                worst_top * 1000.0f, worst_line * 1000.0f, total_wrong);
    assert(lock_fail == 0);
    // The lock keeps the configured pitch, so on a 4 % off maze its start grid is off by up to ~2 cm and its heading
    // by < 1 deg (11 mm at 0.8 m, inside the 3 cm hit window); the lines are then measured (worst_line).
    assert(worst_rot < 1.0f);
    assert(worst_pitch < 0.011f);
    assert(worst_x0 < 0.025f && worst_top < 0.025f);
    assert(worst_line < 0.006f);
    assert(total_wrong == 0);
    std::printf("test_maze_perception: all passed\n");
    return 0;
}
