// Step 7a planner pipeline on the host: complete_cubes -> inflate_occupancy -> plan_astar_bounded -> smooth_path.
// Synthetic checks for cube completion and smoothing, then the two real 6b-4 maps (5 Dec, black cubes at the fixed
// layout) replayed with the occupied latch: every path point must keep the tyres clear of the TRUE cubes and every
// stop-and-turn corner must keep the turn-in-place radius clear.
#include <cassert>
#include <cmath>
#include <cstdio>

#include "astar.h"
#include "cube_complete.h"
#include "geometry.h"
#include "occupancy.h"
#include "tuning.h"
#include "units.h"

using namespace perabot;
using perception::cell_state;

namespace {

constexpr int k_cols = 60;
constexpr int k_rows = 48;
constexpr uint8_t k_unk = static_cast<uint8_t>(cell_state::cell_unknown);
constexpr uint8_t k_free = static_cast<uint8_t>(cell_state::cell_free);
constexpr uint8_t k_occ = static_cast<uint8_t>(cell_state::cell_occupied);

// The fixed Trial 1 cube layout used in 6b-3 / 6b-4 (centres, m).
constexpr float k_cubes[5][2] = {{0.40f, 0.00f}, {0.65f, 0.35f}, {0.70f, -0.30f}, {1.00f, 0.10f}, {0.30f, -0.35f}};
constexpr float k_goal_x = 0.95f;
constexpr float k_goal_y = -0.15f;

// telem_logs/20261205_233312 replayed with the occupied latch
const char* const k_map_a[k_rows] = {
    "000001111111111111111111000000000000000000000000000000000000",
    "001111111111111111111111100000000000000000000000000000000000",
    "111111111111111111111111100000000000000000000000000000000000",
    "111111111111111111111111100000000000000000000000000000000000",
    "111111111111111111111111100000111000000000000000000000000000",
    "111111111111111111111111000001111100000000000000000000000000",
    "111111111111111111111111000011111110000001111000000000000000",
    "111111111111111111111110001111111111111011111111111000000000",
    "111111111111111111111110001111111111111001111111111110000000",
    "111111111111111111111110001111111111111001111111111111100000",
    "111111111111111111111110001111111111110001111111111111111000",
    "111111111111111111111100001111111111110001111111111111111100",
    "111111111111111111111122222111111111110001111111111111111111",
    "111111111111111111111111111111111111112201111111111111111111",
    "111111111111111111111111111111111111122222111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111121111111111111111111111111111111111",
    "111111111111111111111111121111111111111111111111111111111000",
    "111111111111111111111111121111111111111111111111111111100000",
    "111111111111111111111111121102211111111111111111111100000000",
    "111111111111111111111111121111211111111111111111112000000000",
    "111111111111111111111111111111111111111111111111122000000000",
    "111111111111111111111111111111111111111111111111100000000000",
    "111111111111111111111111111111111111111111111111120000000000",
    "111111111111111111111111111111111111111111111111121000000011",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111211111111111111111111",
    "111111111111111111111111111111111112000211111111111111111111",
    "111111111111111111111111111111111111000011111111111111111111",
    "111111111111111111111111111111111110000011111111111111111111",
    "111111111111111111111111111111111111000111111111111111111111",
    "111111111111111111111111111111111111100111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "001111111111111111111111111111111111111111111111111111111111",
    "000001122222221111111111111111111111111111111111111111111111",
};

// telem_logs/20261205_232043 replayed with the occupied latch
const char* const k_map_b[k_rows] = {
    "000001111111111111111111000000000000000000000000000000000000",
    "001111111111111111111111100000000000000000000000000000000000",
    "111111111111111111111111100000000000000000000000000000000000",
    "111111111111111111111111100000000000000000000000000000000000",
    "111111111111111111111111100000111000000000000000000000000000",
    "111111111111111111111111000011111100000000000000000000000000",
    "111111111111111111111111000111111110000001111000000000000000",
    "111111111111111111111110001111111111110011111111111000000000",
    "111111111111111111111110001111111111110011111111111110000000",
    "111111111111111111111100001111111111110011111111111111100000",
    "111111111111111111111100001111111111110011111111111111111000",
    "111111111111111111111102001111111111110001111111111111111100",
    "111111111111111111111222222111111111110001111111111111111111",
    "111111111111111111111111111111111111112222111111111111111111",
    "111111111111111111111111111111111111122222111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111120111111111111111111111111111111100",
    "111111111111111111111111120001111111111111111111111111110000",
    "111111111111111111111111120000111111111111111111111111000000",
    "111111111111111111111111121112211111111111111111111000000000",
    "111111111111111111111111121111111111111111111111122000000000",
    "111111111111111111111111111111111111111111111111100000000000",
    "111111111111111111111111111111111111111111111111120000000000",
    "111111111111111111111111111111111111111111111111120000000000",
    "111111111111111111111111111111111111111111111111121111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111101011111111111111111111",
    "111111111111111111111111111111111112000011111111111111111111",
    "111111111111111111111111111111111111000011111111111111111111",
    "111111111111111111111111111111111111000011111111111111111111",
    "111111111111111111111111111111111111000111111111111111111111",
    "111111111111111111111111111111111111100111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "001111111111111111111111111111111111111111111111111111111111",
    "000001122222220111111111111111111111111111111111111111111111",
};

// telem_logs/20261206_001026: the first 7b run, map at the stop (cube 3 seen only at its corner nearest the robot)
const char* const k_map_c[k_rows] = {
    "000011111111111111111111111111111111111111111100000000000000",
    "011111111111111111111111111111111111111111111100000000000000",
    "111111111111111111111111111111111111111111111100000000111000",
    "111111111111111111111111111111111111111111111000000001111000",
    "111111111111111111111111111111111111111111111000000011111100",
    "111111111111111111111111111111111111111111110000000111111110",
    "111111111111111111111111111111111111111111100000001111111110",
    "111111111111111111111110011111111111111111000000011111111111",
    "111111111111111111111110001111111111111100000000111111111111",
    "111111111111111111111100001111111111111000000001111111111111",
    "111111111111111111111100001111111111110000000011111111111111",
    "111111111111111111111100001111111111110000001111111111111111",
    "111111111111111111111122222111111111110000011111111111111111",
    "111111111111111111111111111111111111110000111111111111111111",
    "111111111111111111111111111111111111121111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111111111111111111111111111111111111111",
    "111111111111111111111111122000111111111111111111111111111111",
    "111111111111111111111111120000111111111111111111111111111111",
    "111111111111111111111111120000111111111111111100111111111111",
    "111111111111111111111111120000111111111111111111001100111111",
    "111111111111111111111111121111111111111111111110000000001111",
    "111111111111111111111111111111111111111111111111000000000001",
    "111111111111111111111111111111111111111111111111100000000000",
    "111111111111111111111111111111111111111111111111110000000000",
    "111111111111111111111111111111111111111111111111111000000000",
    "111111111111111111111111111111111111111111111111111100000000",
    "111111111111111111111111111111111111111111111111111110000000",
    "111111111111111111111111111111111111111111111111111111000000",
    "111111111111111111111111111111111111111111111111111111100000",
    "111111111111111111111111111111111111222211111111111111100000",
    "111111111111111111111111111111111112222211111111111111000000",
    "111111111111111111111111111111111111000111111111111110000000",
    "111111111111111111111111111111111111000111111111111110000000",
    "111111111111111111111111111111111111000111111111111100000000",
    "111111111111111111111111111111111111000111111111110000000000",
    "111111111111111111111111111111111111000011111111000000000000",
    "111111111111111111111111111111111111000011110000000000000000",
    "111111111111111111111111111111000000000000000000000000000000",
    "111111111111111111111111111100000000000000000000000000000000",
    "111111111111111111111111110000000000000000000000000000000000",
    "011111111111111111111110000000000000000000000000000000000000",
    "000011111221111111110000000000000000000000000000000000000000",
};

core::map_snapshot s_raw;
core::map_snapshot s_comp;
core::map_snapshot s_inf;
float s_px[256];
float s_py[256];

void blank(core::map_snapshot& m, int cols, int rows, uint8_t fill) {
    m = core::map_snapshot{};
    m.cols = static_cast<uint8_t>(cols);
    m.rows = static_cast<uint8_t>(rows);
    m.cell_size_m = 0.025f;
    m.origin_x_m = 0.0f;
    m.origin_y_m = 0.0f;
    for (int i = 0; i < cols * rows; ++i) m.grid[i] = fill;
}

uint8_t at(const core::map_snapshot& m, int c, int r) { return m.grid[r * m.cols + c]; }

void load(const char* const* rows) {
    blank(s_raw, k_cols, k_rows, k_unk);
    s_raw.origin_x_m = -0.30f;
    s_raw.origin_y_m = -0.60f;
    for (int r = 0; r < k_rows; ++r) {
        for (int c = 0; c < k_cols; ++c) s_raw.grid[r * k_cols + c] = static_cast<uint8_t>(rows[r][c] - '0');
    }
}

// Distance from a point to the nearest true cube's surface.
float clearance_m(float x, float y) {
    const float half = config::geometry::trial1_cube_size_m * 0.5f;
    float best = 1e9f;
    for (const auto& q : k_cubes) {
        const float dx = std::fmax(std::fabs(x - q[0]) - half, 0.0f);
        const float dy = std::fmax(std::fabs(y - q[1]) - half, 0.0f);
        best = std::fmin(best, std::hypot(dx, dy));
    }
    return best;
}

void test_cube_completion() {
    // A face 1 cell deep and 4 tall seen from the low-x side (free there, unknown behind): grows to 5 x 5 into the
    // unknown side; rows tie, so one row is added on the high side (add / 2 = 0 below, 1 above).
    blank(s_raw, 40, 40, k_free);
    for (int r = 0; r < 40; ++r)
        for (int c = 11; c < 16; ++c) s_raw.grid[r * 40 + c] = k_unk;
    for (int r = 10; r <= 13; ++r) s_raw.grid[r * 40 + 10] = k_occ;
    // A wall 30 cells long: left alone.
    for (int c = 5; c < 35; ++c) s_raw.grid[30 * 40 + c] = k_occ;

    const perception::cube_complete_stats st = perception::complete_cubes(s_raw, s_comp);
    assert(st.clusters == 2u && st.grown == 1u && !st.overflow);
    assert(st.cells_added == 25u - 4u);
    for (int r = 10; r <= 13; ++r)
        for (int c = 10; c <= 14; ++c) assert(at(s_comp, c, r) == k_occ);  // into the unseen side
    assert(at(s_comp, 9, 12) == k_free);                                     // not toward the robot
    for (int c = 0; c < 40; ++c) {
        assert(at(s_comp, c, 29) == at(s_raw, c, 29));
        assert(at(s_comp, c, 31) == at(s_raw, c, 31));
    }

    // A lone corner cell (7b run 1): free all around on the robot's side (low x, high y), unseen beyond the corner
    // (high x, low y). It must grow into the unseen quadrant, not evenly onto the free cells.
    blank(s_raw, 40, 40, k_free);
    for (int r = 0; r < 20; ++r)
        for (int c = 21; c < 40; ++c) s_raw.grid[r * 40 + c] = k_unk;
    s_raw.grid[20 * 40 + 20] = k_occ;
    (void)perception::complete_cubes(s_raw, s_comp);
    for (int r = 16; r <= 20; ++r)
        for (int c = 20; c <= 24; ++c) assert(at(s_comp, c, r) == k_occ);
    assert(at(s_comp, 19, 20) == k_free && at(s_comp, 20, 21) == k_free);

    // A lone return in open floor (seen free all round: a ghost echo or a pose error): never grown into a cube.
    blank(s_raw, 40, 40, k_free);
    s_raw.grid[20 * 40 + 20] = k_occ;
    s_raw.grid[20 * 40 + 21] = k_occ;
    const perception::cube_complete_stats ghost = perception::complete_cubes(s_raw, s_comp);
    assert(ghost.refused == 1u && ghost.grown == 0u);
    for (int i = 0; i < 40 * 40; ++i) assert(s_comp.grid[i] == s_raw.grid[i]);
    std::printf("  cube completion: face and lone corner grown into the unseen side, wall untouched, ghost refused\n");

    // 8a+ face rule: a lone corner cell is left as seen; a 4-cell face is grown and its box handed out; a straight
    // diagonal face (a cube at 45 deg) counts as a face; a 3-cell blob does not.
    perception::cube_box boxes[4];
    perception::cube_complete_opts opts{};
    opts.boxes = boxes;
    opts.max_boxes = 4u;
    blank(s_raw, 40, 40, k_free);
    for (int r = 0; r < 20; ++r)
        for (int c = 21; c < 40; ++c) s_raw.grid[r * 40 + c] = k_unk;
    s_raw.grid[20 * 40 + 20] = k_occ;
    perception::cube_complete_stats fs = perception::complete_cubes(s_raw, s_comp, 0.1f, nullptr, &opts);
    assert(fs.no_face == 1u && fs.grown == 0u && fs.boxes == 0u);
    for (int i = 0; i < 40 * 40; ++i) assert(s_comp.grid[i] == s_raw.grid[i]);
    blank(s_raw, 40, 40, k_free);
    for (int r = 0; r < 40; ++r)
        for (int c = 11; c < 16; ++c) s_raw.grid[r * 40 + c] = k_unk;
    for (int r = 10; r <= 13; ++r) s_raw.grid[r * 40 + 10] = k_occ;
    fs = perception::complete_cubes(s_raw, s_comp, 0.1f, nullptr, &opts);
    assert(fs.grown == 1u && fs.boxes == 1u && boxes[0].c0 == 10 && boxes[0].c1 == 14);
    blank(s_raw, 40, 40, k_unk);
    for (int k = 0; k < 4; ++k) s_raw.grid[(10 + k) * 40 + 10 + k] = k_occ;  // 45 deg face, 10.6 cm end to end
    fs = perception::complete_cubes(s_raw, s_comp, 0.1f, nullptr, &opts);
    assert(fs.no_face == 0u && fs.boxes == 1u);
    blank(s_raw, 40, 40, k_unk);
    s_raw.grid[10 * 40 + 10] = k_occ;
    s_raw.grid[10 * 40 + 11] = k_occ;
    s_raw.grid[11 * 40 + 10] = k_occ;
    fs = perception::complete_cubes(s_raw, s_comp, 0.1f, nullptr, &opts);
    assert(fs.no_face == 1u && fs.boxes == 0u);
    std::printf("  face rule: lone cell and blob kept as seen, straight and 45 deg faces grown\n");
}

void test_smooth_path() {
    // Empty map: an 8-connected staircase becomes one straight segment, resampled every 5 cm.
    blank(s_inf, 40, 40, k_free);
    float ix[12];
    float iy[12];
    for (int i = 0; i < 12; ++i) {
        ix[i] = 0.0125f + 0.025f * static_cast<float>(i);
        iy[i] = 0.0125f + 0.025f * static_cast<float>(i / 2);
    }
    uint16_t n = planning::smooth_path(s_inf, ix, iy, 12u, 0.05f, s_px, s_py, 256u);
    assert(n >= 2u);
    assert(std::fabs(s_px[0] - ix[0]) < 1e-4f && std::fabs(s_py[0] - iy[0]) < 1e-4f);
    assert(std::fabs(s_px[n - 1] - ix[11]) < 1e-4f && std::fabs(s_py[n - 1] - iy[11]) < 1e-4f);
    const float h0 = std::atan2(iy[11] - iy[0], ix[11] - ix[0]);
    for (uint16_t i = 1; i < n; ++i) {
        assert(std::fabs(core::wrap_angle_rad(std::atan2(s_py[i] - s_py[i - 1], s_px[i] - s_px[i - 1]) - h0)) < 0.01f);
    }

    // A block in the way: A* around it, smoothing never cuts through an occupied cell.
    for (int r = 5; r < 30; ++r)
        for (int c = 18; c < 22; ++c) s_inf.grid[r * 40 + c] = k_occ;
    const planning::astar_result res = planning::plan_astar_bounded(s_inf, 0.10f, 0.20f, 0.85f, 0.20f, 5000u);
    assert(res.found);
    n = planning::smooth_path(s_inf, res.path_x, res.path_y, res.path_len, 0.0125f, s_px, s_py, 256u);
    assert(n >= 2u);
    for (uint16_t i = 0; i < n; ++i) {
        const int c = static_cast<int>(s_px[i] / 0.025f);
        const int r = static_cast<int>(s_py[i] / 0.025f);
        assert(at(s_inf, c, r) != k_occ);
    }
    std::printf("  smooth_path: staircase -> straight, detour stays off occupied cells (%u pts)\n", n);
}

void test_real_map(const char* name, const char* const* rows, bool face = false) {
    load(rows);
    perception::cube_complete_opts opts{};
    opts.require_face = face;
    const perception::cube_complete_stats st = perception::complete_cubes(s_raw, s_comp, 0.1f, nullptr, &opts);
    if (face) std::printf("  %s (face rule): %u no face, %u refused\n", name, st.no_face, st.refused);
    perception::inflate_occupancy(s_comp, s_inf);
    const planning::astar_result res = planning::plan_astar_bounded(s_inf, 0.0f, 0.0f, k_goal_x, k_goal_y, 3000u);
    assert(res.found);
    const planning::pivot_rule rule{&s_comp, config::geometry::max_safe_turn_in_place_radius_m,
                                    config::tuning::path_sharp_corner_rad};
    const uint16_t n =
        planning::smooth_path(s_inf, res.path_x, res.path_y, res.path_len, 0.025f, s_px, s_py, 256u, &rule);
    assert(n >= 2u);
    assert(std::hypot(s_px[n - 1] - k_goal_x, s_py[n - 1] - k_goal_y) < s_inf.cell_size_m);

    const float tyre_need_m = config::geometry::outer_wheel_width_m * 0.5f;
    const float pivot_need_m = config::geometry::max_safe_turn_in_place_radius_m;
    float closest = 1e9f;
    float worst_pivot = 1e9f;
    int pivots = 0;
    for (uint16_t i = 0; i < n; ++i) closest = std::fmin(closest, clearance_m(s_px[i], s_py[i]));
    for (uint16_t i = 1; i + 1 < n; ++i) {
        const float h1 = std::atan2(s_py[i] - s_py[i - 1], s_px[i] - s_px[i - 1]);
        const float h2 = std::atan2(s_py[i + 1] - s_py[i], s_px[i + 1] - s_px[i]);
        if (std::fabs(core::wrap_angle_rad(h2 - h1)) > config::tuning::path_sharp_corner_rad) {
            ++pivots;
            worst_pivot = std::fmin(worst_pivot, clearance_m(s_px[i], s_py[i]));
        }
    }
    // The bench (main.cpp) refuses a stop-and-turn point closer than the turn radius to a MAPPED cube (its only
    // view; completed cubes are bigger than the true ones): smooth_path's pivot rule must have moved them clear.
    float worst_map_pivot = 1e9f;
    for (uint16_t i = 1; i + 1 < n; ++i) {
        const float h1 = std::atan2(s_py[i] - s_py[i - 1], s_px[i] - s_px[i - 1]);
        const float h2 = std::atan2(s_py[i + 1] - s_py[i], s_px[i + 1] - s_px[i]);
        if (std::fabs(core::wrap_angle_rad(h2 - h1)) <= config::tuning::path_sharp_corner_rad) continue;
        worst_map_pivot = std::fmin(worst_map_pivot, planning::obstacle_clearance_m(s_comp, s_px[i], s_py[i], 0.3f));
    }
    if (pivots > 0) std::printf("  %s: worst pivot vs the MAPPED cubes %.1f cm\n", name, worst_map_pivot * 100.0f);
    std::printf("  %s: %u clusters (%u grown, +%u cells), A* %u cells -> %u pts, closest %.1f cm (need %.1f), "
                "%d pivots worst %.1f cm (need %.1f)\n",
                name, st.clusters, st.grown, st.cells_added, res.path_len, n, closest * 100.0f, tyre_need_m * 100.0f,
                pivots, pivots > 0 ? worst_pivot * 100.0f : 0.0f, pivot_need_m * 100.0f);
    assert(closest >= tyre_need_m);
    assert(pivots == 0 || worst_pivot >= pivot_need_m);
    assert(pivots == 0 || worst_map_pivot >= pivot_need_m);

    // Replan check: the fresh path is clear; a new obstacle on it is found at (or just before) its point.
    assert(planning::first_blocked_point(s_inf, s_px, s_py, n, 0u) == n);
    const uint16_t mid = static_cast<uint16_t>(n / 2u);
    const int bc = static_cast<int>((s_px[mid] - s_inf.origin_x_m) / s_inf.cell_size_m);
    const int br = static_cast<int>((s_py[mid] - s_inf.origin_y_m) / s_inf.cell_size_m);
    const uint8_t keep = s_inf.grid[br * k_cols + bc];
    s_inf.grid[br * k_cols + bc] = k_occ;
    const uint16_t hit = planning::first_blocked_point(s_inf, s_px, s_py, n, 0u);
    assert(hit + 2u >= mid && hit <= mid + 1u);
    assert(planning::first_blocked_point(s_inf, s_px, s_py, n, static_cast<uint16_t>(mid + 2u)) == n);
    s_inf.grid[br * k_cols + bc] = keep;
}

}  // namespace

void test_start_inside_margin() {
    // The robot 7 cm in front of cube 1's face (inside the 9 cm margin): A* refuses that start; escape_start gives
    // the nearest free cell, A* plans from there and the robot's position goes in front: the path backs out first.
    load(k_map_a);
    (void)perception::complete_cubes(s_raw, s_comp);
    perception::inflate_occupancy(s_comp, s_inf);
    const float sx = 0.40f - 0.05f - 0.07f;
    const float sy = 0.0f;
    planning::astar_result res = planning::plan_astar_bounded(s_inf, sx, sy, k_goal_x, k_goal_y, 3000u);
    assert(!res.found);
    float ex = 0.0f;
    float ey = 0.0f;
    assert(planning::escape_start(s_inf, sx, sy, 0.10f, ex, ey));
    assert(clearance_m(ex, ey) > clearance_m(sx, sy));  // away from the cube
    res = planning::plan_astar_bounded(s_inf, ex, ey, k_goal_x, k_goal_y, 3000u);
    assert(res.found);
    float fx[130];
    float fy[130];
    fx[0] = sx;
    fy[0] = sy;
    for (uint16_t i = 0; i < res.path_len; ++i) {
        fx[i + 1u] = res.path_x[i];
        fy[i + 1u] = res.path_y[i];
    }
    const uint16_t n = planning::smooth_path(s_inf, fx, fy, static_cast<uint16_t>(res.path_len + 1u), 0.025f, s_px, s_py, 256u);
    float closest = 1e9f;
    for (uint16_t i = 0; i < n; ++i) closest = std::fmin(closest, clearance_m(s_px[i], s_py[i]));
    std::printf("  start inside the margin: escape %.1f cm to (%.3f, %.3f), path %u pts, closest %.1f cm\n",
                std::hypot(ex - sx, ey - sy) * 100.0f, ex, ey, n, closest * 100.0f);
    assert(closest >= clearance_m(sx, sy) - 1e-3f);  // never closer than where it started
    // A free start is returned as it is.
    assert(planning::escape_start(s_inf, 0.0f, 0.0f, 0.10f, ex, ey) && ex == 0.0f && ey == 0.0f);
}

void test_stop_of_run_1() {
    // The first 7b run stopped here: robot at (0.683, -0.138), heading 26 deg, cube 3 known only by its corner cell.
    // The completed cube must not reach toward the robot, and a replan from this pose must be accepted and safe.
    load(k_map_c);
    (void)perception::complete_cubes(s_raw, s_comp);
    perception::inflate_occupancy(s_comp, s_inf);
    const float rx = 0.6826f;
    const float ry = -0.1377f;
    const float near = planning::obstacle_clearance_m(s_comp, rx, ry, 0.3f);
    float ex = 0.0f;
    float ey = 0.0f;
    assert(planning::escape_start(s_inf, rx, ry, 0.12f, ex, ey));
    const planning::astar_result res = planning::plan_astar_bounded(s_inf, ex, ey, k_goal_x, k_goal_y, 4000u);
    assert(res.found);
    const planning::pivot_rule rule{&s_comp, config::geometry::max_safe_turn_in_place_radius_m,
                                    config::tuning::path_sharp_corner_rad};
    const uint16_t n = planning::smooth_path(s_inf, res.path_x, res.path_y, res.path_len, 0.025f, s_px, s_py, 256u, &rule);
    float closest = 1e9f;
    for (uint16_t i = 0; i < n; ++i) closest = std::fmin(closest, clearance_m(s_px[i], s_py[i]));
    const float h0 = std::atan2(s_py[1] - s_py[0], s_px[1] - s_px[0]);
    const float turn0 = std::fabs(core::wrap_angle_rad(h0 - 0.4495f));
    std::printf("  run 1 stop: mapped obstacle %.1f cm from the robot (was 3.7), replan %u pts, start turn %.0f deg, "
                "closest true cube %.1f cm\n", near * 100.0f, n, turn0 * core::k_rad_to_deg, closest * 100.0f);
    assert(near >= 0.08f);  // the seen corner cell lies ~1 cell outside the true face: 8.7 cm vs 11.2 true
    assert(closest >= config::geometry::outer_wheel_width_m * 0.5f);
}

int main() {
    test_cube_completion();
    test_smooth_path();
    test_real_map("6b-4 map 233312", k_map_a);
    test_real_map("6b-4 map 232043", k_map_b);
    test_real_map("6b-4 map 233312", k_map_a, true);
    test_real_map("6b-4 map 232043", k_map_b, true);
    test_start_inside_margin();
    test_stop_of_run_1();
    std::printf("test_planner passed\n");
    return 0;
}
