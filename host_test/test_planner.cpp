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
    for (int r = 10; r <= 14; ++r)
        for (int c = 10; c <= 14; ++c) assert(at(s_comp, c, r) == k_occ);
    assert(at(s_comp, 9, 12) == k_free);   // not grown toward the side it was seen from
    assert(at(s_comp, 15, 12) == k_unk);
    assert(at(s_comp, 10, 9) == k_free);
    for (int c = 0; c < 40; ++c) {
        assert(at(s_comp, c, 29) == at(s_raw, c, 29));
        assert(at(s_comp, c, 31) == at(s_raw, c, 31));
    }
    std::printf("  cube completion: face grown away from the robot, wall untouched\n");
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

void test_real_map(const char* name, const char* const* rows) {
    load(rows);
    const perception::cube_complete_stats st = perception::complete_cubes(s_raw, s_comp);
    perception::inflate_occupancy(s_comp, s_inf);
    const planning::astar_result res = planning::plan_astar_bounded(s_inf, 0.0f, 0.0f, k_goal_x, k_goal_y, 3000u);
    assert(res.found);
    const uint16_t n = planning::smooth_path(s_inf, res.path_x, res.path_y, res.path_len, 0.025f, s_px, s_py, 256u);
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
    std::printf("  %s: %u clusters (%u grown, +%u cells), A* %u cells -> %u pts, closest %.1f cm (need %.1f), "
                "%d pivots worst %.1f cm (need %.1f)\n",
                name, st.clusters, st.grown, st.cells_added, res.path_len, n, closest * 100.0f, tyre_need_m * 100.0f,
                pivots, pivots > 0 ? worst_pivot * 100.0f : 0.0f, pivot_need_m * 100.0f);
    assert(closest >= tyre_need_m);
    assert(pivots == 0 || worst_pivot >= pivot_need_m);
}

}  // namespace

int main() {
    test_cube_completion();
    test_smooth_path();
    test_real_map("6b-4 map 233312", k_map_a);
    test_real_map("6b-4 map 232043", k_map_b);
    std::printf("test_planner passed\n");
    return 0;
}
