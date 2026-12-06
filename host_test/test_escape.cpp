// Getting unstuck (planning/escape): the moves must keep the footprint off every obstacle point and end where a
// full turn on the spot is clear.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "escape.h"
#include "geometry.h"
#include "occupancy.h"

using namespace perabot;

namespace {

core::map_snapshot s_map;
float s_ox[600];
float s_oy[600];

void empty_map() {
    std::memset(&s_map, 0, sizeof(s_map));
    s_map.cols = 50u;
    s_map.rows = 50u;
    s_map.cell_size_m = 0.025f;
    s_map.origin_x_m = -0.025f;
    s_map.origin_y_m = -0.025f;
    for (int i = 0; i < 50 * 50; ++i) s_map.grid[i] = static_cast<uint8_t>(perception::cell_state::cell_free);
}

void cube(float x0, float y0, uint8_t state = 2u) {  // 10 cm cube, lower-left corner (x0, y0)
    for (int r = 0; r < s_map.rows; ++r) {
        for (int c = 0; c < s_map.cols; ++c) {
            const float x = s_map.origin_x_m + (c + 0.5f) * s_map.cell_size_m;
            const float y = s_map.origin_y_m + (r + 0.5f) * s_map.cell_size_m;
            if (x > x0 && x < x0 + 0.1f && y > y0 && y < y0 + 0.1f) s_map.grid[r * s_map.cols + c] = state;
        }
    }
}

// Walks the plan and checks every step against the points, as the robot would drive it.
float walk(const core::pose& p, const planning::escape_plan& e, uint16_t n) {
    float worst = 1e9f;
    float x = p.x_m;
    float y = p.y_m;
    float a = p.angle_rad;
    for (int i = 0; i <= 100; ++i) {
        const float t = e.first_m * i / 100.0f;
        worst = std::fmin(worst, planning::footprint_clearance_m(x + t * std::cos(a), y + t * std::sin(a), a, s_ox, s_oy, n));
    }
    x += e.first_m * std::cos(a);
    y += e.first_m * std::sin(a);
    for (int i = 0; i <= 100; ++i) {
        worst = std::fmin(worst, planning::footprint_clearance_m(x, y, a + e.turn_rad * i / 100.0f, s_ox, s_oy, n));
    }
    a += e.turn_rad;
    for (int i = 0; i <= 100; ++i) {
        const float t = e.second_m * i / 100.0f;
        worst = std::fmin(worst, planning::footprint_clearance_m(x + t * std::cos(a), y + t * std::sin(a), a, s_ox, s_oy, n));
    }
    x += e.second_m * std::cos(a);
    y += e.second_m * std::sin(a);
    // The full spin at the end sweeps the real outline (10.5 cm), not the box's corners: centre to every point, less
    // half a cell (points are cell centres).
    for (uint16_t i = 0u; i < n; ++i) {
        const float d = std::hypot(s_ox[i] - x, s_oy[i] - y) - 0.0125f;
        assert(d >= config::geometry::max_safe_turn_in_place_radius_m);
    }
    return worst;
}

}  // namespace

int main() {
    planning::escape_params prm{};
    // ---- open floor: spin here
    {
        empty_map();
        cube(0.8f, 0.8f);
        const uint16_t n = planning::gather_obstacle_points(s_map, 0.5f, 0.5f, 0.4f, s_ox, s_oy, 600);
        const core::pose p{0, 0, 0.5f, 0.5f, 0.0f};
        const auto e = planning::plan_escape(p, s_ox, s_oy, n, prm);
        assert(e.ok && e.spin_here);
        std::printf("open floor: spin here\n");
    }
    // ---- nose 3 cm from a cube's face: back up (if allowed) or turn away + drive
    {
        empty_map();
        cube(0.595f, 0.45f);  // cells from x 0.6; robot front at 0.5 + 0.09 = 0.59
        const core::pose p{0, 0, 0.5f, 0.5f, 0.0f};
        const uint16_t n = planning::gather_obstacle_points(s_map, p.x_m, p.y_m, 0.4f, s_ox, s_oy, 600);
        prm.max_back_m = 0.10f;
        auto e = planning::plan_escape(p, s_ox, s_oy, n, prm);
        assert(e.ok && !e.spin_here);
        float w = walk(p, e, n);
        std::printf("nose at a cube, back allowed: %+.0f mm, turn %+.0f deg, %+.0f mm, worst %.1f mm\n", e.first_m * 1e3,
                    e.turn_rad * 57.3, e.second_m * 1e3, w * 1e3);
        assert(w >= prm.margin_m - 0.003f);
        prm.max_back_m = 0.0f;
        e = planning::plan_escape(p, s_ox, s_oy, n, prm);
        // The circle is 7.5 mm off the cube: no turn keeps the margin, and forward is blocked. Refusing is right
        // (CTRL then wiggles with the sonars and asks again).
        assert(!e.ok);
        std::printf("cube ahead-right, no backing: refused (right)\n");
        e = planning::plan_escape(core::pose{0, 0, 0.5f, 0.5f, 0.6f}, s_ox, s_oy, n, prm);
        assert(e.ok);
        w = walk(core::pose{0, 0, 0.5f, 0.5f, 0.6f}, e, n);
        const float now = planning::footprint_clearance_m(0.5f, 0.5f, 0.6f, s_ox, s_oy, n);
        std::printf("cube ahead-right, no backing: %+.0f mm, turn %+.0f deg, %+.0f mm, worst %.1f mm (now %.1f)\n",
                    e.first_m * 1e3, e.turn_rad * 57.3, e.second_m * 1e3, w * 1e3, now * 1e3);
        assert(w >= std::fmin(prm.margin_m, now - 0.002f) - 0.003f);
    }
    // ---- beside a cube's left face (the user's case) + a wall behind: must not swing the gripper into either
    {
        empty_map();
        cube(0.5f, 0.6f);  // cube left face... robot passes along its left side heading +y
        const core::pose p{0, 0, 0.43f, 0.62f, 1.5708f};  // centre 7 cm from the face at x 0.5, side 0 mm from it
        const uint16_t n = planning::gather_obstacle_points(s_map, p.x_m, p.y_m, 0.4f, s_ox, s_oy, 600);
        prm.max_back_m = 0.15f;
        const auto e = planning::plan_escape(p, s_ox, s_oy, n, prm);
        assert(e.ok);
        const float w = walk(p, e, n);
        std::printf("beside a cube: %+.0f mm, turn %+.0f deg, %+.0f mm, worst %.1f mm\n", e.first_m * 1e3,
                    e.turn_rad * 57.3, e.second_m * 1e3, w * 1e3);
        assert(w >= std::fmin(prm.margin_m, planning::footprint_clearance_m(p.x_m, p.y_m, p.angle_rad, s_ox, s_oy, n)) - 0.005f);
    }
    // ---- random corridors: whenever an escape is returned, walking it never comes closer than allowed
    {
        uint32_t seed = 12345u;
        auto rnd = [&]() {
            seed = seed * 1664525u + 1013904223u;
            return static_cast<float>(seed >> 8) / 16777216.0f;
        };
        int ok = 0;
        int tried = 0;
        for (int t = 0; t < 300; ++t) {
            empty_map();
            for (int k = 0; k < 4; ++k) cube(0.2f + 0.7f * rnd(), 0.2f + 0.7f * rnd());
            const core::pose p{0, 0, 0.3f + 0.5f * rnd(), 0.3f + 0.5f * rnd(), 6.283f * rnd()};
            const uint16_t n = planning::gather_obstacle_points(s_map, p.x_m, p.y_m, 0.45f, s_ox, s_oy, 600);
            const float now = planning::footprint_clearance_m(p.x_m, p.y_m, p.angle_rad, s_ox, s_oy, n);
            if (now < 0.0f) continue;  // inside a cube: not a real start
            ++tried;
            prm.max_back_m = 0.10f * rnd();
            const auto e = planning::plan_escape(p, s_ox, s_oy, n, prm);
            if (!e.ok) continue;
            ++ok;
            const float w = walk(p, e, n);
            assert(w >= std::fmin(prm.margin_m, now - 0.002f) - 0.004f);
        }
        std::printf("random: %d / %d escapes, all clear\n", ok, tried);
        assert(ok * 10 >= tried * 8);
    }
    std::printf("test_escape: all passed\n");
    return 0;
}
