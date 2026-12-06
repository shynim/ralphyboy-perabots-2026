#include "escape.h"

#include <cmath>

#include "occupancy.h"

namespace perabot::planning {

namespace {

constexpr float k_step_m = 0.01f;
constexpr float k_turn_step_rad = 15.0f * 0.017453293f;
constexpr float k_sweep_step_rad = 3.0f * 0.017453293f;

float centre_clearance(float x, float y, const float* ox, const float* oy, uint16_t n) {
    float d2 = 1e9f;
    for (uint16_t i = 0u; i < n; ++i) {
        const float dx = ox[i] - x;
        const float dy = oy[i] - y;
        d2 = std::fmin(d2, dx * dx + dy * dy);
    }
    return std::sqrt(d2);
}

bool straight_ok(float x, float y, float a, float d, float need, const float* ox, const float* oy, uint16_t n) {
    const float c = std::cos(a);
    const float s = std::sin(a);
    const int k = static_cast<int>(std::fabs(d) / k_step_m + 0.5f);
    for (int j = 1; j <= k; ++j) {
        const float t = d * static_cast<float>(j) / static_cast<float>(k);
        if (footprint_clearance_m(x + t * c, y + t * s, a, ox, oy, n) < need) return false;
    }
    return true;
}

}  // namespace

uint16_t gather_obstacle_points(const core::map_snapshot& map, float x_m, float y_m, float radius_m, float* ox_m,
                                float* oy_m, uint16_t max_points) noexcept {
    if (map.cell_size_m <= 0.0f || ox_m == nullptr || oy_m == nullptr) return 0u;
    const float cell = map.cell_size_m;
    const int c0 = static_cast<int>(std::floor((x_m - radius_m - map.origin_x_m) / cell));
    const int c1 = static_cast<int>(std::floor((x_m + radius_m - map.origin_x_m) / cell));
    const int r0 = static_cast<int>(std::floor((y_m - radius_m - map.origin_y_m) / cell));
    const int r1 = static_cast<int>(std::floor((y_m + radius_m - map.origin_y_m) / cell));
    uint16_t n = 0u;
    for (int r = (r0 < 0 ? 0 : r0); r <= r1 && r < map.rows; ++r) {
        for (int c = (c0 < 0 ? 0 : c0); c <= c1 && c < map.cols; ++c) {
            const uint8_t v = map.grid[static_cast<size_t>(r) * map.cols + c];
            if (v != static_cast<uint8_t>(perception::cell_state::cell_occupied) &&
                v != static_cast<uint8_t>(perception::cell_state::cell_unconfirmed)) {
                continue;
            }
            const float px = map.origin_x_m + (static_cast<float>(c) + 0.5f) * cell;
            const float py = map.origin_y_m + (static_cast<float>(r) + 0.5f) * cell;
            if (std::hypot(px - x_m, py - y_m) > radius_m || n >= max_points) continue;
            ox_m[n] = px;
            oy_m[n] = py;
            ++n;
        }
    }
    return n;
}

float footprint_clearance_m(float x_m, float y_m, float angle_rad, const float* ox_m, const float* oy_m,
                            uint16_t n) noexcept {
    namespace g = config::geometry;
    const float c = std::cos(angle_rad);
    const float s = std::sin(angle_rad);
    float best = 1e9f;
    for (uint16_t i = 0u; i < n; ++i) {
        const float dx = ox_m[i] - x_m;
        const float dy = oy_m[i] - y_m;
        const float lx = c * dx + s * dy;
        const float ly = -s * dx + c * dy;
        const float ex = std::fmax(std::fmax(-g::footprint_rear_m - lx, lx - g::footprint_front_m), 0.0f);
        const float ey = std::fmax(std::fabs(ly) - g::footprint_half_width_m, 0.0f);
        float d = 0.0f;
        if (ex > 0.0f || ey > 0.0f) {
            d = std::sqrt(ex * ex + ey * ey);
        } else {  // inside: minus the distance to the nearest edge
            d = -std::fmin(std::fmin(g::footprint_front_m - lx, lx + g::footprint_rear_m),
                           g::footprint_half_width_m - std::fabs(ly));
        }
        // The CAD outline lies inside the turn-in-place circle too (the box's corners do not): box AND disc.
        const float dd = std::sqrt(dx * dx + dy * dy) - g::max_safe_turn_in_place_radius_m;
        best = std::fmin(best, std::fmax(d, dd));
    }
    return best;
}

escape_plan plan_escape(const core::pose& p, const float* ox_m, const float* oy_m, uint16_t n,
                        const escape_params& prm) noexcept {
    escape_plan out{false, false, 0.0f, 0.0f, 0.0f, centre_clearance(p.x_m, p.y_m, ox_m, oy_m, n)};
    if (out.end_clear_m >= prm.spin_clear_m) {
        out.ok = true;
        out.spin_here = true;
        return out;
    }
    // Already closer than the margin: never get closer than now.
    const float need = std::fmin(prm.margin_m, footprint_clearance_m(p.x_m, p.y_m, p.angle_rad, ox_m, oy_m, n) - 0.002f);
    const int fwd = static_cast<int>(prm.max_forward_m / k_step_m + 0.5f);
    const int back = static_cast<int>(std::fmax(prm.max_back_m, 0.0f) / k_step_m + 0.001f);
    const int turns = static_cast<int>(3.14159265f / k_turn_step_rad + 0.5f);
    const int sweeps = static_cast<int>(k_turn_step_rad / k_sweep_step_rad + 0.5f);
    auto move_cost = [&](float d) { return (d < 0.0f) ? -d * prm.back_cost : d; };
    float best = 1e9f;
    const float c0 = std::cos(p.angle_rad);
    const float s0 = std::sin(p.angle_rad);
    for (int i = -back; i <= fwd; ++i) {
        const float d1 = static_cast<float>(i) * k_step_m;
        const float base1 = move_cost(d1);
        if (base1 >= best) continue;
        if (!straight_ok(p.x_m, p.y_m, p.angle_rad, d1, need, ox_m, oy_m, n)) continue;
        const float x1 = p.x_m + d1 * c0;
        const float y1 = p.y_m + d1 * s0;
        const float cl1 = centre_clearance(x1, y1, ox_m, oy_m, n);
        if (cl1 >= prm.spin_clear_m) {
            best = base1;
            out = escape_plan{true, false, d1, 0.0f, 0.0f, cl1};
            continue;
        }
        // Turns both ways, widening; a side stops at its first blocked sweep.
        for (int dir = -1; dir <= 1; dir += 2) {
            for (int k = 1; k <= turns; ++k) {
                const float turn = static_cast<float>(dir * k) * k_turn_step_rad;
                bool clear = true;
                for (int j = 1; j <= sweeps && clear; ++j) {
                    const float a = p.angle_rad + turn - static_cast<float>(dir) * k_turn_step_rad *
                                                             (1.0f - static_cast<float>(j) / static_cast<float>(sweeps));
                    clear = footprint_clearance_m(x1, y1, a, ox_m, oy_m, n) >= need;
                }
                if (!clear) break;
                const float base2 = base1 + prm.turn_cost_m_per_rad * std::fabs(turn);
                if (base2 >= best) break;
                const float a2 = p.angle_rad + turn;
                const float c2 = std::cos(a2);
                const float s2 = std::sin(a2);
                // Second move: forward first at equal cost; backwards only along the track (not after a turn).
                for (int j = 1; j <= fwd; ++j) {
                    const float d2 = static_cast<float>(j) * k_step_m;
                    if (base2 + d2 >= best) break;
                    if (footprint_clearance_m(x1 + d2 * c2, y1 + d2 * s2, a2, ox_m, oy_m, n) < need) break;
                    const float cl2 = centre_clearance(x1 + d2 * c2, y1 + d2 * s2, ox_m, oy_m, n);
                    if (cl2 >= prm.spin_clear_m) {
                        best = base2 + d2;
                        out = escape_plan{true, false, d1, turn, d2, cl2};
                        break;
                    }
                }
            }
        }
    }
    return out;
}

}  // namespace perabot::planning
