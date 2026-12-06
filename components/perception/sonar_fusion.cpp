#include "sonar_fusion.h"

#include <cmath>

#include "units.h"

namespace perabot::perception {

void sonar_filter::reset() noexcept {
    for (auto& l : last_) l = last_echo{NAN, 0.0f, 0.0f, 0.0f, 0u};
}

sonar_reading sonar_filter::update(uint8_t id, float range_m, float sx_m, float sy_m, float axis_rad) noexcept {
    sonar_reading out{false, range_m, 0u};
    if (id >= config::geometry::sonar_count) return out;
    last_echo& l = last_[id];
    if (!std::isfinite(range_m)) {
        l.streak = 0u;
        l.range_m = NAN;
        return out;
    }
    uint8_t streak = 1u;
    if (l.streak > 0u && std::isfinite(l.range_m) &&
        std::fabs(core::wrap_angle_rad(axis_rad - l.axis_rad)) <= p_.max_swing_rad) {
        // Moving toward the surface along the old beam shortens the range by that much.
        const float along = (sx_m - l.sx_m) * std::cos(l.axis_rad) + (sy_m - l.sy_m) * std::sin(l.axis_rad);
        const float expect = l.range_m - along;
        if (std::fabs(range_m - expect) <= p_.agree_m) {
            streak = static_cast<uint8_t>((l.streak < 250u) ? l.streak + 1u : l.streak);
        }
    }
    l = last_echo{range_m, sx_m, sy_m, axis_rad, streak};
    out.streak = streak;
    out.confirmed = streak >= p_.confirm_count;
    return out;
}

namespace {

constexpr int k_max_samples = 41;

bool occupied_cell(const occupancy_grid& g, int c, int r) {
    return !g.fixed(c, r) && g.state(c, r) == cell_state::cell_occupied;
}

bool lidar_free(const occupancy_grid& g, int c, int r, int16_t free_ev) {
    return g.state(c, r) == cell_state::cell_free && g.evidence(c, r) <= free_ev;
}

}  // namespace

sonar_fuse_result fuse_sonar_echo(occupancy_grid& grid, float sx_m, float sy_m, float axis_rad, float range_m,
                                  float half_beam_rad, int16_t weight, bool near,
                                  int16_t lidar_free_evidence) noexcept {
    const float cell = grid.cell_m();
    if (grid.cols() == 0u || !(range_m > 0.0f) || !(cell > 0.0f) || !(half_beam_rad >= 0.0f)) {
        return sonar_fuse_result::outside;
    }
    // Arc samples at most half a cell apart, centre first in the scoring (|offset| decides ties).
    int n = static_cast<int>(std::ceil(2.0f * half_beam_rad * range_m / (0.5f * cell))) + 1;
    if (n < 1) n = 1;
    if (n > k_max_samples) n = k_max_samples;
    if (n % 2 == 0) ++n;
    int cs[k_max_samples];
    int rs[k_max_samples];
    float offs[k_max_samples];
    int m = 0;
    bool any_on_map = false;
    for (int i = 0; i < n; ++i) {
        const float off = (n == 1) ? 0.0f : -half_beam_rad + 2.0f * half_beam_rad * static_cast<float>(i) / (n - 1);
        const float a = axis_rad + off;
        const float ca = std::cos(a);
        const float sa = std::sin(a);
        // The surface is at range_m; a wall's face sits on a cell boundary, so look half a cell deeper too.
        int c = 0;
        int r = 0;
        int c2 = 0;
        int r2 = 0;
        const bool in1 = grid.world_to_cell(sx_m + range_m * ca, sy_m + range_m * sa, c, r);
        const bool in2 = grid.world_to_cell(sx_m + (range_m + 0.5f * cell) * ca, sy_m + (range_m + 0.5f * cell) * sa, c2, r2);
        if ((in1 && grid.fixed(c, r)) || (in2 && grid.fixed(c2, r2)) || (!in1 && !in2)) {
            if (in1 || in2) return sonar_fuse_result::wall;
            continue;  // off the map on this edge ray
        }
        if (!in1) continue;
        any_on_map = true;
        cs[m] = c;
        rs[m] = r;
        offs[m] = std::fabs(off);
        ++m;
    }
    if (!any_on_map) return sonar_fuse_result::outside;

    int best = -1;
    // 1. an occupied arc cell (the same object): reinforce it
    for (int i = 0; i < m; ++i) {
        if (occupied_cell(grid, cs[i], rs[i]) && (best < 0 || offs[i] < offs[best])) best = i;
    }
    if (best >= 0) {
        grid.add_point_hit(grid.origin_x_m() + (cs[best] + 0.5f) * cell, grid.origin_y_m() + (rs[best] + 0.5f) * cell,
                           weight, near);
        return sonar_fuse_result::reinforced;
    }
    // 2. an arc cell beside an occupied one, not seen free by the LiDAR
    for (int i = 0; i < m; ++i) {
        if (lidar_free(grid, cs[i], rs[i], lidar_free_evidence)) continue;
        bool next = false;
        for (int dr = -1; dr <= 1 && !next; ++dr) {
            for (int dc = -1; dc <= 1 && !next; ++dc) {
                if (dc != 0 || dr != 0) next = occupied_cell(grid, cs[i] + dc, rs[i] + dr);
            }
        }
        if (next && (best < 0 || offs[i] < offs[best])) best = i;
    }
    if (best >= 0) {
        grid.add_point_hit(grid.origin_x_m() + (cs[best] + 0.5f) * cell, grid.origin_y_m() + (rs[best] + 0.5f) * cell,
                           weight, near);
        return sonar_fuse_result::beside;
    }
    // 3. the arc cell nearest the axis that the LiDAR has not seen through
    for (int i = 0; i < m; ++i) {
        if (!lidar_free(grid, cs[i], rs[i], lidar_free_evidence) && (best < 0 || offs[i] < offs[best])) best = i;
    }
    if (best < 0) return sonar_fuse_result::lidar_free;
    grid.add_point_hit(grid.origin_x_m() + (cs[best] + 0.5f) * cell, grid.origin_y_m() + (rs[best] + 0.5f) * cell,
                       weight, near);
    return sonar_fuse_result::placed;
}

}  // namespace perabot::perception
