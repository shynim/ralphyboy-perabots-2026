#include "sonar_grow.h"

#include <cmath>

#include "units.h"

namespace perabot::perception {

sonar_grow_result grow_from_echo(occupancy_grid& g, float sx, float sy, float axis, float r,
                                 const sonar_grow_params& p) noexcept {
    sonar_grow_result out{};
    if (!std::isfinite(r) || r < p.min_range_m || r > p.max_range_m || g.cols() == 0u) return out;
    const float ex = sx + r * std::cos(axis);  // the echo drawn on the axis
    const float ey = sy + r * std::sin(axis);

    // An arena wall explains the echo: a wall in the hearing cone at this distance, or the point on a wall.
    if (p.field_w_m > 0.0f && p.field_l_m > 0.0f) {
        const float d_w[4] = {sx, p.field_w_m - sx, sy, p.field_l_m - sy};
        const float a_w[4] = {core::k_pi, 0.0f, -core::k_half_pi, core::k_half_pi};
        for (int k = 0; k < 4; ++k) {
            if (std::fabs(core::wrap_angle_rad(a_w[k] - axis)) <= p.hear_half_rad &&
                std::fabs(d_w[k] - r) <= p.wall_tol_m) {
                out.wall = true;
            }
        }
        const float edge = std::fmin(std::fmin(ex, p.field_w_m - ex), std::fmin(ey, p.field_l_m - ey));
        if (edge < p.wall_tol_m) out.wall = true;
        if (out.wall) return out;
    }

    // The nearest sensed cell to the echo point.
    const float cell = g.cell_m();
    int c0 = 0;
    int r0 = 0;
    if (!g.world_to_cell(ex, ey, c0, r0)) return out;
    const int reach = static_cast<int>(std::ceil(p.max_grow_m / cell)) + 1;
    float best = p.max_grow_m;
    float ax = 0.0f;
    float ay = 0.0f;
    for (int rr = r0 - reach; rr <= r0 + reach; ++rr) {
        for (int cc = c0 - reach; cc <= c0 + reach; ++cc) {
            if (!g.sensed(cc, rr)) continue;
            const float cx = g.origin_x_m() + (static_cast<float>(cc) + 0.5f) * cell;
            const float cy = g.origin_y_m() + (static_cast<float>(rr) + 0.5f) * cell;
            const float qx = std::fmin(std::fmax(ex, cx - 0.5f * cell), cx + 0.5f * cell);  // nearest point
            const float qy = std::fmin(std::fmax(ey, cy - 0.5f * cell), cy + 0.5f * cell);
            const float d = std::hypot(ex - qx, ey - qy);
            if (d <= best) {
                best = d;
                ax = cx;
                ay = cy;
                out.anchored = true;
            }
        }
    }
    if (!out.anchored) return out;

    // From the obstacle out to the echo point, half a cell at a time.
    const float len = std::hypot(ex - ax, ey - ay);
    const int steps = static_cast<int>(std::ceil(len / (0.5f * cell)));
    int last_c = -1;
    int last_r = -1;
    for (int k = 1; k <= steps; ++k) {
        const float f = static_cast<float>(k) / static_cast<float>(steps);
        const float qx = ax + f * (ex - ax);
        const float qy = ay + f * (ey - ay);
        int qc = 0;
        int qr = 0;
        if (!g.world_to_cell(qx, qy, qc, qr)) break;
        if (qc == last_c && qr == last_r) continue;
        last_c = qc;
        last_r = qr;
        if (g.sensed(qc, qr) || g.fixed(qc, qr)) continue;
        g.add_grow_hit(qx, qy, p.weight);
        ++out.cells;
    }
    return out;
}

}  // namespace perabot::perception
