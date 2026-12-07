#include "sonar_grow.h"

#include <cmath>

#include "units.h"

namespace perabot::perception {

namespace {

// Is a sensed cell within max_m of (x, y)?
bool near_sensed(const occupancy_grid& g, float x, float y, float max_m) noexcept {
    int c0 = 0;
    int r0 = 0;
    if (!g.world_to_cell(x, y, c0, r0)) return false;
    const float cell = g.cell_m();
    const int reach = static_cast<int>(std::ceil(max_m / cell)) + 1;
    for (int r = r0 - reach; r <= r0 + reach; ++r) {
        for (int c = c0 - reach; c <= c0 + reach; ++c) {
            if (!g.sensed(c, r)) continue;
            // Nearest point of that cell.
            const float cx = g.origin_x_m() + (static_cast<float>(c) + 0.5f) * cell;
            const float cy = g.origin_y_m() + (static_cast<float>(r) + 0.5f) * cell;
            const float qx = std::fmin(std::fmax(x, cx - 0.5f * cell), cx + 0.5f * cell);
            const float qy = std::fmin(std::fmax(y, cy - 0.5f * cell), cy + 0.5f * cell);
            if (std::hypot(x - qx, y - qy) <= max_m) return true;
        }
    }
    return false;
}

}  // namespace

sonar_grow_result grow_from_echo(occupancy_grid& g, float sx, float sy, float axis, float r,
                                 const sonar_grow_params& p) noexcept {
    sonar_grow_result out{};
    if (!std::isfinite(r) || r < p.min_range_m || r > p.max_range_m || g.cols() == 0u) return out;

    // An arena wall in the cone at this distance explains the echo.
    if (p.field_w_m > 0.0f && p.field_l_m > 0.0f) {
        const float d_w[4] = {sx, p.field_w_m - sx, sy, p.field_l_m - sy};
        const float a_w[4] = {core::k_pi, 0.0f, -core::k_half_pi, core::k_half_pi};
        for (int k = 0; k < 4; ++k) {
            if (std::fabs(core::wrap_angle_rad(a_w[k] - axis)) <= p.hear_half_rad && std::fabs(d_w[k] - r) <= p.tol_m) {
                out.wall = true;
                return out;
            }
        }
    }

    // Anchors: sensed cells a face at distance r can pass through, with the face's normal in the cone.
    const float cell = g.cell_m();
    const float reach_m = std::sqrt((r + p.tol_m) * (r + p.tol_m) + p.max_link_m * p.max_link_m) + cell;
    int c0 = 0;
    int r0 = 0;
    if (!g.world_to_cell(sx, sy, c0, r0)) return out;
    const int reach = static_cast<int>(std::ceil(reach_m / cell));
    bool have = false;
    float best_link = 1e9f;
    float best_phi = 0.0f;
    float best_px = 0.0f;
    float best_py = 0.0f;
    // Second-best of another orientation, to detect ambiguity.
    float other_link = 1e9f;
    struct cand {
        float link;
        float phi;
        float px;
        float py;
    };
    constexpr int k_max_cands = 64;
    cand cands[k_max_cands];
    int nc = 0;
    for (int rr = r0 - reach; rr <= r0 + reach; ++rr) {
        for (int cc = c0 - reach; cc <= c0 + reach; ++cc) {
            if (!g.sensed(cc, rr)) continue;
            // The anchor cell's point nearest the sensor (a return lies on the cell's sensor-facing side).
            const float cx = g.origin_x_m() + (static_cast<float>(cc) + 0.5f) * cell;
            const float cy = g.origin_y_m() + (static_cast<float>(rr) + 0.5f) * cell;
            const float px = std::fmin(std::fmax(sx, cx - 0.5f * cell), cx + 0.5f * cell);
            const float py = std::fmin(std::fmax(sy, cy - 0.5f * cell), cy + 0.5f * cell);
            const float d = std::hypot(px - sx, py - sy);
            const float bearing = std::atan2(py - sy, px - sx);
            if (d < r - p.tol_m) continue;  // nearer than the echo: not this face
            auto consider = [&](float phi, float link) {
                if (std::fabs(core::wrap_angle_rad(phi - axis)) > p.hear_half_rad || link > p.max_link_m) return;
                if (nc < k_max_cands) cands[nc++] = cand{link, phi, px, py};
            };
            if (d <= r + p.tol_m) {
                consider(bearing, 0.0f);
            } else {
                const float alpha = std::acos(r / d);
                const float link = std::sqrt(d * d - r * r);
                consider(bearing + alpha, link);
                consider(bearing - alpha, link);
            }
        }
    }
    for (int i = 0; i < nc; ++i) {
        if (cands[i].link < best_link) {
            best_link = cands[i].link;
            best_phi = cands[i].phi;
            best_px = cands[i].px;
            best_py = cands[i].py;
            have = true;
        }
    }
    if (!have) return out;
    out.anchored = true;
    for (int i = 0; i < nc; ++i) {  // a face turned another way that fits about as well
        if (std::fabs(core::wrap_angle_rad(cands[i].phi - best_phi)) > p.turn_apart_rad && cands[i].link < other_link) {
            other_link = cands[i].link;
        }
    }
    if (other_link <= best_link + cell) {
        out.ambiguous = true;
        return out;
    }
    const float fx = sx + r * std::cos(best_phi);
    const float fy = sy + r * std::sin(best_phi);
    out.anchor_x_m = best_px;
    out.anchor_y_m = best_py;
    out.foot_x_m = fx;
    out.foot_y_m = fy;

    if (best_link < 0.5f * cell) return out;  // the echo is the anchor itself: nothing new about the obstacle
    // From the anchor toward the foot, half a cell at a time, while within max_grow_m of a sensed cell; a quarter
    // cell behind the face (away from the sensor), so a face on a cell edge grows into the obstacle's side.
    const float ux = 0.25f * cell * std::cos(best_phi);
    const float uy = 0.25f * cell * std::sin(best_phi);
    const float len = std::hypot(fx - best_px, fy - best_py);
    const int steps = static_cast<int>(std::ceil(len / (0.5f * cell)));
    int last_c = -1;
    int last_r = -1;
    for (int k = 1; k <= steps; ++k) {
        const float f = static_cast<float>(k) / static_cast<float>(steps);
        const float qx = best_px + f * (fx - best_px) + ux;
        const float qy = best_py + f * (fy - best_py) + uy;
        int qc = 0;
        int qr = 0;
        if (!g.world_to_cell(qx, qy, qc, qr)) break;
        if (qc == last_c && qr == last_r) continue;
        last_c = qc;
        last_r = qr;
        if (g.sensed(qc, qr) || g.fixed(qc, qr)) continue;
        if (!near_sensed(g, qx, qy, p.max_grow_m)) break;  // the limit: the obstacle grows this much at most
        g.add_grow_hit(qx, qy, p.weight);
        ++out.cells;
    }
    return out;
}

}  // namespace perabot::perception
