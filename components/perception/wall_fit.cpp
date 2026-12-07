#include "wall_fit.h"

#include <cmath>

#include "units.h"

namespace perabot::perception {

namespace {
constexpr float k_bin_m = 0.005f;
constexpr float k_half_span_m = 1.0f;  // histogram reach around the pivot (points come from <= 0.8 m)
constexpr int k_bins = static_cast<int>(2.0f * k_half_span_m / k_bin_m) + 1;
constexpr float k_neighbour_m = 0.04f;  // consecutive beams this close lie on the same wall
constexpr size_t k_max_points = maze_lock_work::k_points;

// How peaky the x and y histograms are with the points rotated by `rot` about the pivot (aligned walls = high).
float alignment_score(const float* x, const float* y, size_t n, float px, float py, float rot) noexcept {
    static uint16_t hx[k_bins];
    static uint16_t hy[k_bins];
    for (int i = 0; i < k_bins; ++i) hx[i] = hy[i] = 0u;
    const float c = std::cos(rot);
    const float s = std::sin(rot);
    for (size_t i = 0u; i < n; ++i) {
        const float dx = x[i] - px;
        const float dy = y[i] - py;
        const int bx = static_cast<int>(std::floor((c * dx - s * dy + k_half_span_m) / k_bin_m));
        const int by = static_cast<int>(std::floor((s * dx + c * dy + k_half_span_m) / k_bin_m));
        if (bx >= 0 && bx < k_bins) ++hx[bx];
        if (by >= 0 && by < k_bins) ++hy[by];
    }
    float score = 0.0f;
    for (int i = 0; i < k_bins; ++i) score += static_cast<float>(hx[i]) * hx[i] + static_cast<float>(hy[i]) * hy[i];
    return score;
}
}  // namespace

maze_lock_result fit_maze_grid(const float* x, const float* y, size_t n, float pivot_x, float pivot_y,
                               const maze_lock_params& prm, maze_lock_work& work) noexcept {
    maze_lock_result res{};
    if (x == nullptr || y == nullptr || n < 2u * prm.min_points) return res;
    if (n > k_max_points) n = k_max_points;

    // 1. Heading: coarse 0.25 deg steps, then 0.05 deg around the best.
    float best_rot = 0.0f;
    float best_score = -1.0f;
    const float coarse = 0.25f * core::k_deg_to_rad;
    for (float r = -prm.max_rot_rad; r <= prm.max_rot_rad + 1e-6f; r += coarse) {
        const float sc = alignment_score(x, y, n, pivot_x, pivot_y, r);
        if (sc > best_score) {
            best_score = sc;
            best_rot = r;
        }
    }
    const float fine = 0.05f * core::k_deg_to_rad;
    const float centre = best_rot;
    for (float r = centre - coarse; r <= centre + coarse + 1e-6f; r += fine) {
        const float sc = alignment_score(x, y, n, pivot_x, pivot_y, r);
        if (sc > best_score) {
            best_score = sc;
            best_rot = r;
        }
    }
    res.rot_rad = best_rot;

    // 2. Rotate (relative to the pivot) and sort the points by the direction of their wall.
    float* const rx = work.rx;
    float* const ry = work.ry;
    uint8_t* const kind = work.kind;  // 0 unknown, 1 on a vertical line (wall across x), 2 on a horizontal line
    const float c = std::cos(best_rot);
    const float s = std::sin(best_rot);
    for (size_t i = 0u; i < n; ++i) {
        const float dx = x[i] - pivot_x;
        const float dy = y[i] - pivot_y;
        rx[i] = c * dx - s * dy;
        ry[i] = s * dx + c * dy;
    }
    uint16_t nx = 0u;
    uint16_t ny = 0u;
    for (size_t i = 0u; i < n; ++i) {
        kind[i] = 0u;
        float ddx = 0.0f;
        float ddy = 0.0f;
        bool have = false;
        for (int side = -1; side <= 1; side += 2) {
            const long j = static_cast<long>(i) + side;
            if (j < 0 || j >= static_cast<long>(n)) continue;
            const float ex = rx[j] - rx[i];
            const float ey = ry[j] - ry[i];
            if (ex * ex + ey * ey > k_neighbour_m * k_neighbour_m) continue;
            ddx += (side > 0) ? ex : -ex;
            ddy += (side > 0) ? ey : -ey;
            have = true;
        }
        if (!have) continue;
        if (std::fabs(ddx) < 0.5f * std::fabs(ddy)) {
            kind[i] = 1u;
            ++nx;
        } else if (std::fabs(ddy) < 0.5f * std::fabs(ddx)) {
            kind[i] = 2u;
            ++ny;
        }
    }
    res.n_xwall = nx;
    res.n_ywall = ny;
    if (nx < prm.min_points || ny < prm.min_points) return res;

    // 3. Pitch: the spacing whose phase the most points agree on (both directions together).
    float best_s = prm.nominal_pitch_m;
    float best_r = -1.0f;
    float best_ax = 0.0f;
    float best_ay = 0.0f;
    for (float sp = prm.pitch_min_m; sp <= prm.pitch_max_m + 1e-6f; sp += 0.0005f) {
        const float w = core::k_two_pi / sp;
        float cx = 0.0f, sx = 0.0f, cy = 0.0f, sy = 0.0f;
        for (size_t i = 0u; i < n; ++i) {
            if (kind[i] == 1u) {
                cx += std::cos(w * rx[i]);
                sx += std::sin(w * rx[i]);
            } else if (kind[i] == 2u) {
                cy += std::cos(w * ry[i]);
                sy += std::sin(w * ry[i]);
            }
        }
        const float rxs = std::sqrt(cx * cx + sx * sx) / static_cast<float>(nx);
        const float rys = std::sqrt(cy * cy + sy * sy) / static_cast<float>(ny);
        const float r = (rxs * nx + rys * ny) / static_cast<float>(nx + ny);
        if (r > best_r) {
            best_r = r;
            best_s = sp;
            best_ax = std::atan2(sx, cx);
            best_ay = std::atan2(sy, cy);
            res.resultant_x = rxs;
            res.resultant_y = rys;
        }
    }
    if (res.resultant_x < prm.min_resultant || res.resultant_y < prm.min_resultant) return res;

    // 4. The lines: offsets from the phases, then the line nearest each expected boundary.
    const float ox = pivot_x + best_ax / core::k_two_pi * best_s;  // some vertical line
    const float oy = pivot_y + best_ay / core::k_two_pi * best_s;  // some horizontal line
    res.grid.pitch_m = best_s;
    res.grid.x0_m = ox + std::round((prm.west_x_m - ox) / best_s) * best_s;
    const float top = oy + std::round((prm.top_y_m - oy) / best_s) * best_s;
    res.grid.y0_m = top - static_cast<float>(config::geometry::maze_rows) * best_s;
    res.ok = true;
    return res;
}

}  // namespace perabot::perception
