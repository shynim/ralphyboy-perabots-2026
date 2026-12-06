#include "wall_fix.h"

#include <cmath>

#include "units.h"

namespace perabot::perception {

namespace {

struct line_stats {
    uint16_t n = 0u;
    float mx = 0.0f;
    float my = 0.0f;
    float dir_rad = 0.0f;  // direction of the fitted line, folded to (-pi/2, pi/2]
    float rms_m = 0.0f;    // distance from the fitted line
    float lo = 0.0f;       // extent along the wall
    float hi = 0.0f;
};

// Angle folded to (-pi/2, pi/2]: a line has no direction.
float fold(float a) {
    a = core::wrap_angle_rad(a);
    if (a > core::k_half_pi) a -= core::k_pi;
    if (a <= -core::k_half_pi) a += core::k_pi;
    return a;
}

// One pass: transform every point by (rot, dx, dy) about the centre, take the points within `band` of a wall line
// (x = 0 for left, y = 0 for bottom), fit a line (total least squares).
line_stats fit_wall(const float* xs, const float* ys, size_t n, float cx, float cy, float rot, float dx, float dy,
                    bool left, float band, const wall_fix_params& p) {
    const float c = std::cos(rot);
    const float s = std::sin(rot);
    line_stats st{};
    float sx = 0.0f;
    float sy = 0.0f;
    float sxx = 0.0f;
    float syy = 0.0f;
    float sxy = 0.0f;
    st.lo = 1e9f;
    st.hi = -1e9f;
    for (size_t i = 0u; i < n; ++i) {
        const float ux = xs[i] - cx;
        const float uy = ys[i] - cy;
        const float x = c * ux - s * uy + cx + dx;
        const float y = s * ux + c * uy + cy + dy;
        const float across = left ? x : y;
        const float along = left ? y : x;
        const float other = left ? x : y;  // distance from this wall
        const float to_other_wall = left ? y : x;
        if (std::fabs(across) > band || along < -0.02f || along > p.max_along_m) continue;
        if (std::fabs(other) < p.corner_skip_m && std::fabs(to_other_wall) < p.corner_skip_m) continue;
        ++st.n;
        sx += x;
        sy += y;
        sxx += x * x;
        syy += y * y;
        sxy += x * y;
        if (along < st.lo) st.lo = along;
        if (along > st.hi) st.hi = along;
    }
    if (st.n < 2u) return st;
    const float k = 1.0f / static_cast<float>(st.n);
    st.mx = sx * k;
    st.my = sy * k;
    const float vxx = sxx * k - st.mx * st.mx;
    const float vyy = syy * k - st.my * st.my;
    const float vxy = sxy * k - st.mx * st.my;
    const float th = 0.5f * std::atan2(2.0f * vxy, vxx - vyy);  // direction of most spread
    st.dir_rad = fold(th);
    // Variance across the line = the smaller eigenvalue.
    const float tr = vxx + vyy;
    const float det = vxx * vyy - vxy * vxy;
    const float disc = std::sqrt(std::fmax(0.0f, 0.25f * tr * tr - det));
    st.rms_m = std::sqrt(std::fmax(0.0f, 0.5f * tr - disc));
    return st;
}

}  // namespace

wall_fix_result fit_start_walls(const float* x_m, const float* y_m, size_t n, float centre_x_m, float centre_y_m,
                                const wall_fix_params& p) noexcept {
    wall_fix_result best{};
    uint32_t best_inliers = 0u;
    // A few starting headings across the guess's uncertainty: the widest band sees the right walls from one of them.
    const int k_starts = 7;
    for (int k = 0; k < k_starts; ++k) {
        float rot = p.max_heading_err_rad * (static_cast<float>(k) / (k_starts - 1) * 2.0f - 1.0f);
        float dx = 0.0f;
        float dy = 0.0f;
        line_stats l{};
        line_stats b{};
        bool ok = true;
        for (int it = 0; it < 3 && ok; ++it) {
            const float band = p.band_m[it];
            for (int rep = 0; rep < 2 && ok; ++rep) {
                l = fit_wall(x_m, y_m, n, centre_x_m, centre_y_m, rot, dx, dy, true, band, p);
                b = fit_wall(x_m, y_m, n, centre_x_m, centre_y_m, rot, dx, dy, false, band, p);
                if (l.n < p.min_points || b.n < p.min_points) {
                    ok = false;
                    break;
                }
                // Left wall should run along y (pi/2), bottom along x (0): rotate by the weighted error.
                const float el = fold(l.dir_rad - core::k_half_pi);
                const float eb = fold(b.dir_rad);
                const float wl = static_cast<float>(l.n);
                const float wb = static_cast<float>(b.n);
                const float drot = -(wl * el + wb * eb) / (wl + wb);
                // Rotating about the centre moves the walls' points: refit them, then shift onto the walls.
                rot += drot;
                l = fit_wall(x_m, y_m, n, centre_x_m, centre_y_m, rot, dx, dy, true, band, p);
                b = fit_wall(x_m, y_m, n, centre_x_m, centre_y_m, rot, dx, dy, false, band, p);
                if (l.n < p.min_points || b.n < p.min_points) {
                    ok = false;
                    break;
                }
                dx -= l.mx;
                dy -= b.my;
            }
        }
        if (!ok) continue;
        l = fit_wall(x_m, y_m, n, centre_x_m, centre_y_m, rot, dx, dy, true, p.band_m[2], p);
        b = fit_wall(x_m, y_m, n, centre_x_m, centre_y_m, rot, dx, dy, false, p.band_m[2], p);
        if (l.n < p.min_points || b.n < p.min_points) continue;
        const uint32_t inl = static_cast<uint32_t>(l.n) + b.n;
        if (inl <= best_inliers) continue;
        best_inliers = inl;
        best.rot_rad = core::wrap_angle_rad(rot);
        best.dx_m = dx;
        best.dy_m = dy;
        best.n_left = l.n;
        best.n_bottom = b.n;
        best.rms_left_m = l.rms_m;
        best.rms_bottom_m = b.rms_m;
        best.span_left_m = l.hi - l.lo;
        best.span_bottom_m = b.hi - b.lo;
    }
    best.ok = best_inliers > 0u && best.rms_left_m <= p.max_rms_m && best.rms_bottom_m <= p.max_rms_m &&
              std::fabs(best.rot_rad) <= p.max_heading_err_rad + 0.05f;
    // The shift is measured at the centre after the rotation: limit how far the robot may "jump".
    if (best.ok && std::hypot(best.dx_m, best.dy_m) > p.max_shift_m) best.ok = false;
    return best;
}

void apply_wall_fix(const wall_fix_result& f, float centre_x_m, float centre_y_m, float& x_m, float& y_m,
                    float& angle_rad) noexcept {
    const float c = std::cos(f.rot_rad);
    const float s = std::sin(f.rot_rad);
    const float ux = x_m - centre_x_m;
    const float uy = y_m - centre_y_m;
    x_m = c * ux - s * uy + centre_x_m + f.dx_m;
    y_m = s * ux + c * uy + centre_y_m + f.dy_m;
    angle_rad = core::wrap_angle_rad(angle_rad + f.rot_rad);
}

}  // namespace perabot::perception
