#include "corner_fit.h"

#include <cmath>

#include "units.h"

namespace perabot::perception {

namespace {

constexpr float k_bin_m = 0.005f;
constexpr int k_bins = 64;             // offsets 0 .. 0.32 m from a wall
constexpr int k_window = 3;            // a wall's votes spread over ~1.5 cm (noise, a slightly turned scan)

struct offsets {
    float score;
    float px;      // robot centre from the left wall
    float py;      // robot centre from the bottom wall
    float rx;      // robot centre from the right wall / the top wall as the scan says (range scale included);
    float ty;      // < 0: not seen
};

constexpr float k_along_m = 0.05f;     // along-wall stretch: a wall hits many, a cube face one or two
constexpr float k_along_from_m = -0.3f;

// Each offset bin keeps which along-wall stretches voted for it (bit k = [from + k*0.05, +0.05) m along).
uint64_t along_bit(float along_m) {
    const int k = static_cast<int>((along_m - k_along_from_m) / k_along_m);
    return (k >= 0 && k < 64) ? (1ull << k) : 0ull;
}

// Longest run of consecutive stretches: a wall is continuous, a cube face covers at most 3 stretches and separate
// faces that happen to line up leave gaps.
int longest_run(uint64_t m) {
    int best = 0;
    while (m != 0ull) {
        m &= (m << 1);
        ++best;
    }
    return best;
}

// Best k_window-bin window within [lo, hi): how many separate stretches along the wall voted for it, and the offset.
void peak(const uint64_t* h, int lo, int hi, int& votes, float& at_m) {
    votes = 0;
    at_m = 0.0f;
    for (int b = lo; b + k_window <= hi && b + k_window <= k_bins; ++b) {
        uint64_t m = 0ull;
        for (int k = 0; k < k_window; ++k) m |= h[b + k];
        const int w = __builtin_popcountll(m);
        if (w > votes) {
            votes = w;
            at_m = (static_cast<float>(b) + 0.5f * k_window) * k_bin_m;
        }
    }
}

// Votes, at one heading, for the robot's distance to the left / bottom walls: every point that could lie on a
// wall votes for the robot centre's offset from that wall, counted as distinct 5 cm stretches along the wall, so a
// long wall outvotes a cube face (short, or crossing the wall direction). The far walls (shifted by the field
// size) only help choose the heading: the LiDAR range scale is not trusted to a few % (2 % of 1.1 m is 2 cm), so
// offsets come from the near walls.
offsets score_heading(const float* x, const float* y, size_t n, float angle, const corner_fit_params& p) {
    uint64_t hxn[k_bins] = {};
    uint64_t hxf[k_bins] = {};
    uint64_t hyn[k_bins] = {};
    uint64_t hyf[k_bins] = {};
    const float c = std::cos(angle);
    const float s = std::sin(angle);
    const float reach = p.square_m + 0.02f;
    const float span = k_bins * k_bin_m;
    for (size_t i = 0u; i < n; ++i) {
        const float qx = c * x[i] - s * y[i];  // the point relative to the robot, Trial 1 axes
        const float qy = s * x[i] + c * y[i];
        // Left wall (x = 0): qx = -px; the point lies above the bottom wall: qy > -py >= -reach.
        const bool near = x[i] * x[i] + y[i] * y[i] <= p.near_range_m * p.near_range_m;
        if (qy > -reach && qy < p.field_length_m) {
            const uint64_t bit = along_bit(qy);
            const float u = -qx;
            if (near && u >= 0.0f && u < span) hxn[static_cast<int>(u / k_bin_m)] |= bit;
            const float v = p.field_width_m - qx;  // right wall (x = width): qx = width - px
            if (v >= 0.0f && v < span) hxf[static_cast<int>(v / k_bin_m)] |= bit;
        }
        if (qx > -reach && qx < p.field_width_m) {
            const uint64_t bit = along_bit(qx);
            const float u = -qy;
            if (near && u >= 0.0f && u < span) hyn[static_cast<int>(u / k_bin_m)] |= bit;
            const float v = p.field_length_m - qy;
            if (v >= 0.0f && v < span) hyf[static_cast<int>(v / k_bin_m)] |= bit;
        }
    }
    const int lo = static_cast<int>(p.min_centre_m / k_bin_m);
    const int hi = static_cast<int>((p.square_m - p.min_centre_m) / k_bin_m);
    int vxn = 0;
    int vxf = 0;
    int vyn = 0;
    int vyf = 0;
    float axn = 0.0f;
    float axf = 0.0f;
    float ayn = 0.0f;
    float ayf = 0.0f;
    peak(hxn, lo, hi, vxn, axn);
    peak(hxf, 0, k_bins, vxf, axf);  // range scale: the far wall's offset may sit a few cm off
    peak(hyn, lo, hi, vyn, ayn);
    peak(hyf, 0, k_bins, vyf, ayf);
    offsets o{};
    // Both directions must be explained: the product rewards a heading that fits both, not one wall twice.
    o.score = (static_cast<float>(vxn) + 0.5f * static_cast<float>(vxf)) *
              (static_cast<float>(vyn) + 0.5f * static_cast<float>(vyf));
    o.px = axn;
    o.py = ayn;
    o.rx = (vxf > 0) ? axf : -1.0f;
    o.ty = (vyf > 0) ? ayf : -1.0f;
    return o;
}

}  // namespace

corner_fit_result fit_start_corner(const float* x_m, const float* y_m, size_t n, const corner_fit_params& p) noexcept {
    corner_fit_result r{};
    if (x_m == nullptr || y_m == nullptr || n == 0u) {
        return r;
    }
    // Keep only points in range (the caller's buffer is not changed: count them here).
    size_t used = 0u;
    for (size_t i = 0u; i < n; ++i) {
        const float d = std::hypot(x_m[i], y_m[i]);
        if (std::isfinite(d) && d <= p.max_range_m) ++used;
    }
    r.points = static_cast<uint16_t>((used > 65535u) ? 65535u : used);

    // Coarse: every degree.
    float best_score = 0.0f;
    float best_angle = 0.0f;
    static float s_score[360];
    for (int d = 0; d < 360; ++d) {
        const float a = static_cast<float>(d) * core::k_deg_to_rad;
        s_score[d] = score_heading(x_m, y_m, n, a, p).score;
        if (s_score[d] > best_score) {
            best_score = s_score[d];
            best_angle = a;
        }
    }
    if (best_score <= 0.0f) {
        return r;
    }
    float runner = 0.0f;
    for (int d = 0; d < 360; ++d) {
        const float a = static_cast<float>(d) * core::k_deg_to_rad;
        if (std::fabs(core::wrap_angle_rad(a - best_angle)) >= 10.0f * core::k_deg_to_rad && s_score[d] > runner) {
            runner = s_score[d];
        }
    }
    r.runner_up = runner / best_score;

    // Fine: +-1 deg in 0.1 deg.
    offsets best = score_heading(x_m, y_m, n, best_angle, p);
    for (int k = -10; k <= 10; ++k) {
        const float a = best_angle + static_cast<float>(k) * 0.1f * core::k_deg_to_rad;
        const offsets o = score_heading(x_m, y_m, n, a, p);
        if (o.score > best.score) {
            best = o;
            best_angle = a;
        }
    }

    // Least squares on the inliers, unknowns [small heading change d, px, py, er, et]:
    //   left:  qx - d*qy + px = 0            right: qx - d*qy + px - W + er = 0
    //   bottom: qy + d*qx + py = 0           top:   qy + d*qx + py - L + et = 0
    // The far walls get their own free offsets er, et (the range scale is not trusted), so they add only their
    // direction, which the range scale does not change: long and straight, they fix the heading best.
    float angle = best_angle;
    float px = best.px;
    float py = best.py;
    float er = (best.rx >= 0.0f) ? best.rx - px : 0.0f;  // the right wall at qx = W - rx
    float et = (best.ty >= 0.0f) ? best.ty - py : 0.0f;
    for (int it = 0; it < 4; ++it) {
        double a[5][6] = {};  // normal equations [d px py er et | rhs]
        uint32_t nl = 0u;
        uint32_t nb = 0u;
        uint32_t nr = 0u;
        uint32_t nt = 0u;
        double ss = 0.0;
        uint64_t l_mask = 0ull;
        uint64_t b_mask = 0ull;
        const float c = std::cos(angle);
        const float s = std::sin(angle);
        const float far_band = (it == 0) ? 3.0f * p.band_m : p.band_m;
        for (size_t i = 0u; i < n; ++i) {
            const float range = std::hypot(x_m[i], y_m[i]);
            if (range > p.max_range_m) continue;
            const bool near = range <= p.near_range_m;
            const float qx = c * x_m[i] - s * y_m[i];
            const float qy = s * x_m[i] + c * y_m[i];
            const float ax = qx + px;  // Trial 1 coordinates
            const float ay = qy + py;
            double j[5] = {0.0, 0.0, 0.0, 0.0, 0.0};
            double res = 0.0;
            const bool in_y = ay > -p.band_m && ay < p.field_length_m + p.band_m;
            const bool in_x = ax > -p.band_m && ax < p.field_width_m + p.band_m;
            const float dl = in_y ? std::fabs(ax) : 1e9f;
            const float db = in_x ? std::fabs(ay) : 1e9f;
            if (dl < 2.0f * p.band_m && db < 2.0f * p.band_m) continue;  // the corner: could be either wall
            if (near && dl < p.band_m) {
                j[0] = -qy; j[1] = 1.0; res = -(qx + px); ++nl;
                l_mask |= along_bit(ay);
            } else if (near && db < p.band_m) {
                j[0] = qx; j[2] = 1.0; res = -(qy + py); ++nb;
                b_mask |= along_bit(ax);
            } else if (in_y && std::fabs(ax - p.field_width_m + er) < far_band) {
                j[0] = -qy; j[1] = 1.0; j[3] = 1.0; res = -(qx + px - p.field_width_m + er); ++nr;
            } else if (in_x && std::fabs(ay - p.field_length_m + et) < far_band) {
                j[0] = qx; j[2] = 1.0; j[4] = 1.0; res = -(qy + py - p.field_length_m + et); ++nt;
            } else {
                continue;
            }
            ss += res * res;
            for (int u = 0; u < 5; ++u) {
                for (int v = 0; v < 5; ++v) a[u][v] += j[u] * j[v];
                a[u][5] += j[u] * res;
            }
        }
        r.n_left = static_cast<uint16_t>(nl);
        r.n_bottom = static_cast<uint16_t>(nb);
        r.n_right = static_cast<uint16_t>(nr);
        r.n_top = static_cast<uint16_t>(nt);
        const uint32_t total = nl + nb + nr + nt;
        r.rms_m = (total > 0u) ? static_cast<float>(std::sqrt(ss / total)) : 0.0f;
        r.stretches_left = static_cast<uint8_t>(longest_run(l_mask));
        r.stretches_bottom = static_cast<uint8_t>(longest_run(b_mask));
        if (total < 6u) break;
        // A weak pull to the current values keeps the system solvable when a wall has no points.
        for (int u = 1; u < 5; ++u) a[u][u] += 1e-3;
        for (int col = 0; col < 5; ++col) {
            for (int row = col + 1; row < 5; ++row) {
                const double f = a[row][col] / a[col][col];
                for (int k = col; k < 6; ++k) a[row][k] -= f * a[col][k];
            }
        }
        double sol[5] = {};
        bool solved = true;
        for (int row = 4; row >= 0; --row) {
            if (std::fabs(a[row][row]) < 1e-12) {
                solved = false;
                break;
            }
            double v = a[row][5];
            for (int k = row + 1; k < 5; ++k) v -= a[row][k] * sol[k];
            sol[row] = v / a[row][row];
        }
        if (!solved) break;
        angle += static_cast<float>(sol[0]);
        px += static_cast<float>(sol[1]);
        py += static_cast<float>(sol[2]);
        er += static_cast<float>(sol[3]);
        et += static_cast<float>(sol[4]);
    }

    r.x_m = px;
    r.y_m = py;
    r.angle_rad = core::wrap_angle_rad(angle);
    r.heading_ok = r.runner_up < 0.85f;
    r.near_ok = r.n_left >= p.min_near_points && r.n_bottom >= p.min_near_points &&
                r.stretches_left >= p.min_near_stretches && r.stretches_bottom >= p.min_near_stretches && px > 0.0f &&
                py > 0.0f && px < p.square_m && py < p.square_m;
    r.ok = r.heading_ok && r.near_ok;
    return r;
}

float predict_start_sonar(float x_m, float y_m, float angle_rad, uint8_t sonar_id, float half_beam_rad) noexcept {
    if (sonar_id >= config::geometry::sonar_count) {
        return NAN;
    }
    const auto& sp = config::geometry::sonar_poses[sonar_id];
    const float c = std::cos(angle_rad);
    const float s = std::sin(angle_rad);
    const float sx = x_m + c * sp.x_m - s * sp.y_m;
    const float sy = y_m + s * sp.x_m + c * sp.y_m;
    const float axis = angle_rad + sp.yaw_rad;
    float best = NAN;
    // Left wall: nearest direction -x (pi), distance sx. Bottom wall: direction -y (-pi/2), distance sy.
    const float walls[2][2] = {{sx, core::k_pi}, {sy, -core::k_half_pi}};
    for (const auto& w : walls) {
        if (w[0] <= 0.0f) continue;
        const float off = std::fabs(core::wrap_angle_rad(w[1] - axis));
        float d = NAN;
        if (off <= half_beam_rad) {
            d = w[0];
        } else if (off - half_beam_rad < 1.4f) {  // the beam's edge ray reaches the wall
            d = w[0] / std::cos(off - half_beam_rad);
        }
        if (std::isfinite(d) && (!std::isfinite(best) || d < best)) best = d;
    }
    if (!std::isfinite(best) || best > config::tuning::sonar_start_fix_max_m || best < config::tuning::sonar_min_range_m) {
        return NAN;
    }
    return best;
}

namespace {

// What a sonar may read in the START square when its half beam is somewhere in [hb_lo, hb_hi]: an echo in [lo, hi]
// (if `echo`), or silence (if `silent`: out of range, or in the blind zone, where the HC-SR04 gives no echo). A wall
// whose normal is inside the beam gives its distance whatever the width; one off to the side echoes from the beam's
// edge, so that range depends on the width.
struct sonar_expect {
    bool echo;
    bool silent;
    float lo;
    float hi;
};

sonar_expect predict_interval(float x_m, float y_m, float angle_rad, uint8_t id, float hb_lo, float hb_hi,
                              bool left_only) {
    const auto& sp = config::geometry::sonar_poses[id];
    const float c = std::cos(angle_rad);
    const float s = std::sin(angle_rad);
    const float sx = x_m + c * sp.x_m - s * sp.y_m;
    const float sy = y_m + s * sp.x_m + c * sp.y_m;
    const float axis = angle_rad + sp.yaw_rad;
    constexpr float k_inf = 1e9f;
    float lo = k_inf;  // nearest echo with the widest beam
    float hi = k_inf;  // ... with the narrowest
    const float walls[2][2] = {{sx, core::k_pi}, {sy, -core::k_half_pi}};
    for (int w = 0; w < (left_only ? 1 : 2); ++w) {
        const float d = walls[w][0];
        if (d <= 0.0f) continue;
        const float off = std::fabs(core::wrap_angle_rad(walls[w][1] - axis));
        auto at = [&](float hb) {
            if (off <= hb) return d;
            return (off - hb < 1.4f) ? d / std::cos(off - hb) : k_inf;
        };
        lo = std::fmin(lo, at(hb_hi));
        hi = std::fmin(hi, at(hb_lo));
    }
    const float r_min = config::tuning::sonar_min_range_m;
    const float r_max = config::tuning::sonar_start_fix_max_m;
    sonar_expect e{};
    // The reading lies between lo and hi; parts of that interval outside [r_min, r_max] read as silence.
    e.silent = lo < r_min || hi > r_max;
    e.lo = std::fmax(lo, r_min);
    e.hi = std::fmin(hi, r_max);
    e.echo = e.lo <= e.hi;
    return e;
}

float echo_error(float meas, const sonar_expect& x, float clip) {
    // No echo says little (pings get lost, soft surfaces): it never counts against a pose. An echo must fit.
    if (!std::isfinite(meas)) return 0.0f;
    if (!x.echo) return clip;
    const float e = std::fmax(0.0f, std::fmax(x.lo - meas, meas - x.hi));
    return std::fmin(e, clip);
}

}  // namespace

sonar_fix fit_start_sonars(float angle_rad, const float* ranges_m, const corner_fit_params& p, float half_beam_lo_rad,
                           float half_beam_hi_rad) noexcept {
    sonar_fix out{};
    if (ranges_m == nullptr) return out;
    constexpr float k_step = 0.002f;
    constexpr float k_clip = 0.03f;           // one sensor's miss costs at most this (a cube, a ghost echo)
    constexpr float k_min_margin_m = 0.012f;  // any other pose must miss by at least this (one echo's worth)
    constexpr float k_agree_m = 0.015f;
    float meas[config::geometry::sonar_count];
    for (uint8_t i = 0u; i < config::geometry::sonar_count; ++i) {
        meas[i] = (ranges_m[i] >= config::tuning::sonar_min_range_m) ? ranges_m[i] : NAN;
    }
    ranges_m = meas;
    auto cost_at = [&](float x, float y) {
        float cost = 0.0f;
        for (uint8_t i = 0u; i < config::geometry::sonar_count; ++i) {
            const float e = echo_error(
                ranges_m[i], predict_interval(x, y, angle_rad, i, half_beam_lo_rad, half_beam_hi_rad, false), k_clip);
            cost += e * e;
        }
        return cost;
    };
    float best_cost = 1e9f;
    for (float x = p.min_centre_m; x <= p.square_m - p.min_centre_m; x += k_step) {
        for (float y = p.min_centre_m; y <= p.square_m - p.min_centre_m; y += k_step) {
            const float cost = cost_at(x, y);
            if (cost < best_cost) {
                best_cost = cost;
                out.x_m = x;
                out.y_m = y;
            }
        }
    }
    // Is the fix unique? The best cost anywhere 1.5 cm or more away from it: an unobserved direction (every echo
    // from one wall), a mirror solution or the unknown beam width leave others about as good.
    float other_cost = 1e9f;
    for (float x = p.min_centre_m; x <= p.square_m - p.min_centre_m; x += k_step) {
        for (float y = p.min_centre_m; y <= p.square_m - p.min_centre_m; y += k_step) {
            if (std::fabs(x - out.x_m) < 0.015f && std::fabs(y - out.y_m) < 0.015f) continue;
            other_cost = std::fmin(other_cost, cost_at(x, y));
        }
    }
    out.margin_m = std::sqrt(std::fmax(other_cost - best_cost, 0.0f));
    // Which echoes agree, and on which wall they landed.
    double ss = 0.0;
    for (uint8_t i = 0u; i < config::geometry::sonar_count; ++i) {
        if (!std::isfinite(ranges_m[i])) continue;
        const sonar_expect both =
            predict_interval(out.x_m, out.y_m, angle_rad, i, half_beam_lo_rad, half_beam_hi_rad, false);
        const float e = echo_error(ranges_m[i], both, 1.0f);
        if (e > k_agree_m) continue;
        ++out.used;
        ss += static_cast<double>(e) * e;
        // The wall it saw: with only the left wall, is it still explained the same way?
        const sonar_expect left =
            predict_interval(out.x_m, out.y_m, angle_rad, i, half_beam_lo_rad, half_beam_hi_rad, true);
        if (left.echo && left.lo == both.lo && left.hi == both.hi) {
            ++out.on_left;
        } else {
            ++out.on_bottom;
        }
    }
    out.rms_m = (out.used > 0u) ? static_cast<float>(std::sqrt(ss / out.used)) : 0.0f;
    out.ok = out.on_left >= 1u && out.on_bottom >= 1u && out.margin_m >= k_min_margin_m;
    return out;
}

}  // namespace perabot::perception
