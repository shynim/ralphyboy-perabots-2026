#include "path_follower.h"

#include <cmath>

#include "units.h"

namespace perabot::control {

void path_follower::set_params(float lookahead_m,
                               float goal_tolerance_m,
                               float max_omega_radps) noexcept {
    lookahead_m_ = core::clamp_float(lookahead_m, k_min_lookahead_m, k_max_lookahead_m);
    goal_tolerance_m_ = (goal_tolerance_m > 0.01f) ? goal_tolerance_m : k_goal_tolerance_m;
    max_omega_radps_ = (max_omega_radps > 0.1f) ? max_omega_radps : k_max_omega_radps;
}

pursuit_output path_follower::compute_pursuit_target(const core::pose& current_pose,
                                                     const float* path_x_m,
                                                     const float* path_y_m,
                                                     size_t path_len,
                                                     float cruise_speed_mps) const noexcept {
    return compute_pursuit_target(current_pose, path_x_m, path_y_m, path_len,
                                  lookahead_m_, cruise_speed_mps);
}

pursuit_output path_follower::compute_pursuit_target(const core::pose& current_pose,
                                                     const float* path_x_m,
                                                     const float* path_y_m,
                                                     size_t path_len,
                                                     float lookahead_m,
                                                     float cruise_speed_mps) const noexcept {
    pursuit_output out{};
    out.valid = false;
    out.goal_reached = false;
    out.target_x_m = current_pose.x_m;
    out.target_y_m = current_pose.y_m;
    out.vx_mps = 0.0f;
    out.omega_radps = 0.0f;
    out.curvature_inv_m = 0.0f;

    if (path_x_m == nullptr || path_y_m == nullptr || path_len == 0u) {
        return out;
    }

    const float ld = core::clamp_float(lookahead_m, k_min_lookahead_m, k_max_lookahead_m);
    const float goal_x = path_x_m[path_len - 1u];
    const float goal_y = path_y_m[path_len - 1u];
    const float dx_goal = goal_x - current_pose.x_m;
    const float dy_goal = goal_y - current_pose.y_m;
    const float dist_to_goal = std::sqrt(dx_goal * dx_goal + dy_goal * dy_goal);

    out.valid = true;
    out.target_x_m = goal_x;
    out.target_y_m = goal_y;

    if (dist_to_goal <= goal_tolerance_m_) {
        out.goal_reached = true;
        out.vx_mps = 0.0f;
        out.omega_radps = 0.0f;
        out.curvature_inv_m = 0.0f;
        return out;
    }

    size_t closest_idx = 0u;
    float best_d2 = 1e30f;
    for (size_t i = 0u; i < path_len; ++i) {
        const float px = path_x_m[i] - current_pose.x_m;
        const float py = path_y_m[i] - current_pose.y_m;
        const float d2 = px * px + py * py;
        if (d2 <= best_d2) {
            best_d2 = d2;
            closest_idx = i;
        }
    }

    float chosen_x = goal_x;
    float chosen_y = goal_y;

    for (size_t i = closest_idx; i + 1u < path_len; ++i) {
        const float ax = path_x_m[i];
        const float ay = path_y_m[i];
        const float bx = path_x_m[i + 1u];
        const float by = path_y_m[i + 1u];

        const float seg_dx = bx - ax;
        const float seg_dy = by - ay;
        const float seg_len = std::sqrt(seg_dx * seg_dx + seg_dy * seg_dy);

        const float fx = ax - current_pose.x_m;
        const float fy = ay - current_pose.y_m;
        const float dist_a = std::sqrt(fx * fx + fy * fy);

        const float gx = bx - current_pose.x_m;
        const float gy = by - current_pose.y_m;
        const float dist_b = std::sqrt(gx * gx + gy * gy);

        if (dist_b >= ld && seg_len > 1e-6f) {
            float t_lo = 0.0f;
            float t_hi = 1.0f;
            for (int iter = 0; iter < 12; ++iter) {
                const float t_mid = 0.5f * (t_lo + t_hi);
                const float cand_x = ax + t_mid * seg_dx;
                const float cand_y = ay + t_mid * seg_dy;
                const float cdx = cand_x - current_pose.x_m;
                const float cdy = cand_y - current_pose.y_m;
                const float c_dist = std::sqrt(cdx * cdx + cdy * cdy);
                if (c_dist < ld) {
                    t_lo = t_mid;
                } else {
                    t_hi = t_mid;
                }
            }
            const float t_best = 0.5f * (t_lo + t_hi);
            chosen_x = ax + t_best * seg_dx;
            chosen_y = ay + t_best * seg_dy;
            break;
        }

        if (dist_a >= ld) {
            chosen_x = ax;
            chosen_y = ay;
            break;
        }
    }

    const float tx = chosen_x - current_pose.x_m;
    const float ty = chosen_y - current_pose.y_m;
    const float actual_ld = std::sqrt(tx * tx + ty * ty);
    if (actual_ld < 1e-5f) {
        out.goal_reached = true;
        return out;
    }

    const float world_bearing = std::atan2(ty, tx);
    const float alpha = core::wrap_angle_rad(world_bearing - current_pose.angle_rad);

    const float curvature = (2.0f * std::sin(alpha)) / actual_ld;
    const float safe_speed = (cruise_speed_mps > 0.0f) ? cruise_speed_mps : 0.0f;

    const float turn_scale = core::clamp_float(1.0f - 0.5f * (std::fabs(alpha) / core::k_pi),
                                               0.35f, 1.0f);
    const float vx = safe_speed * turn_scale;
    const float omega = core::clamp_float(vx * curvature, -max_omega_radps_, max_omega_radps_);

    out.target_x_m = chosen_x;
    out.target_y_m = chosen_y;
    out.vx_mps = vx;
    out.omega_radps = omega;
    out.curvature_inv_m = curvature;
    return out;
}

// ---------------------------------------------------------------- step 5 tracker

namespace {
constexpr float k_in_place_enter_rad = 0.7854f;  // 45 deg off the nose: turn on the spot first
constexpr float k_in_place_exit_rad = 0.0524f;   // 3 deg: then pursue (omega = v x curvature is small there)
constexpr float k_in_place_gain_per_s = 4.0f;
constexpr float k_window_extra_m = 0.10f;        // forward search window = lookahead_max + this
}  // namespace

bool path_follower::copy_path(const float* path_x_m, const float* path_y_m, size_t path_len) noexcept {
    if (path_x_m == nullptr || path_y_m == nullptr || path_len == 0u || path_len > k_track_capacity) {
        n_ = 0u;
        return false;
    }
    // Drop repeated points (zero-length segments) so every segment has a direction.
    n_ = 0u;
    for (size_t i = 0u; i < path_len; ++i) {
        if (n_ > 0u) {
            const float dx = path_x_m[i] - px_[n_ - 1u];
            const float dy = path_y_m[i] - py_[n_ - 1u];
            if (dx * dx + dy * dy < 1e-8f) {
                continue;
            }
        }
        px_[n_] = path_x_m[i];
        py_[n_] = path_y_m[i];
        s_[n_] = (n_ == 0u) ? 0.0f
                            : s_[n_ - 1u] + std::sqrt((px_[n_] - px_[n_ - 1u]) * (px_[n_] - px_[n_ - 1u]) +
                                                      (py_[n_] - py_[n_ - 1u]) * (py_[n_] - py_[n_ - 1u]));
        ++n_;
    }
    return true;
}

bool path_follower::set_path(const float* path_x_m, const float* path_y_m, size_t path_len,
                             const path_track_params& params) noexcept {
    tp_ = params;
    tp_.lookahead_min_m = core::clamp_float(tp_.lookahead_min_m, 0.02f, 0.30f);
    tp_.lookahead_max_m = core::clamp_float(tp_.lookahead_max_m, tp_.lookahead_min_m, 0.30f);
    tp_.accel_mps2 = (tp_.accel_mps2 > 0.01f) ? tp_.accel_mps2 : 0.5f;
    tp_.max_omega_radps = (tp_.max_omega_radps > 0.1f) ? tp_.max_omega_radps : k_max_omega_radps;
    tp_.goal_gain_per_s = (tp_.goal_gain_per_s > 0.1f) ? tp_.goal_gain_per_s : 4.0f;
    tp_.goal_tol_m = (tp_.goal_tol_m > 0.0005f) ? tp_.goal_tol_m : 0.003f;
    tp_.sharp_corner_rad = (tp_.sharp_corner_rad > 0.05f) ? tp_.sharp_corner_rad : 0.5236f;
    tp_.angular_accel_radps2 = (tp_.angular_accel_radps2 > 0.1f) ? tp_.angular_accel_radps2 : 6.0f;
    omega_prev_radps_ = 0.0f;
    have_proj_ = false;
    in_place_ = false;
    s_proj_m_ = 0.0f;
    if (!copy_path(path_x_m, path_y_m, path_len)) {
        return false;
    }
    precompute_caps();
    return true;
}

bool path_follower::replace_path(const float* path_x_m, const float* path_y_m, size_t path_len) noexcept {
    have_proj_ = false;  // a new path: find the robot on it again (whole path)
    s_proj_m_ = 0.0f;
    if (!copy_path(path_x_m, path_y_m, path_len)) {
        return false;
    }
    precompute_caps();
    return true;
}

size_t path_follower::segment_of(float s_m) const noexcept {
    // Segment j covers [s_[j], s_[j+1]); clamped to the first / last segment.
    if (n_ < 2u) {
        return 0u;
    }
    size_t lo = 0u;
    size_t hi = n_ - 1u;  // s_[hi] is the end
    while (hi - lo > 1u) {
        const size_t mid = (lo + hi) / 2u;
        if (s_[mid] <= s_m) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return lo;
}

void path_follower::point_at(float s_m, float& x_m, float& y_m) const noexcept {
    if (n_ == 1u) {
        x_m = px_[0];
        y_m = py_[0];
        return;
    }
    const size_t j = segment_of(s_m);
    const float len = s_[j + 1u] - s_[j];
    const float t = (s_m - s_[j]) / len;  // > 1 past the end: extends the last segment
    const float tc = (j + 2u < n_) ? core::clamp_float(t, 0.0f, 1.0f) : ((t < 0.0f) ? 0.0f : t);
    x_m = px_[j] + tc * (px_[j + 1u] - px_[j]);
    y_m = py_[j] + tc * (py_[j + 1u] - py_[j]);
}

void path_follower::precompute_caps() noexcept {
    // Turn at each inner point from the chord angle over +-lookahead_min (what pursuit will actually drive
    // there: curvature ~ 2 sin(turn/2) / lookahead). This smooths a grid staircase into its diagonal.
    const float c = tp_.lookahead_min_m;
    for (size_t i = 0u; i < n_; ++i) {
        turn_[i] = 0.0f;
        if (i == 0u || i + 1u >= n_) {
            continue;
        }
        float ax = 0.0f;
        float ay = 0.0f;
        float bx = 0.0f;
        float by = 0.0f;
        point_at(std::fmax(s_[i] - c, 0.0f), ax, ay);
        point_at(std::fmin(s_[i] + c, s_[n_ - 1u]), bx, by);
        const float h1 = std::atan2(py_[i] - ay, px_[i] - ax);
        const float h2 = std::atan2(by - py_[i], bx - px_[i]);
        turn_[i] = std::fabs(core::wrap_angle_rad(h2 - h1));
    }
    for (size_t i = 0u; i < n_; ++i) {
        vcap_[i] = tp_.max_speed_mps;
        sharp_[i] = false;
        if (i == 0u || i + 1u >= n_) {
            continue;
        }
        // Sharp: over the threshold, a full chord on both sides (the first / last grid steps are not corners)
        // and the largest turn within +-c, so a corner cut into stair steps is one stop, not three.
        bool peak = (s_[i] - c >= 0.0f) && (s_[i] + c <= s_[n_ - 1u]) && (turn_[i] > tp_.sharp_corner_rad);
        for (size_t k = i; peak && k-- > 0u && s_[i] - s_[k] <= c;) {
            peak = turn_[k] < turn_[i];
        }
        for (size_t k = i + 1u; peak && k < n_ && s_[k] - s_[i] <= c; ++k) {
            peak = turn_[k] <= turn_[i];
        }
        if (peak) {
            sharp_[i] = true;  // stop on it and turn on the spot
            vcap_[i] = 0.0f;
            continue;
        }
        const float chord = std::fmax(std::fmin(s_[i] - std::fmax(s_[i] - c, 0.0f),
                                                std::fmin(s_[i] + c, s_[n_ - 1u]) - s_[i]),
                                      0.01f);
        const float kappa = 2.0f * std::sin(0.5f * std::fmin(turn_[i], tp_.sharp_corner_rad)) / chord;
        if (kappa > 1e-3f) {
            float v = tp_.max_omega_radps / kappa;
            if (tp_.max_lat_accel_mps2 > 0.0f) {
                v = std::fmin(v, std::sqrt(tp_.max_lat_accel_mps2 / kappa));
            }
            vcap_[i] = std::fmin(vcap_[i], v);
        }
    }
    // Pursuit starts the turn when the carrot reaches the corner, one lookahead early, so the speed must be
    // down to the corner's cap there already (else it rounds the corner at speed with a long lookahead).
    for (size_t i = 0u; i < n_; ++i) {
        const float frac = (tp_.max_speed_mps > 1e-3f) ? core::clamp_float(vcap_[i] / tp_.max_speed_mps, 0.0f, 1.0f)
                                                       : 0.0f;
        const float lead = (vcap_[i] < tp_.max_speed_mps && !sharp_[i])
                               ? tp_.lookahead_min_m + (tp_.lookahead_max_m - tp_.lookahead_min_m) * frac
                               : 0.0f;
        brake_s_[i] = s_[i] - lead;
    }
    // Braking pass: each cap also allows stopping down to every later cap at accel_mps2.
    for (size_t i = n_; i-- > 1u;) {
        const float ds = std::fmax(brake_s_[i] - brake_s_[i - 1u], 0.0f);
        vcap_[i - 1u] = std::fmin(vcap_[i - 1u], std::sqrt(vcap_[i] * vcap_[i] + 2.0f * tp_.accel_mps2 * ds));
    }
}

void path_follower::project(const core::pose& p, bool whole_path, float& s_found_m, float& cross_m) const noexcept {
    s_found_m = 0.0f;
    cross_m = 0.0f;
    if (n_ == 1u) {
        return;
    }
    const size_t j0 = whole_path ? 0u : segment_of(s_proj_m_);
    const float s_stop = whole_path ? 1e30f : s_proj_m_ + tp_.lookahead_max_m + k_window_extra_m;
    float best_d2 = 1e30f;
    for (size_t j = j0; j + 1u < n_ && s_[j] <= s_stop; ++j) {
        const float sx = px_[j + 1u] - px_[j];
        const float sy = py_[j + 1u] - py_[j];
        const float len = s_[j + 1u] - s_[j];
        const float rx = p.x_m - px_[j];
        const float ry = p.y_m - py_[j];
        float t = (rx * sx + ry * sy) / (len * len);
        const bool last = (j + 2u >= n_);
        t = last ? std::fmax(t, 0.0f) : core::clamp_float(t, 0.0f, 1.0f);  // past the end: on the extension
        const float qx = px_[j] + t * sx - p.x_m;
        const float qy = py_[j] + t * sy - p.y_m;
        const float d2 = qx * qx + qy * qy;
        if (d2 < best_d2 - 1e-10f) {
            best_d2 = d2;
            s_found_m = s_[j] + t * len;
            cross_m = (sx * ry - sy * rx) / len;  // + = left of the segment direction
        }
    }
}

path_track_output path_follower::track(const core::pose& current_pose, float current_vx_mps, float dt_s) noexcept {
    path_track_output out{};
    out.limit = path_limit::cruise;
    if (n_ == 0u) {
        return out;
    }
    out.valid = true;
    const float safe_dt = (dt_s > 0.0f && std::isfinite(dt_s)) ? dt_s : 0.005f;
    const float total = s_[n_ - 1u];

    float s_found = 0.0f;
    float cross = 0.0f;
    project(current_pose, !have_proj_, s_found, cross);
    s_proj_m_ = have_proj_ ? std::fmax(s_proj_m_, s_found) : s_found;
    have_proj_ = true;
    out.cross_track_m = cross;

    // The next sharp corner ahead; once the robot is on it, count it as passed (the carrot then moves onto the
    // next segment and the turn-in-place below takes over).
    size_t sharp_k = 0u;
    for (size_t k = (n_ >= 2u) ? segment_of(s_proj_m_) + 1u : n_; k + 1u < n_; ++k) {
        if (!sharp_[k] || s_[k] < s_proj_m_) {
            continue;
        }
        if (s_[k] - s_proj_m_ <= tp_.goal_tol_m) {
            s_proj_m_ = s_[k];
            in_place_ = true;  // on the corner: turn to the next segment before moving on
            continue;
        }
        sharp_k = k;
        break;
    }

    const float gx = px_[n_ - 1u] - current_pose.x_m;
    const float gy = py_[n_ - 1u] - current_pose.y_m;
    const float goal_dist = std::sqrt(gx * gx + gy * gy);
    const float remaining = (n_ == 1u) ? goal_dist : std::fmax(total - s_proj_m_, 0.0f);
    out.remaining_m = remaining;
    if (remaining <= tp_.goal_tol_m || goal_dist <= tp_.goal_tol_m) {
        out.done = true;
        out.carrot_x_m = px_[n_ - 1u];
        out.carrot_y_m = py_[n_ - 1u];
        out.limit = path_limit::goal;
        return out;
    }

    // Carrot: lookahead along the path (arc length), growing with speed; past the goal it runs on along the
    // last segment so the steering stays calm while the goal limit brings the speed down.
    const float v_now = std::fabs(current_vx_mps);
    const float frac = (tp_.max_speed_mps > 1e-3f) ? core::clamp_float(v_now / tp_.max_speed_mps, 0.0f, 1.0f) : 0.0f;
    const float ld = tp_.lookahead_min_m + (tp_.lookahead_max_m - tp_.lookahead_min_m) * frac;
    float cx = 0.0f;
    float cy = 0.0f;
    if (n_ == 1u) {
        cx = px_[0];
        cy = py_[0];
    } else if (sharp_k > 0u && s_proj_m_ + ld > s_[sharp_k]) {
        // Carrot held on the incoming line (past the corner point) so the robot drives straight onto the corner.
        // Incoming direction = chord over lookahead_min (a stair step's own direction would be 45 deg off).
        const float over = s_proj_m_ + ld - s_[sharp_k];
        float ax = 0.0f;
        float ay = 0.0f;
        point_at(std::fmax(s_[sharp_k] - tp_.lookahead_min_m, 0.0f), ax, ay);
        const float len = std::fmax(std::hypot(px_[sharp_k] - ax, py_[sharp_k] - ay), 1e-4f);
        cx = px_[sharp_k] + over * (px_[sharp_k] - ax) / len;
        cy = py_[sharp_k] + over * (py_[sharp_k] - ay) / len;
    } else {
        point_at(s_proj_m_ + ld, cx, cy);
    }
    out.lookahead_m = ld;
    out.carrot_x_m = cx;
    out.carrot_y_m = cy;
    const float tx = cx - current_pose.x_m;
    const float ty = cy - current_pose.y_m;
    const float dist_c = std::fmax(std::sqrt(tx * tx + ty * ty), 1e-4f);
    const float alpha = core::wrap_angle_rad(std::atan2(ty, tx) - current_pose.angle_rad);
    const float kappa = 2.0f * std::sin(alpha) / dist_c;
    out.curvature_inv_m = kappa;

    // Path well off the nose: turn on the spot, then pursue.
    if (std::fabs(alpha) > k_in_place_enter_rad) {
        in_place_ = true;
    } else if (std::fabs(alpha) < k_in_place_exit_rad) {
        in_place_ = false;
    }
    if (in_place_) {
        // Brake any forward speed (a replan can do this while moving), ramp the turn rate up at
        // angular_accel and down as sqrt(2 a angle) so it arrives without overshoot.
        out.vx_mps = std::fmax(v_now - tp_.accel_mps2 * safe_dt, 0.0f);
        const float a_abs = std::fabs(alpha);
        const float w_mag = std::fmin(std::fmin(k_in_place_gain_per_s * a_abs,
                                                std::sqrt(2.0f * tp_.angular_accel_radps2 * a_abs)),
                                      tp_.max_omega_radps);
        const float w_want = (alpha >= 0.0f) ? w_mag : -w_mag;
        const float dw = tp_.angular_accel_radps2 * safe_dt;
        out.omega_radps = core::clamp_float(w_want, omega_prev_radps_ - dw, omega_prev_radps_ + dw);
        omega_prev_radps_ = out.omega_radps;
        out.speed_limit_mps = 0.0f;
        out.limit = path_limit::turn_in_place;
        return out;
    }

    // Speed: the smallest of the limits, then the accel ramp.
    float v = tp_.max_speed_mps;
    path_limit lim = path_limit::cruise;
    if (n_ >= 2u) {
        const size_t j = segment_of(s_proj_m_);
        if (j + 2u < n_) {  // the next point's cap (mild bends, braking already folded in), braked back to here
            const float ds = std::fmax(brake_s_[j + 1u] - s_proj_m_, 0.0f);
            const float vc = std::sqrt(vcap_[j + 1u] * vcap_[j + 1u] + 2.0f * tp_.accel_mps2 * ds);
            if (vc < v) {
                v = vc;
                lim = path_limit::corner_ahead;
            }
        }
        if (sharp_k > 0u) {  // a sharp corner is a stop: the same final approach as the goal, continuous in s
            const float d = s_[sharp_k] - s_proj_m_;
            const float vs = std::fmin(std::sqrt(2.0f * tp_.accel_mps2 * d), tp_.goal_gain_per_s * d);
            if (vs < v) {
                v = vs;
                lim = path_limit::corner_ahead;
            }
        }
    }
    const float vg = std::fmin(std::sqrt(2.0f * tp_.accel_mps2 * remaining), tp_.goal_gain_per_s * remaining);
    if (vg < v) {
        v = vg;
        lim = path_limit::goal;
    }
    if (std::fabs(kappa) > 1e-3f) {
        float vk = tp_.max_omega_radps / std::fabs(kappa);
        if (tp_.max_lat_accel_mps2 > 0.0f) {
            vk = std::fmin(vk, std::sqrt(tp_.max_lat_accel_mps2 / std::fabs(kappa)));
        }
        if (vk < v) {
            v = vk;
            lim = path_limit::curvature;
        }
    }
    out.speed_limit_mps = v;
    const float va = v_now + tp_.accel_mps2 * safe_dt;
    if (va < v) {
        v = va;
        lim = path_limit::accel;
    }
    out.vx_mps = v;
    out.omega_radps = core::clamp_float(v * kappa, -tp_.max_omega_radps, tp_.max_omega_radps);
    omega_prev_radps_ = out.omega_radps;
    out.limit = lim;
    return out;
}

}  // namespace perabot::control
