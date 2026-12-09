#include "primitives.h"

#include <cmath>

#include "units.h"

namespace perabot::control {

namespace {

float slew_toward(float current, float target, float max_delta) noexcept {
    if (max_delta <= 0.0f) {
        return target;
    }
    const float diff = target - current;
    if (diff > max_delta) {
        return current + max_delta;
    }
    if (diff < -max_delta) {
        return current - max_delta;
    }
    return target;
}

core::wheel_target twist_to_wheels(float vx_mps,
                                   float omega_radps,
                                   float track_width_m,
                                   float max_wheel_mps) noexcept {
    const float half_track = (track_width_m > 1e-4f) ? (0.5f * track_width_m) : 0.061f;
    const float left_raw = vx_mps - omega_radps * half_track;
    const float right_raw = vx_mps + omega_radps * half_track;

    core::wheel_target wt{};
    wt.left_speed_mps = core::clamp_float(left_raw, -max_wheel_mps, max_wheel_mps);
    wt.right_speed_mps = core::clamp_float(right_raw, -max_wheel_mps, max_wheel_mps);
    return wt;
}

}  // namespace

void primitives::set_config(const primitive_config& cfg) noexcept {
    cfg_ = cfg;
    follower_.set_params(cfg_.lookahead_m, cfg_.dist_tolerance_m, cfg_.max_angular_radps);
}

void primitives::start_stop(uint64_t now_us) noexcept {
    kind_ = primitive_kind::stop;
    status_ = primitive_status::completed;
    cur_vx_mps_ = 0.0f;
    cur_omega_radps_ = 0.0f;
    progress_ = 1.0f;
    start_time_us_ = now_us;
    timeout_us_ = 0ULL;
}

void primitives::start_drive_distance(const core::pose& start_pose,
                                    float distance_m,
                                    float speed_mps,
                                    uint64_t now_us,
                                    uint64_t timeout_us) noexcept {
    kind_ = primitive_kind::drive_distance;
    status_ = primitive_status::running;
    start_pose_ = start_pose;
    target_distance_m_ = distance_m;
    const float mag = (std::fabs(speed_mps) > 1e-3f) ? std::fabs(speed_mps) : 0.20f;
    cmd_speed_mps_ = core::clamp_float(mag, 0.02f, cfg_.max_linear_mps);
    profile_.start(distance_m, cmd_speed_mps_, cfg_.linear_accel_mps2);
    start_yaw_rad_ = start_pose.angle_rad;
    ref_yaw_rad_ = start_pose.angle_rad;  // hold the heading it started with (and the line, see step)
    line_offset_m_ = 0.0f;
    t_move_s_ = 0.0f;
    t_after_s_ = 0.0f;
    t_settled_s_ = 0.0f;
    progress_ = 0.0f;
    start_time_us_ = now_us;
    timeout_us_ = (timeout_us > 0ULL) ? timeout_us : cfg_.default_timeout_us;
}

void primitives::start_turn_to(const core::pose& start_pose,
                               float target_yaw_rad,
                               float max_yaw_rate_radps,
                               uint64_t now_us,
                               uint64_t timeout_us) noexcept {
    start_turn_by(start_pose, core::wrap_angle_rad(target_yaw_rad - start_pose.angle_rad), max_yaw_rate_radps, now_us,
                  timeout_us);
}

void primitives::start_turn_by(const core::pose& start_pose,
                               float delta_yaw_rad,
                               float max_yaw_rate_radps,
                               uint64_t now_us,
                               uint64_t timeout_us) noexcept {
    kind_ = primitive_kind::turn_to;
    status_ = primitive_status::running;
    start_pose_ = start_pose;
    target_yaw_rad_ = core::wrap_angle_rad(start_pose.angle_rad + delta_yaw_rad);
    const float mag = (std::fabs(max_yaw_rate_radps) > 1e-3f)
                          ? std::fabs(max_yaw_rate_radps)
                          : 1.20f;
    cmd_yaw_rate_radps_ = core::clamp_float(mag, 0.10f, cfg_.max_angular_radps);
    // The profile runs on the unwrapped angle from the start heading, in the sign given.
    start_yaw_rad_ = start_pose.angle_rad;
    ref_yaw_rad_ = start_pose.angle_rad;
    profile_.start(delta_yaw_rad, cmd_yaw_rate_radps_, cfg_.angular_accel_radps2);
    t_move_s_ = 0.0f;
    t_after_s_ = 0.0f;
    t_settled_s_ = 0.0f;
    progress_ = 0.0f;
    start_time_us_ = now_us;
    timeout_us_ = (timeout_us > 0ULL) ? timeout_us : cfg_.default_timeout_us;
}

void primitives::start_follow_line(const core::pose& start_pose,
                                   float speed_mps,
                                   float max_dist_m,
                                   uint64_t now_us,
                                   uint64_t timeout_us) noexcept {
    kind_ = primitive_kind::follow_line;
    status_ = primitive_status::running;
    start_pose_ = start_pose;
    last_pose_ = start_pose;
    const float mag = (std::fabs(speed_mps) > 1e-3f) ? std::fabs(speed_mps) : 0.15f;
    cmd_speed_mps_ = core::clamp_float(mag, 0.02f, cfg_.max_linear_mps);
    travel_m_ = 0.0f;
    stop_at_m_ = std::fmax(max_dist_m, 0.0f);
    line_valid_ = false;
    line_e_m_ = 0.0f;
    ref_yaw_rad_ = start_pose.angle_rad;  // held until the first good read
    cur_vx_mps_ = 0.0f;
    cur_omega_radps_ = 0.0f;
    t_settled_s_ = 0.0f;
    progress_ = 0.0f;
    start_time_us_ = now_us;
    timeout_us_ = (timeout_us > 0ULL) ? timeout_us : cfg_.default_timeout_us;
}

void primitives::set_line(float offset_m, bool valid) noexcept {
    line_valid_ = valid && std::isfinite(offset_m);
    if (line_valid_) line_e_m_ = offset_m;
}

void primitives::stop_after(float dist_m) noexcept {
    if (kind_ == primitive_kind::follow_line) stop_at_m_ = travel_m_ + std::fmax(dist_m, 0.0f);
}

void primitives::start_follow_path(const float* path_x_m,
                                   const float* path_y_m,
                                   size_t path_len,
                                   float speed_mps,
                                   uint64_t now_us,
                                   uint64_t timeout_us) noexcept {
    kind_ = primitive_kind::follow_path;
    path_x_ = path_x_m;
    path_y_ = path_y_m;
    path_len_ = path_len;
    const float mag = (std::fabs(speed_mps) > 1e-3f) ? std::fabs(speed_mps) : 0.22f;
    cmd_speed_mps_ = core::clamp_float(mag, 0.02f, cfg_.max_linear_mps);
    progress_ = 0.0f;
    t_settled_s_ = 0.0f;
    track_ = path_track_output{};
    start_time_us_ = now_us;
    timeout_us_ = (timeout_us > 0ULL) ? timeout_us : cfg_.default_timeout_us;
    path_track_params tp{};
    tp.lookahead_max_m = cfg_.lookahead_m;
    tp.lookahead_min_m = (cfg_.path_lookahead_min_m > 0.0f) ? cfg_.path_lookahead_min_m : cfg_.lookahead_m;
    tp.max_speed_mps = cmd_speed_mps_;
    tp.accel_mps2 = cfg_.linear_accel_mps2;
    tp.max_omega_radps = cfg_.max_angular_radps;
    tp.max_lat_accel_mps2 = cfg_.max_lat_accel_mps2;
    tp.goal_gain_per_s = cfg_.path_goal_gain_per_s;
    tp.goal_tol_m = cfg_.dist_tolerance_m;
    tp.sharp_corner_rad = cfg_.path_sharp_corner_rad;
    tp.angular_accel_radps2 = cfg_.angular_accel_radps2;
    status_ = follower_.set_path(path_x_m, path_y_m, path_len, tp) ? primitive_status::running
                                                                   : primitive_status::aborted;
}

void primitives::update_path(const float* path_x_m,
                             const float* path_y_m,
                             size_t path_len) noexcept {
    path_x_ = path_x_m;
    path_y_ = path_y_m;
    path_len_ = path_len;
    if (kind_ != primitive_kind::follow_path) {
        return;
    }
    // Replan: the tracker finds the robot on the new path; cur_vx_mps_ carries on, so no jerk.
    const bool ok = follower_.replace_path(path_x_m, path_y_m, path_len);
    if (status_ == primitive_status::aborted && ok) {
        status_ = primitive_status::running;
    } else if (status_ == primitive_status::running && !ok) {
        status_ = primitive_status::aborted;
    }
}

primitive_output primitives::step(const core::pose& current_pose,
                              float dt_s,
                              uint64_t now_us) noexcept {
    primitive_output out{};
    out.target.left_speed_mps = 0.0f;
    out.target.right_speed_mps = 0.0f;
    out.status = status_;
    out.progress = progress_;

    if (status_ != primitive_status::running) {
        cur_vx_mps_ = 0.0f;
        cur_omega_radps_ = 0.0f;
        out.status = status_;
        out.progress = progress_;
        return out;
    }

    if (timeout_us_ > 0ULL && now_us > start_time_us_ &&
        (now_us - start_time_us_) >= timeout_us_) {
        status_ = primitive_status::timed_out;
        cur_vx_mps_ = 0.0f;
        cur_omega_radps_ = 0.0f;
        out.status = status_;
        return out;
    }

    const float safe_dt = (dt_s > 0.0f && std::isfinite(dt_s)) ? dt_s : 0.005f;
    float desired_vx = 0.0f;
    float desired_omega = 0.0f;

    if (kind_ == primitive_kind::drive_distance || kind_ == primitive_kind::turn_to) {
        t_move_s_ += safe_dt;
        const profile_point pp = profile_.at(t_move_s_);
        const float total = std::fabs(profile_.distance());
        progress_ = (total > 1e-6f) ? core::clamp_float(std::fabs(pp.pos) / total, 0.0f, 1.0f) : 1.0f;

        float vx = 0.0f;
        float omega_ff = 0.0f;
        if (kind_ == primitive_kind::drive_distance) {
            vx = pp.speed;  // distance comes from the wheel loops tracking this profile, not from the pose
            // Line hold: left of the start line going forward -> aim a little right; going backward the robot
            // moves the other way for the same heading, so the lean flips with the direction.
            const float c0 = std::cos(start_yaw_rad_);
            const float s0 = std::sin(start_yaw_rad_);
            line_offset_m_ = -(current_pose.x_m - start_pose_.x_m) * s0 + (current_pose.y_m - start_pose_.y_m) * c0;
            const float dir = (target_distance_m_ < 0.0f) ? -1.0f : 1.0f;
            const float lean = core::clamp_float(cfg_.line_kp_rad_per_m * line_offset_m_, -cfg_.max_line_corr_rad,
                                                 cfg_.max_line_corr_rad);
            ref_yaw_rad_ = core::wrap_angle_rad(start_yaw_rad_ - dir * lean);
        } else {
            ref_yaw_rad_ = start_yaw_rad_ + pp.pos;
            omega_ff = pp.speed;
        }
        const float heading_err = core::wrap_angle_rad(ref_yaw_rad_ - current_pose.angle_rad);
        const float corr = core::clamp_float(cfg_.heading_kp_per_s * heading_err, -cfg_.max_heading_corr_radps,
                                             cfg_.max_heading_corr_radps);

        if (pp.finished) {
            t_after_s_ += safe_dt;
            const bool in_tol = (kind_ == primitive_kind::drive_distance) ||
                                (std::fabs(core::wrap_angle_rad(target_yaw_rad_ - current_pose.angle_rad)) <=
                                 cfg_.yaw_tolerance_rad);
            t_settled_s_ = in_tol ? (t_settled_s_ + safe_dt) : 0.0f;
            if (in_tol && t_settled_s_ >= cfg_.settle_s) {
                status_ = primitive_status::completed;
            } else if (t_after_s_ >= cfg_.finish_timeout_s) {
                status_ = in_tol ? primitive_status::completed : primitive_status::timed_out;
            }
            if (status_ != primitive_status::running) {
                progress_ = 1.0f;
                cur_vx_mps_ = 0.0f;
                cur_omega_radps_ = 0.0f;
                out.status = status_;
                out.progress = progress_;
                return out;
            }
        }

        // Profiles already limit acceleration, so no extra slew here.
        cur_vx_mps_ = vx;
        cur_omega_radps_ = omega_ff + corr;
        out.target = twist_to_wheels(cur_vx_mps_, cur_omega_radps_, cfg_.track_width_m, cfg_.max_linear_mps);
        out.status = status_;
        out.progress = progress_;
        return out;
    }
    if (kind_ == primitive_kind::follow_line) {
        // Travel along the robot's own heading (encoder pose): + forward.
        const float dx = current_pose.x_m - last_pose_.x_m;
        const float dy = current_pose.y_m - last_pose_.y_m;
        travel_m_ += dx * std::cos(current_pose.angle_rad) + dy * std::sin(current_pose.angle_rad);
        last_pose_ = current_pose;
        const float left_m = stop_at_m_ - travel_m_;
        progress_ = (stop_at_m_ > 1e-6f) ? core::clamp_float(travel_m_ / stop_at_m_, 0.0f, 1.0f) : 1.0f;
        // Speed: accel limit up, brake so it stops at stop_at (v^2 = 2 a d), as the trapezoid would.
        const float a = cfg_.linear_accel_mps2;
        const float v_brake = (left_m > 0.0f) ? std::sqrt(2.0f * a * left_m) : 0.0f;
        const float v_want = std::fmin(cmd_speed_mps_, v_brake);
        cur_vx_mps_ = slew_toward(cur_vx_mps_, v_want, a * safe_dt);
        if (left_m <= 0.001f || (v_want < 0.01f && cur_vx_mps_ < 0.01f)) {
            cur_vx_mps_ = 0.0f;
            t_settled_s_ += safe_dt;
            if (t_settled_s_ >= cfg_.settle_s) {
                status_ = primitive_status::completed;
                progress_ = 1.0f;
                cur_omega_radps_ = 0.0f;
                out.status = status_;
                out.progress = progress_;
                return out;
            }
        }
        float omega = 0.0f;
        if (line_valid_ && cur_vx_mps_ > 0.0f) {
            const float L = cfg_.line_sensor_ahead_m;
            const float e = line_e_m_;
            omega = cfg_.line_pp_gain * cur_vx_mps_ * 2.0f * e / (L * L + e * e);
            omega = core::clamp_float(omega, -cfg_.max_angular_radps, cfg_.max_angular_radps);
            ref_yaw_rad_ = current_pose.angle_rad;  // the heading to hold if the line goes
        } else {
            const float heading_err = core::wrap_angle_rad(ref_yaw_rad_ - current_pose.angle_rad);
            omega = core::clamp_float(cfg_.heading_kp_per_s * heading_err, -cfg_.max_heading_corr_radps,
                                      cfg_.max_heading_corr_radps);
        }
        cur_omega_radps_ = omega;
        out.target = twist_to_wheels(cur_vx_mps_, cur_omega_radps_, cfg_.track_width_m, cfg_.max_linear_mps);
        out.status = status_;
        out.progress = progress_;
        return out;
    }
    if (kind_ == primitive_kind::follow_path) {
        // Step 5 tracker: it limits the speed itself (corners, goal, accel), so no slew here.
        track_ = follower_.track(current_pose, cur_vx_mps_, safe_dt);
        if (!track_.valid) {
            status_ = primitive_status::aborted;
            cur_vx_mps_ = 0.0f;
            cur_omega_radps_ = 0.0f;
            out.status = status_;
            return out;
        }
        const float total = follower_.tracked_length_m();
        progress_ = (total > 1e-6f) ? core::clamp_float(1.0f - track_.remaining_m / total, 0.0f, 1.0f) : 1.0f;
        if (track_.done) {
            // At the goal: wheels to 0, completed once settled (the wheel loops finish the last mm).
            t_settled_s_ += safe_dt;
            cur_vx_mps_ = 0.0f;
            cur_omega_radps_ = 0.0f;
            if (t_settled_s_ >= cfg_.settle_s) {
                status_ = primitive_status::completed;
                progress_ = 1.0f;
            }
        } else {
            t_settled_s_ = 0.0f;
            cur_vx_mps_ = track_.vx_mps;
            cur_omega_radps_ = track_.omega_radps;
        }
        out.target = twist_to_wheels(cur_vx_mps_, cur_omega_radps_, cfg_.track_width_m, cfg_.max_linear_mps);
        out.status = status_;
        out.progress = progress_;
        return out;
    }

    cur_vx_mps_ = slew_toward(cur_vx_mps_, desired_vx, cfg_.linear_accel_mps2 * safe_dt);
    cur_omega_radps_ =
        slew_toward(cur_omega_radps_, desired_omega, cfg_.angular_accel_radps2 * safe_dt);

    out.target = twist_to_wheels(cur_vx_mps_, cur_omega_radps_,
                                 cfg_.track_width_m, cfg_.max_linear_mps);
    out.status = status_;
    out.progress = progress_;
    return out;
}

}  // namespace perabot::control
