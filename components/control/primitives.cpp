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
    progress_ = 0.0f;
    start_time_us_ = now_us;
    timeout_us_ = (timeout_us > 0ULL) ? timeout_us : cfg_.default_timeout_us;
}

void primitives::start_turn_to(const core::pose& start_pose,
                               float target_yaw_rad,
                               float max_yaw_rate_radps,
                               uint64_t now_us,
                               uint64_t timeout_us) noexcept {
    kind_ = primitive_kind::turn_to;
    status_ = primitive_status::running;
    start_pose_ = start_pose;
    target_yaw_rad_ = core::wrap_angle_rad(target_yaw_rad);
    const float mag = (std::fabs(max_yaw_rate_radps) > 1e-3f)
                          ? std::fabs(max_yaw_rate_radps)
                          : 1.20f;
    cmd_yaw_rate_radps_ = core::clamp_float(mag, 0.10f, cfg_.max_angular_radps);
    progress_ = 0.0f;
    start_time_us_ = now_us;
    timeout_us_ = (timeout_us > 0ULL) ? timeout_us : cfg_.default_timeout_us;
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
    start_time_us_ = now_us;
    timeout_us_ = (timeout_us > 0ULL) ? timeout_us : cfg_.default_timeout_us;
    status_ = (path_x_ == nullptr || path_y_ == nullptr || path_len_ == 0u)
                  ? primitive_status::aborted
                  : primitive_status::running;
}

void primitives::update_path(const float* path_x_m,
                             const float* path_y_m,
                             size_t path_len) noexcept {
    path_x_ = path_x_m;
    path_y_ = path_y_m;
    path_len_ = path_len;
    if (kind_ == primitive_kind::follow_path && status_ == primitive_status::aborted &&
        path_x_ != nullptr && path_y_ != nullptr && path_len_ > 0u) {
        status_ = primitive_status::running;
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

    if (kind_ == primitive_kind::drive_distance) {
        const float dx = current_pose.x_m - start_pose_.x_m;
        const float dy = current_pose.y_m - start_pose_.y_m;
        const float signed_prog =
            dx * std::cos(start_pose_.angle_rad) + dy * std::sin(start_pose_.angle_rad);
        const float abs_target = std::fabs(target_distance_m_);
        const float dir = (target_distance_m_ >= 0.0f) ? 1.0f : -1.0f;
        const float rem = (target_distance_m_ >= 0.0f)
                              ? (target_distance_m_ - signed_prog)
                              : (-target_distance_m_ + signed_prog);

        if (abs_target > 1e-4f) {
            progress_ = core::clamp_float(signed_prog / abs_target, 0.0f, 1.0f);
        } else {
            progress_ = 1.0f;
        }

        if (std::fabs(rem) <= cfg_.dist_tolerance_m) {
            status_ = primitive_status::completed;
            progress_ = 1.0f;
            cur_vx_mps_ = 0.0f;
            cur_omega_radps_ = 0.0f;
            out.status = status_;
            out.progress = progress_;
            return out;
        }

        const float stop_ramp_speed =
            std::sqrt(2.0f * cfg_.linear_accel_mps2 * std::fabs(rem));
        const float speed_cap =
            (stop_ramp_speed < cmd_speed_mps_) ? stop_ramp_speed : cmd_speed_mps_;
        const float min_creep = (std::fabs(rem) > cfg_.dist_tolerance_m) ? 0.05f : 0.0f;
        const float mag = (speed_cap > min_creep) ? speed_cap : min_creep;
        const float step_dir = (rem >= 0.0f) ? dir : -dir;
        desired_vx = step_dir * mag;
        desired_omega = 0.0f;
    } else if (kind_ == primitive_kind::turn_to) {
        const float err = core::wrap_angle_rad(target_yaw_rad_ - current_pose.angle_rad);
        const float total_err = core::wrap_angle_rad(target_yaw_rad_ - start_pose_.angle_rad);
        if (std::fabs(total_err) > 1e-4f) {
            const float done = std::fabs(total_err) - std::fabs(err);
            progress_ = core::clamp_float(done / std::fabs(total_err), 0.0f, 1.0f);
        } else {
            progress_ = 1.0f;
        }

        if (std::fabs(err) <= cfg_.yaw_tolerance_rad) {
            status_ = primitive_status::completed;
            progress_ = 1.0f;
            cur_vx_mps_ = 0.0f;
            cur_omega_radps_ = 0.0f;
            out.status = status_;
            out.progress = progress_;
            return out;
        }

        const float ramp_rate =
            std::sqrt(2.0f * cfg_.angular_accel_radps2 * std::fabs(err));
        const float rate_cap =
            (ramp_rate < cmd_yaw_rate_radps_) ? ramp_rate : cmd_yaw_rate_radps_;
        const float min_rate = 0.25f;
        const float mag = (rate_cap > min_rate) ? rate_cap : min_rate;
        desired_vx = 0.0f;
        desired_omega = (err >= 0.0f) ? mag : -mag;
    } else if (kind_ == primitive_kind::follow_path) {
        if (path_x_ == nullptr || path_y_ == nullptr || path_len_ == 0u) {
            status_ = primitive_status::aborted;
            cur_vx_mps_ = 0.0f;
            cur_omega_radps_ = 0.0f;
            out.status = status_;
            return out;
        }

        const pursuit_output p_out = follower_.compute_pursuit_target(
            current_pose, path_x_, path_y_, path_len_, cfg_.lookahead_m, cmd_speed_mps_);
        if (!p_out.valid) {
            status_ = primitive_status::aborted;
            cur_vx_mps_ = 0.0f;
            cur_omega_radps_ = 0.0f;
            out.status = status_;
            return out;
        }

        const float gx = path_x_[path_len_ - 1u] - current_pose.x_m;
        const float gy = path_y_[path_len_ - 1u] - current_pose.y_m;
        const float dist_goal = std::sqrt(gx * gx + gy * gy);
        if (p_out.goal_reached || dist_goal <= cfg_.dist_tolerance_m) {
            status_ = primitive_status::completed;
            progress_ = 1.0f;
            cur_vx_mps_ = 0.0f;
            cur_omega_radps_ = 0.0f;
            out.status = status_;
            out.progress = progress_;
            return out;
        }

        desired_vx = p_out.vx_mps;
        desired_omega = p_out.omega_radps;
        progress_ = core::clamp_float(1.0f - (dist_goal / 1.0f), 0.0f, 0.99f);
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
