#pragma once

#include <cstddef>
#include <cstdint>

#include "path_follower.h"
#include "trapezoid_profile.h"
#include "types.h"

namespace perabot::control {

enum class primitive_kind : uint8_t {
    stop = 0,
    drive_distance = 1,
    turn_to = 2,
    follow_path = 3,
    follow_line = 4
};

enum class primitive_status : uint8_t {
    running = 0,
    completed = 1,
    timed_out = 2,
    aborted = 3
};

// drive_distance and turn_to follow a trapezoid profile (distance / angle) that the wheel loops track; the IMU
// heading closes the loop on direction (Harrison's forward + rotation split on top of the per-wheel loops):
//   drive: omega = heading_kp * (start heading - heading), clamped to max_heading_corr_radps
//   turn:  omega = profile rate + heading_kp * (profile angle - heading), correction clamped the same way
// Each ends when its profile is done and it has settled (turn: within yaw_tolerance_rad), or finish_timeout_s
// after the profile (then a turn ends timed_out).
struct primitive_config {
    float track_width_m;
    float max_linear_mps;
    float max_angular_radps;
    float linear_accel_mps2;
    float angular_accel_radps2;
    float dist_tolerance_m;      // follow_path: done this close to the goal (along the path or straight line)
    float yaw_tolerance_rad;     // turn_to finish
    float lookahead_m;           // follow_path lookahead at full speed
    uint64_t default_timeout_us;
    float heading_kp_per_s = 0.0f;          // rad/s per rad of heading error; 0 = no heading feedback
    float max_heading_corr_radps = 0.0f;    // limit of that correction
    float settle_s = 0.0f;                  // still at the end before completed
    float finish_timeout_s = 1.0f;          // after the profile, give up settling
    // Drive line hold (4c-2b): the held heading leans back toward the start line by line_kp x sideways offset
    // (rad per m), limited to max_line_corr_rad. 0 = hold the start heading only (a leftover heading error then
    // becomes a sideways offset that is never removed).
    float line_kp_rad_per_m = 0.0f;
    float max_line_corr_rad = 0.0f;
    // follow_path (step 5, path_follower::track): lookahead shrinks to this when slow (0 = lookahead_m always),
    // v^2 x curvature limit (0 = none), final approach gain (v <= gain x distance left).
    float path_lookahead_min_m = 0.0f;
    float max_lat_accel_mps2 = 0.0f;
    float path_goal_gain_per_s = 4.0f;
    float path_sharp_corner_rad = 0.5236f;  // sharper corners: stop on the point, turn on the spot
    // follow_line (Task 3): pure pursuit to the line point the QTR row sees, line_sensor_ahead_m ahead of the axle:
    // omega = gain x v x 2e / (L^2 + e^2). No line (junction, white): hold the heading of the last good read.
    float line_pp_gain = 1.0f;
    float line_sensor_ahead_m = 0.073f;
};

struct primitive_output {
    core::wheel_target target;
    primitive_status status;
    float progress;
};

class primitives {
public:
    primitives() noexcept = default;

    void set_config(const primitive_config& cfg) noexcept;

    void start_stop(uint64_t now_us) noexcept;

    void start_drive_distance(const core::pose& start_pose,
                              float distance_m,
                              float speed_mps,
                              uint64_t now_us,
                              uint64_t timeout_us = 0ULL) noexcept;

    void start_turn_to(const core::pose& start_pose,
                       float target_yaw_rad,
                       float max_yaw_rate_radps,
                       uint64_t now_us,
                       uint64_t timeout_us = 0ULL) noexcept;

    // Turn by a signed angle (keeps the direction, e.g. -180 deg turns clockwise; turn_to takes the shortest way).
    void start_turn_by(const core::pose& start_pose,
                       float delta_yaw_rad,
                       float max_yaw_rate_radps,
                       uint64_t now_us,
                       uint64_t timeout_us = 0ULL) noexcept;

    void start_follow_path(const float* path_x_m,
                           const float* path_y_m,
                           size_t path_len,
                           float speed_mps,
                           uint64_t now_us,
                           uint64_t timeout_us = 0ULL) noexcept;

    void update_path(const float* path_x_m,
                     const float* path_y_m,
                     size_t path_len) noexcept;
    // Task 3: follow the line under the QTR row forward at speed_mps for at most max_dist_m (then stops, completed).
    // Feed set_line every tick; stop_after(d) stops d further on (the profile brakes; completed when still).
    void start_follow_line(const core::pose& start_pose,
                           float speed_mps,
                           float max_dist_m,
                           uint64_t now_us,
                           uint64_t timeout_us = 0ULL) noexcept;
    void set_line(float offset_m, bool valid) noexcept;  // + = line to the robot's left of the row centre
    void stop_after(float dist_m) noexcept;
    float follow_travel_m() const noexcept { return travel_m_; }  // driven since start_follow_line (pose, +fwd)

    // The timeout counts again from now (a path that was lengthened while being driven).
    void restart_timeout(uint64_t now_us) noexcept { start_time_us_ = now_us; }

    primitive_output step(const core::pose& current_pose,
                          float dt_s,
                          uint64_t now_us) noexcept;

    primitive_kind active_kind() const noexcept { return kind_; }
    primitive_status status() const noexcept { return status_; }
    // Heading the controller is steering to right now (drive: start heading; turn: profile angle).
    float reference_yaw_rad() const noexcept { return ref_yaw_rad_; }
    // follow_path: this tick's tracker output (cross-track, remaining, carrot, speed limit) for telemetry.
    const path_track_output& path_track() const noexcept { return track_; }
    float line_offset_m() const noexcept { return line_offset_m_; }
    float twist_vx_mps() const noexcept { return cur_vx_mps_; }
    float twist_omega_radps() const noexcept { return cur_omega_radps_; }

private:
    primitive_config cfg_{
        0.1212f,      // track_width_m (effective, geometry.h)
        0.45f,        // max_linear_mps
        2.00f,        // max_angular_radps
        1.00f,        // linear_accel_mps2
        4.00f,        // angular_accel_radps2
        0.025f,       // dist_tolerance_m
        0.045f,       // yaw_tolerance_rad
        0.10f,        // lookahead_m
        10000000ULL   // default_timeout_us (10 s)
    };

    path_follower follower_{};
    path_track_output track_{};
    primitive_kind kind_{primitive_kind::stop};
    primitive_status status_{primitive_status::completed};

    core::pose start_pose_{};
    float target_distance_m_{0.0f};
    float target_yaw_rad_{0.0f};
    float cmd_speed_mps_{0.20f};
    float cmd_yaw_rate_radps_{1.20f};

    const float* path_x_{nullptr};
    const float* path_y_{nullptr};
    size_t path_len_{0u};

    trapezoid_profile profile_{};
    float t_move_s_{0.0f};      // since the move started
    float t_after_s_{0.0f};     // since the profile finished
    float t_settled_s_{0.0f};   // continuous time within tolerance after the profile
    float ref_yaw_rad_{0.0f};
    float start_yaw_rad_{0.0f};
    float line_offset_m_{0.0f};  // drive: sideways from the start line, + = left of it
    float cur_vx_mps_{0.0f};
    float cur_omega_radps_{0.0f};
    float progress_{0.0f};
    // follow_line
    float travel_m_{0.0f};
    float stop_at_m_{0.0f};
    float line_e_m_{0.0f};
    bool line_valid_{false};
    core::pose last_pose_{};

    uint64_t start_time_us_{0ULL};
    uint64_t timeout_us_{0ULL};
};

}  // namespace perabot::control
