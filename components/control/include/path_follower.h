#pragma once

#include <cstddef>
#include <cstdint>

#include "tuning.h"
#include "types.h"

namespace perabot::control {

struct pursuit_output {
    bool valid;
    bool goal_reached;
    float target_x_m;
    float target_y_m;
    float vx_mps;
    float omega_radps;
    float curvature_inv_m;
};

// Step 5 tracker: what limited the speed this tick (telemetry / tests).
enum class path_limit : uint8_t {
    cruise = 0,        // max_speed_mps
    accel = 1,         // still speeding up (accel_mps2)
    corner_ahead = 2,  // braking for a corner further on (precomputed per path)
    curvature = 3,     // the arc being driven now (max_omega / lateral accel)
    goal = 4,          // final approach
    turn_in_place = 5  // path far off the nose (start, replan): turn first
};

struct path_track_params {
    float lookahead_min_m;     // used when slow (corners); grows linearly with speed
    float lookahead_max_m;     // at max_speed_mps
    float max_speed_mps;
    float accel_mps2;          // speed-up and braking (corners, goal)
    float max_omega_radps;
    float max_lat_accel_mps2;  // v^2 x curvature limit; 0 = none
    float goal_gain_per_s;     // last centimetres: v <= gain x distance left (no sqrt kink at 0)
    float goal_tol_m;          // done when this close (along the path or straight line); also "at a sharp corner"
    // Corners turning more than this (over +-lookahead_min, so grid staircases do not count) are not rounded:
    // the robot stops on the corner point and turns on the spot (pursuit would cut them by ~lookahead / 4).
    float sharp_corner_rad = 0.5236f;
    float angular_accel_radps2 = 6.0f;  // turn-on-the-spot ramp
};

struct path_track_output {
    bool valid;
    bool done;
    float vx_mps;
    float omega_radps;
    float curvature_inv_m;
    float cross_track_m;    // + = robot left of the path
    float remaining_m;      // along the path, from the robot's projection to the end
    float lookahead_m;
    float carrot_x_m;
    float carrot_y_m;
    float speed_limit_mps;  // the smallest limit (before the accel ramp)
    path_limit limit;
};

class path_follower {
public:
    static constexpr float k_min_lookahead_m = 0.08f;
    static constexpr float k_max_lookahead_m = 0.12f;
    static constexpr float k_default_lookahead_m = 0.10f;
    static constexpr float k_goal_tolerance_m = 0.06f;
    static constexpr float k_max_omega_radps = 2.0f;

    path_follower() noexcept = default;

    void set_params(float lookahead_m,
                    float goal_tolerance_m,
                    float max_omega_radps) noexcept;

    pursuit_output compute_pursuit_target(const core::pose& current_pose,
                                          const float* path_x_m,
                                          const float* path_y_m,
                                          size_t path_len,
                                          float cruise_speed_mps) const noexcept;

    pursuit_output compute_pursuit_target(const core::pose& current_pose,
                                          const float* path_x_m,
                                          const float* path_y_m,
                                          size_t path_len,
                                          float lookahead_m,
                                          float cruise_speed_mps) const noexcept;

    // ---- Stateful tracker (step 5). It keeps its own copy of the path (the planner may overwrite its buffer),
    // the arc length at each point and a speed cap per point (corner curvature, then a braking pass backwards).
    // Progress along the path only moves forward, so a path that doubles back near itself cannot make it jump.
    // set_path: new path + params, progress from scratch. replace_path: replan while moving, same params; the
    // speed carries on (the caller passes the current vx to track). false = empty or longer than the capacity.
    bool set_path(const float* path_x_m, const float* path_y_m, size_t path_len,
                  const path_track_params& params) noexcept;
    bool replace_path(const float* path_x_m, const float* path_y_m, size_t path_len) noexcept;
    path_track_output track(const core::pose& current_pose, float current_vx_mps, float dt_s) noexcept;
    size_t tracked_len() const noexcept { return n_; }
    float tracked_length_m() const noexcept { return (n_ > 0u) ? s_[n_ - 1u] : 0.0f; }
    float corner_cap_mps(size_t i) const noexcept { return (i < n_) ? vcap_[i] : 0.0f; }

    static constexpr size_t k_track_capacity = config::tuning::max_path_points;

private:
    bool copy_path(const float* path_x_m, const float* path_y_m, size_t path_len) noexcept;
    void precompute_caps() noexcept;
    void point_at(float s_m, float& x_m, float& y_m) const noexcept;  // past the end: along the last segment
    size_t segment_of(float s_m) const noexcept;
    void project(const core::pose& p, bool whole_path, float& s_found_m, float& cross_m) const noexcept;

    float px_[k_track_capacity]{};
    float py_[k_track_capacity]{};
    float s_[k_track_capacity]{};
    float vcap_[k_track_capacity]{};
    bool sharp_[k_track_capacity]{};
    float turn_[k_track_capacity]{};  // smoothed turn angle at each point (chords over +-lookahead_min)
    float brake_s_[k_track_capacity]{};  // where the speed must be down to vcap: one lookahead before the point
    size_t n_{0u};
    float s_proj_m_{0.0f};
    bool have_proj_{false};
    bool in_place_{false};
    float omega_prev_radps_{0.0f};
    path_track_params tp_{};

    float lookahead_m_{k_default_lookahead_m};
    float goal_tolerance_m_{k_goal_tolerance_m};
    float max_omega_radps_{k_max_omega_radps};
};

}  // namespace perabot::control
