#pragma once

#include <cstddef>
#include <cstdint>

#include "path_follower.h"
#include "types.h"

namespace perabot::control {

enum class primitive_kind : uint8_t {
    stop = 0,
    drive_distance = 1,
    turn_to = 2,
    follow_path = 3
};

enum class primitive_status : uint8_t {
    running = 0,
    completed = 1,
    timed_out = 2,
    aborted = 3
};

struct primitive_config {
    float track_width_m;
    float max_linear_mps;
    float max_angular_radps;
    float linear_accel_mps2;
    float angular_accel_radps2;
    float dist_tolerance_m;
    float yaw_tolerance_rad;
    float lookahead_m;
    uint64_t default_timeout_us;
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

    void start_follow_path(const float* path_x_m,
                           const float* path_y_m,
                           size_t path_len,
                           float speed_mps,
                           uint64_t now_us,
                           uint64_t timeout_us = 0ULL) noexcept;

    void update_path(const float* path_x_m,
                     const float* path_y_m,
                     size_t path_len) noexcept;

    primitive_output step(const core::pose& current_pose,
                          float dt_s,
                          uint64_t now_us) noexcept;

    primitive_kind active_kind() const noexcept { return kind_; }
    primitive_status status() const noexcept { return status_; }

private:
    primitive_config cfg_{
        0.122f,       // track_width_m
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

    float cur_vx_mps_{0.0f};
    float cur_omega_radps_{0.0f};
    float progress_{0.0f};

    uint64_t start_time_us_{0ULL};
    uint64_t timeout_us_{0ULL};
};

}  // namespace perabot::control
