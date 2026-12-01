#pragma once

#include <cstddef>
#include <cstdint>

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

private:
    float lookahead_m_{k_default_lookahead_m};
    float goal_tolerance_m_{k_goal_tolerance_m};
    float max_omega_radps_{k_max_omega_radps};
};

}  // namespace perabot::control
