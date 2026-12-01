#pragma once

#include <cstddef>
#include <cstdint>

#include "types.h"

namespace perabot::control {

enum class governor_state : uint8_t {
    nominal = 0,
    caution = 1,
    stop = 2
};

struct governor_status {
    governor_state state;
    bool stop_latched;
    bool heartbeat_stale;
    float speed_scale;
    float min_clearance_m;
};

class governor {
public:
    static constexpr float k_default_stop_dist_m = 0.14f;
    static constexpr float k_default_caution_dist_m = 0.35f;
    static constexpr float k_default_max_wheel_mps = 0.55f;
    static constexpr uint64_t k_default_heartbeat_timeout_us = 500000ULL;

    governor() noexcept = default;

    void set_limits(float stop_dist_m,
                    float caution_dist_m,
                    float max_wheel_mps,
                    uint64_t heartbeat_timeout_us) noexcept;

    void clear_stop_latch() noexcept;

    core::wheel_target filter_target(const core::wheel_target& desired,
                                     const core::pose& current_pose,
                                     const core::obstacle_summary& lidar_obs,
                                     const core::sonar_sample sonars[5],
                                     uint64_t now_us,
                                     uint64_t last_heartbeat_us,
                                     governor_status* out_status = nullptr) noexcept;

private:
    float stop_dist_m_{k_default_stop_dist_m};
    float caution_dist_m_{k_default_caution_dist_m};
    float max_wheel_mps_{k_default_max_wheel_mps};
    uint64_t heartbeat_timeout_us_{k_default_heartbeat_timeout_us};
    bool stop_latched_{false};
};

}  // namespace perabot::control
