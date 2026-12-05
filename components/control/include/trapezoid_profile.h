#pragma once

#include <cstdint>

namespace perabot::control {

struct profile_point {
    float pos;        // signed, from 0 to the move's distance (m or rad)
    float speed;      // signed
    float accel;      // signed
    bool finished;
};

/**
 * Trapezoid motion profile in time: accelerate, cruise, brake, stop exactly at the distance
 * (a triangle if the distance is too short to reach the speed). Works for metres or radians.
 * Pure function of time, so the same move always gives the same targets.
 */
class trapezoid_profile {
public:
    // distance signed; max_speed and accel > 0 (magnitudes).
    void start(float distance, float max_speed, float accel) noexcept;
    profile_point at(float t_s) const noexcept;
    float duration_s() const noexcept { return t_end_s_; }
    float distance() const noexcept { return sign_ * dist_; }

private:
    float sign_{1.0f};
    float dist_{0.0f};
    float accel_{1.0f};
    float v_peak_{0.0f};
    float t_acc_s_{0.0f};
    float d_acc_{0.0f};
    float t_cruise_s_{0.0f};
    float t_end_s_{0.0f};
};

}  // namespace perabot::control
