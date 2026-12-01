#pragma once

#include <cstdint>

namespace perabot::core {

inline constexpr float k_pi = 3.14159265358979323846f;
inline constexpr float k_two_pi = 6.28318530717958647692f;
inline constexpr float k_half_pi = 1.57079632679489661923f;
inline constexpr float k_deg_to_rad = k_pi / 180.0f;
inline constexpr float k_rad_to_deg = 180.0f / k_pi;
inline constexpr float k_sonar_us_to_m = 0.0001715f;  // 0.1715 mm per us

/**
 * @brief Converts degrees to radians.
 */
inline float deg_to_rad(float deg) {
    return deg * k_deg_to_rad;
}

/**
 * @brief Converts radians to degrees.
 */
inline float rad_to_deg(float rad) {
    return rad * k_rad_to_deg;
}

/**
 * @brief Wraps an angle in radians into [-pi, pi).
 */
inline float wrap_angle_rad(float angle_rad) {
    while (angle_rad >= k_pi) {
        angle_rad -= k_two_pi;
    }
    while (angle_rad < -k_pi) {
        angle_rad += k_two_pi;
    }
    return angle_rad;
}

/**
 * @brief Clamps a floating-point value to [lo, hi].
 * @note If lo > hi, returns lo safely.
 */
inline float clamp_float(float val, float lo, float hi) {
    if (lo > hi) {
        return lo;
    }
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

/**
 * @brief Converts ultrasonic echo pulse width in microseconds to meters.
 */
inline float pulse_us_to_range_m(uint32_t pulse_us) {
    return static_cast<float>(pulse_us) * k_sonar_us_to_m;
}

}  // namespace perabot::core