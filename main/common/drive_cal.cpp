#include "drive_cal.h"

#include "crc.h"
#include "geometry.h"
#include "tuning.h"

namespace perabot::app {

namespace geometry = perabot::config::geometry;
namespace tuning = perabot::config::tuning;

const drive_param_def k_drive_param_defs[k_drive_params] = {
    {240u, 0.038f, 0.050f},    // wheel_diameter_left_m
    {241u, 0.038f, 0.050f},    // wheel_diameter_right_m
    {242u, 0.105f, 0.140f},    // wheel_track_m
    {243u, 0.0f, 2.0f},        // wheel_ff_ks (V)
    {244u, 2.0f, 20.0f},       // wheel_ff_kv (V per m/s)
    {245u, 0.0f, 4.0f},        // wheel_ff_ka (V per m/s^2)
    {246u, 0.0f, 60.0f},       // wheel_pi_kp (V per m/s)
    {247u, 0.0f, 8000.0f},     // wheel_pi_ki (V per m)
};

drive_cal drive_cal_defaults() noexcept {
    drive_cal c{};
    c.wheel_d_left_m = geometry::wheel_diameter_left_m;
    c.wheel_d_right_m = geometry::wheel_diameter_right_m;
    c.track_m = geometry::wheel_track_m;
    c.ff_ks = tuning::wheel_ff_ks;
    c.ff_kv = tuning::wheel_ff_kv;
    c.ff_ka = tuning::wheel_ff_ka;
    c.pi_kp = tuning::wheel_pi_kp;
    c.pi_ki = tuning::wheel_pi_ki;
    drive_cal_seal(c);
    return c;
}

float* drive_param(drive_cal& c, size_t i) noexcept {
    float* v[k_drive_params] = {&c.wheel_d_left_m, &c.wheel_d_right_m, &c.track_m, &c.ff_ks,
                                &c.ff_kv,          &c.ff_ka,           &c.pi_kp,   &c.pi_ki};
    return (i < k_drive_params) ? v[i] : nullptr;
}

int drive_param_index(uint16_t id) noexcept {
    for (size_t i = 0u; i < k_drive_params; ++i) {
        if (k_drive_param_defs[i].id == id) return static_cast<int>(i);
    }
    return -1;
}

uint32_t drive_cal_crc(const drive_cal& c) noexcept {
    return perabot::core::crc32(reinterpret_cast<const uint8_t*>(&c.wheel_d_left_m), k_drive_params * sizeof(float));
}

void drive_cal_seal(drive_cal& c) noexcept {
    c.magic = k_drive_cal_magic;
    c.version = 1u;
    c.reserved0 = 0u;
    c.crc32 = drive_cal_crc(c);
}

bool drive_cal_valid(const drive_cal& c) noexcept {
    if (c.magic != k_drive_cal_magic || c.crc32 != drive_cal_crc(c)) return false;
    drive_cal tmp = c;
    for (size_t i = 0u; i < k_drive_params; ++i) {
        const float v = *drive_param(tmp, i);
        if (!(v >= k_drive_param_defs[i].min && v <= k_drive_param_defs[i].max)) return false;
    }
    return true;
}

}  // namespace perabot::app
