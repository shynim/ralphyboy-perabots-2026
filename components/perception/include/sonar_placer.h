// Trial 1 v2 ultrasonic mapping (calibration B, 6 Dec): an echo is the PERPENDICULAR distance to the nearest flat
// face whose normal is within ~42 deg of the sonar's axis (or the distance to a corner / edge in that cone), not the
// range along the axis. One echo cannot say where the face is. sonar_placer keeps each sonar's last echoes (sensor
// pose at the ping's time) and places a point only when they agree on one face or one corner:
//   for each candidate direction b in +-hear_half of the newest axis, the reflector is P = S + r u(b); the face model
//   (normal u(b) through P) and the point model (P itself) predict every kept echo; the b where the echoes fit (rms
//   <= max_rms) must be a narrow set (<= max_spread): otherwise the pings could come from different places.
// A still robot or one driving straight gives a wide set (all b fit): nothing is placed until it turns.
#pragma once

#include <cstddef>
#include <cstdint>

namespace perabot::perception {

struct sonar_placer_params {
    float max_range_m = 0.15f;     // echoes further away are not used (and break the run)
    float min_range_m = 0.02f;
    float hear_half_rad = 0.733f;  // 42 deg
    float max_rms_m = 0.006f;      // the fit
    float accept_extra_m = 0.002f; // b fits too if rms <= max(1.5 best, best + this)
    float max_spread_rad = 0.35f;  // 20 deg: the fitting b set must be this narrow (point error <= r sin 10 deg)
    uint32_t max_age_us = 1500000u;   // echoes older than this are dropped
    uint32_t max_gap_us = 700000u;    // a gap longer than this between echoes starts a new run
    uint8_t min_pings = 4u;
};

struct sonar_place {
    bool echo;        // a usable echo (<= max_range): the dashboard shows it on the axis when not placed
    bool placed;      // P below is the reflecting point of this echo
    bool face;        // the face model fitted better (else the corner / point model)
    float x_m;
    float y_m;
    float axis_x_m;   // the echo drawn on the axis (dashboard)
    float axis_y_m;
    float rms_m;
    float spread_rad;
    uint8_t pings;    // echoes in the run
};

class sonar_placer {
public:
    static constexpr size_t k_sonars = 5u;
    static constexpr size_t k_keep = 8u;

    void set_params(const sonar_placer_params& p) noexcept { p_ = p; }
    void reset() noexcept;
    // One ping of sonar `id`: range (NAN = no echo), the sensor's position and axis at the ping's time.
    sonar_place add(uint8_t id, float range_m, float sx_m, float sy_m, float axis_rad, uint64_t t_us) noexcept;

private:
    struct ping {
        float sx;
        float sy;
        float ax;
        float r;
        uint64_t t;
    };
    sonar_placer_params p_{};
    ping buf_[k_sonars][k_keep]{};
    uint8_t n_[k_sonars]{};
};

}  // namespace perabot::perception
