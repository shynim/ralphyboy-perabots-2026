#pragma once

#include <cstddef>
#include <cstdint>

#include "driver_io.h"
#include "mailbox.h"
#include "types.h"

namespace perabot::drivers {

class encoders_driver {
public:
    static constexpr size_t k_speed_avg_window = 4u;   // most ticks a speed can average over

    bool init(pulse_counter* left_pcnt,
              pulse_counter* right_pcnt,
              core::mailbox<core::wheel_sample>* out_mailbox = nullptr) noexcept;

    // One diameter for both wheels (tests, old benches).
    void set_geometry(float wheel_diameter_m,
                      float track_m,
                      float counts_per_rev_l,
                      float counts_per_rev_r) noexcept;
    void set_wheel_diameters(float left_m, float right_m) noexcept;
    // +1 or -1 per wheel so counts rise when that wheel drives the robot forward.
    void set_count_signs(int8_t sign_l, int8_t sign_r) noexcept;
    // Speed = counts over the last n steps (1..k_speed_avg_window), fixed so the delay never depends on speed.
    void set_speed_window(size_t n) noexcept;
    size_t speed_window() const noexcept { return speed_window_; }

    core::wheel_sample step(uint64_t now_us) noexcept;
    core::wheel_sample latest() const noexcept { return latest_; }
    core::health_report health() const noexcept;
    void safe() noexcept;

private:
    pulse_counter* left_pcnt_{nullptr};
    pulse_counter* right_pcnt_{nullptr};
    core::mailbox<core::wheel_sample>* out_mailbox_{nullptr};

    float wheel_diameter_l_m_{0.045f};
    float wheel_diameter_r_m_{0.045f};
    float track_m_{0.122f};
    float cpr_l_{360.0f};
    float cpr_r_{360.0f};
    int64_t sign_l_{1};
    int64_t sign_r_{1};

    bool has_prev_{false};
    uint64_t prev_time_us_{0ULL};
    int64_t prev_count_l_{0};
    int64_t prev_count_r_{0};

    int64_t hist_dl_[k_speed_avg_window]{0, 0, 0, 0};
    int64_t hist_dr_[k_speed_avg_window]{0, 0, 0, 0};
    float hist_dt_s_[k_speed_avg_window]{0.0f, 0.0f, 0.0f, 0.0f};
    size_t hist_count_{0u};
    size_t hist_idx_{0u};
    size_t speed_window_{1u};

    uint32_t seq_{0u};
    core::wheel_sample latest_{};
    core::health_state state_{core::health_state::health_failed};
    uint32_t error_count_{0u};
    uint32_t drop_count_{0u};
};

}  // namespace perabot::drivers
