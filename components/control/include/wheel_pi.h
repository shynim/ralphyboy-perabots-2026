#pragma once

#include <cstdint>

namespace perabot::control {

struct wheel_pi_gains {
    float kp;
    float ki;
    float ks_v;
    float kv_v_per_mps;
    float ka_v_per_mps2;
    float max_volts;
    float max_integrator_volts;
    float reverse_freeze_s;
};

class wheel_pi {
public:
    wheel_pi() noexcept = default;

    void set_gains(const wheel_pi_gains& gains) noexcept;

    void reset() noexcept;

    float step(float target_speed_mps,
               float measured_speed_mps,
               float dt_s) noexcept;

    float integrator_volts() const noexcept { return integrator_v_; }
    bool is_frozen() const noexcept { return freeze_timer_s_ > 0.0f; }

private:
    wheel_pi_gains gains_{
        1.8f,    // kp
        8.0f,    // ki
        0.55f,   // ks_v
        7.5f,    // kv_v_per_mps
        0.25f,   // ka_v_per_mps2
        6.0f,    // max_volts (6 V rail)
        2.5f,    // max_integrator_volts
        0.04f    // reverse_freeze_s
    };

    float prev_target_mps_{0.0f};
    float integrator_v_{0.0f};
    float freeze_timer_s_{0.0f};
};

}  // namespace perabot::control
