#pragma once

#include <cstdint>

namespace perabot::control {

// Feedforward + feedback for one wheel, after P. Harrison (UKMARS):
//   volts = ks*sign(v) + kv*v + ka*a          (motor model, tuning.h from the motor ID bench)
//         + kp * (v_target - v_measured)       (his Kd: speed error)
//         + ki * (x_target - x_measured)       (his Kp: position error, x_target = sum of v_target*dt)
// The position term uses the real wheel distance (encoder counts), not integrated measured speed, so speed
// filter lag cannot leave a position offset.
struct wheel_pi_gains {
    float kp;                    // V per m/s of speed error
    float ki;                    // V per m of position error
    float ks_v;
    float kv_v_per_mps;
    float ka_v_per_mps2;
    float max_volts;
    float max_integrator_volts;  // limit of the position term; the target is held within it of the wheel
    float reverse_freeze_s;
};

class wheel_pi {
public:
    wheel_pi() noexcept = default;

    void set_gains(const wheel_pi_gains& gains) noexcept;

    void reset() noexcept;

    // measured_pos_m: wheel distance (counts x m/count), any origin; the first step after reset() takes it as
    // the start of the target position.
    float step(float target_speed_mps,
               float measured_speed_mps,
               float measured_pos_m,
               float dt_s) noexcept;

    float integrator_volts() const noexcept { return integrator_v_; }   // position term, V
    float position_error_m() const noexcept { return pos_error_m_; }
    bool is_frozen() const noexcept { return freeze_timer_s_ > 0.0f; }

private:
    wheel_pi_gains gains_{
        14.5f,   // kp (bench values; callers set_gains() from tuning.h)
        2268.0f, // ki
        0.78f,   // ks_v
        8.32f,   // kv_v_per_mps
        0.98f,   // ka_v_per_mps2
        8.0f,    // max_volts (8 V rail)
        4.0f,    // max_integrator_volts
        0.04f    // reverse_freeze_s
    };

    float prev_target_mps_{0.0f};
    float integrator_v_{0.0f};
    float target_pos_m_{0.0f};
    float pos_error_m_{0.0f};
    bool has_pos_ref_{false};
    float freeze_timer_s_{0.0f};
};

}  // namespace perabot::control
