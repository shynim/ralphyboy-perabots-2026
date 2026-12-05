#pragma once

#include <cstdint>

#include "driver_io.h"
#include "mailbox.h"
#include "types.h"

namespace perabot::drivers {

struct motor_step_output {
    float left_duty01{0.0f};
    float right_duty01{0.0f};
    bool dir_pending_left{false};
    bool dir_pending_right{false};
    bool dir_timeout_fault{false};
};

class motor_driver {
public:
    static constexpr float k_dir_reversal_threshold = 0.05f;
    static constexpr uint64_t k_dir_handshake_timeout_us = 20000ULL;

    bool init(pwm_output* left_pwm,
              pwm_output* right_pwm,
              core::mailbox<core::dir_request>* dir_req_out,
              core::mailbox<core::dir_applied>* dir_applied_in) noexcept;

    void set_rail_voltage(float rail_v) noexcept;
    void set_deadband(float left_duty, float right_duty) noexcept;
    void set_slew_limit(float max_duty_per_sec) noexcept;
    // Opposite volts needed before a wheel reverses (see tuning::motor_reverse_volts).
    void set_reverse_threshold(float volts) noexcept;

    motor_step_output apply_wheel_targets(const core::wheel_target& target,
                                          float left_volts_cmd,
                                          float right_volts_cmd,
                                          float dt_s,
                                          uint64_t now_us,
                                          bool freeze_left_integrator,
                                          bool freeze_right_integrator) noexcept;

    void step(uint64_t now_us) noexcept;
    core::health_report health() const noexcept;
    void safe() noexcept;

    core::dir_state applied_left_dir() const noexcept { return applied_left_dir_; }
    core::dir_state applied_right_dir() const noexcept { return applied_right_dir_; }
    float last_left_duty() const noexcept { return current_left_duty_; }
    float last_right_duty() const noexcept { return current_right_duty_; }

private:
    core::dir_state desired_dir_from_cmd(float speed_cmd, float volts_cmd, core::dir_state current_dir) const noexcept;

    pwm_output* left_pwm_{nullptr};
    pwm_output* right_pwm_{nullptr};
    core::mailbox<core::dir_request>* dir_req_out_{nullptr};
    core::mailbox<core::dir_applied>* dir_applied_in_{nullptr};

    float rail_voltage_v_{6.0f};
    float deadband_left_{0.0f};
    float deadband_right_{0.0f};
    float max_duty_slew_per_s_{8.0f};
    float reverse_threshold_v_{0.8f};

    float current_left_duty_{0.0f};
    float current_right_duty_{0.0f};

    core::dir_state applied_left_dir_{core::dir_state::dir_coast};
    core::dir_state applied_right_dir_{core::dir_state::dir_coast};
    core::dir_state pending_left_dir_{core::dir_state::dir_coast};
    core::dir_state pending_right_dir_{core::dir_state::dir_coast};

    bool awaiting_left_dir_{false};
    bool awaiting_right_dir_{false};
    uint32_t next_req_id_{1u};
    uint32_t active_req_id_{0u};
    uint64_t req_issued_us_{0ULL};
    uint64_t last_update_us_{0ULL};

    core::health_state state_{core::health_state::health_failed};
    uint32_t error_count_{0u};
    uint32_t drop_count_{0u};
};

}  // namespace perabot::drivers
