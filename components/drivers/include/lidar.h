#pragma once

#include <cstddef>
#include <cstdint>

#include "driver_io.h"
#include "mailbox.h"
#include "triple_buffer.h"
#include "tuning.h"
#include "types.h"

namespace perabot::drivers {

class lidar_driver {
public:
    static constexpr size_t k_pkt_len = 22u;
    static constexpr uint8_t k_start_byte = 0xFAu;
    static constexpr float k_target_rpm = config::tuning::lidar_target_rpm;
    static constexpr float k_rpm_kp = 0.003f;
    static constexpr float k_rpm_ki = 0.001f;

    bool init(byte_source* uart,
              pwm_output* motor_pwm,
              core::triple_buffer<core::lidar_sector>* sector_out = nullptr,
              core::mailbox<core::obstacle_summary>* obs_out = nullptr) noexcept;

    void set_angle_calib(float angle_offset_rad, float direction_sign = 1.0f) noexcept;
    // Motor on/off (on after init). Off: duty 0, no rpm loop, and the silence that follows is not a fault. On again:
    // the rpm loop starts from its open-loop duty and the silence watch restarts.
    void set_motor_enabled(bool on) noexcept;
    bool motor_enabled() const noexcept { return motor_on_; }
    void step(uint64_t now_us) noexcept;

    core::lidar_sector latest() const noexcept { return latest_sector_; }
    core::obstacle_summary latest_obstacle_summary() const noexcept { return latest_obs_; }
    float current_rpm() const noexcept { return measured_rpm_; }
    float motor_duty() const noexcept { return motor_duty01_; }
    core::health_report health() const noexcept;
    void safe() noexcept;

private:
    void consume_byte(uint8_t b, uint64_t byte_time_us) noexcept;
    void decode_packet(uint64_t pkt_time_us) noexcept;
    void publish_sector(uint64_t now_us) noexcept;
    void update_rpm_pi(uint64_t now_us) noexcept;
    void recompute_obstacle_summary(uint64_t now_us) noexcept;

    byte_source* uart_{nullptr};
    pwm_output* motor_pwm_{nullptr};
    core::triple_buffer<core::lidar_sector>* sector_out_{nullptr};
    core::mailbox<core::obstacle_summary>* obs_out_{nullptr};

    float angle_offset_rad_{0.0f};
    float direction_sign_{1.0f};

    uint8_t pkt_buf_[k_pkt_len]{};
    size_t pkt_idx_{0u};
    uint64_t pkt_start_us_{0ULL};

    core::lidar_sector work_sector_{};
    core::lidar_sector latest_sector_{};
    core::obstacle_summary latest_obs_{};

    float measured_rpm_{0.0f};
    float motor_duty01_{0.5f};
    bool motor_on_{true};
    float rpm_integral_{0.0f};
    uint64_t last_rpm_pi_us_{0ULL};
    uint64_t last_good_pkt_us_{0ULL};
    uint64_t last_step_us_{0ULL};

    uint32_t good_packets_{0u};
    uint32_t bad_packets_{0u};
    uint32_t error_count_{0u};
    uint32_t drop_count_{0u};
    core::health_state state_{core::health_state::health_failed};
    bool stopped_for_safety_{false};
};

}  // namespace perabot::drivers
