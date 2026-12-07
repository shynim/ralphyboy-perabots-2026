#pragma once

#include <cstdint>

#include "types.h"

namespace perabot::estimation {

class pose_estimator {
public:
    static constexpr float k_max_corr_pos_m = 0.005f;       // 5 mm per tick
    static constexpr float k_max_corr_angle_deg = 0.5f;     // 0.5 deg per tick
    static constexpr float k_slip_rate_diff_radps = 0.65f;
    static constexpr uint64_t k_slip_window_us = 100000ULL; // 100 ms

    pose_estimator() noexcept;

    void init(const core::pose& initial_pose,
              float track_m,
              float imu_yaw_offset_rad,
              float imu_delay_ms) noexcept;

    core::pose step(float dt_sec,
                    const core::wheel_sample& wheels,
                    const core::imu_sample& imu,
                    const core::pose_correction* corr,
                    uint64_t now_us) noexcept;

    core::pose latest() const noexcept;

    // Metres per encoder count, per wheel (pi x diameter / cpr). Once set, distance and the encoder turn rate
    // come from the counts themselves, exact whatever speed filter the encoder driver uses. Not set (tests,
    // old benches): from the wheel_sample speeds x dt as before.
    void set_wheel_scale(float m_per_count_left, float m_per_count_right) noexcept;

private:
    core::pose state_{};
    float track_m_{0.122f};
    float m_per_count_l_{0.0f};
    float m_per_count_r_{0.0f};
    float imu_yaw_offset_rad_{0.0f};
    float imu_delay_us_{0.0f};

    bool has_prev_wheel_{false};
    int32_t prev_left_count_{0};
    int32_t prev_right_count_{0};

    bool has_imu_{false};
    uint32_t last_imu_seq_{0};
    float last_unwrapped_imu_yaw_{0.0f};
    uint64_t last_imu_stamp_us_{0};

    uint64_t slip_accum_us_{0};
    uint32_t last_applied_corr_seq_{0};
    bool has_applied_corr_{false};
    // What is left of the newest correction: applied in clamped steps, one per tick, until none is left.
    float corr_left_dx_m_{0.0f};
    float corr_left_dy_m_{0.0f};
    float corr_left_da_rad_{0.0f};
};

}  // namespace perabot::estimation
