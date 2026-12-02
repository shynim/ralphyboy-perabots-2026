#pragma once

#include <cstddef>
#include <cstdint>

#include "driver_io.h"
#include "mailbox.h"
#include "types.h"

namespace perabot::drivers {

class imu_driver {
public:
    static constexpr size_t k_frame_len = 19u;
    static constexpr uint8_t k_hdr0 = 0xAAu;
    static constexpr uint8_t k_hdr1 = 0xAAu;  // BNO085 UART-RVC uses 0xAA, 0xAA header

    bool init(byte_source* uart, core::mailbox<core::imu_sample>* out_mailbox = nullptr) noexcept;
    void set_calibration(float yaw_offset_rad, float delay_ms, float yaw_sign = 1.0f) noexcept;

    void step(uint64_t now_us) noexcept;
    core::imu_sample latest() const noexcept { return latest_; }
    core::health_report health() const noexcept;
    void safe() noexcept;

private:
    void consume_byte(uint8_t b, uint64_t byte_time_us) noexcept;
    void decode_frame(uint64_t frame_time_us) noexcept;

    byte_source* uart_{nullptr};
    core::mailbox<core::imu_sample>* out_mailbox_{nullptr};

    float yaw_offset_rad_{0.0f};
    float delay_ms_{0.0f};
    float yaw_sign_{1.0f};

    uint8_t frame_buf_[k_frame_len]{};
    size_t frame_idx_{0u};
    uint64_t frame_start_us_{0ULL};

    bool has_prev_yaw_{false};
    float prev_raw_yaw_rad_{0.0f};
    float unwrapped_yaw_rad_{0.0f};

    bool has_prev_index_{false};
    uint8_t prev_index_{0u};

    uint32_t seq_{0u};
    core::imu_sample latest_{};
    core::health_state state_{core::health_state::health_failed};
    uint32_t error_count_{0u};
    uint32_t drop_count_{0u};
};

}  // namespace perabot::drivers
