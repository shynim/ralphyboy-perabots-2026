#include "imu.h"

#include <cstring>

#include "crc.h"
#include "units.h"

namespace perabot::drivers {

namespace {

constexpr size_t k_read_chunk = 128u;
constexpr float k_deg_to_rad = 3.14159265358979323846f / 180.0f;
constexpr float k_rvc_angle_scale_deg = 0.01f;
constexpr float k_rvc_accel_scale_mps2 = 0.001f;

int16_t read_le16(const uint8_t* p) noexcept {
    const uint16_t u = static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
    return static_cast<int16_t>(u);
}

}  // namespace

bool imu_driver::init(byte_source* uart, core::mailbox<core::imu_sample>* out_mailbox) noexcept {
    if (uart == nullptr) {
        state_ = core::health_state::health_failed;
        return false;
    }
    uart_ = uart;
    out_mailbox_ = out_mailbox;
    frame_idx_ = 0u;
    has_prev_yaw_ = false;
    has_prev_index_ = false;
    unwrapped_yaw_rad_ = 0.0f;
    seq_ = 0u;
    latest_ = core::imu_sample{};
    state_ = core::health_state::health_ok;
    return true;
}

void imu_driver::set_calibration(float yaw_offset_rad, float delay_ms, float yaw_sign) noexcept {
    yaw_offset_rad_ = yaw_offset_rad;
    delay_ms_ = delay_ms;
    yaw_sign_ = (yaw_sign < 0.0f) ? -1.0f : 1.0f;
}

void imu_driver::decode_frame(uint64_t frame_time_us) noexcept {
    const uint8_t expected_csum = core::rvc_checksum8(frame_buf_);
    if (expected_csum != frame_buf_[k_frame_len - 1u]) {
        error_count_ += 1u;
        state_ = core::health_state::health_degraded;
        return;
    }

    const uint8_t index = frame_buf_[2];
    if (has_prev_index_) {
        const uint8_t expected = static_cast<uint8_t>(prev_index_ + 1u);
        if (index != expected) {
            const uint8_t missed = static_cast<uint8_t>(index - expected);
            drop_count_ += static_cast<uint32_t>(missed);
        }
    }
    prev_index_ = index;
    has_prev_index_ = true;

    const float yaw_deg = static_cast<float>(read_le16(&frame_buf_[3])) * k_rvc_angle_scale_deg;
    const float pitch_deg = static_cast<float>(read_le16(&frame_buf_[5])) * k_rvc_angle_scale_deg;
    const float roll_deg = static_cast<float>(read_le16(&frame_buf_[7])) * k_rvc_angle_scale_deg;

    const float ax_mps2 = static_cast<float>(read_le16(&frame_buf_[9])) * k_rvc_accel_scale_mps2;
    const float ay_mps2 = static_cast<float>(read_le16(&frame_buf_[11])) * k_rvc_accel_scale_mps2;
    const float az_mps2 = static_cast<float>(read_le16(&frame_buf_[13])) * k_rvc_accel_scale_mps2;

    const float raw_yaw_rad = yaw_sign_ * yaw_deg * k_deg_to_rad;
    if (!has_prev_yaw_) {
        has_prev_yaw_ = true;
        prev_raw_yaw_rad_ = raw_yaw_rad;
        unwrapped_yaw_rad_ = raw_yaw_rad;
    } else {
        const float delta = core::wrap_angle_rad(raw_yaw_rad - prev_raw_yaw_rad_);
        unwrapped_yaw_rad_ += delta;
        prev_raw_yaw_rad_ = raw_yaw_rad;
    }

    const int64_t delay_us = static_cast<int64_t>(delay_ms_ * 1000.0f);
    const int64_t stamped_i64 = static_cast<int64_t>(frame_time_us) - delay_us;
    const uint64_t stamped_us = (stamped_i64 > 0) ? static_cast<uint64_t>(stamped_i64) : 0ULL;

    core::imu_sample sample{};
    sample.timestamp_us = stamped_us;
    sample.seq = ++seq_;
    sample.status = core::sample_status::ok;
    sample.yaw_rad = unwrapped_yaw_rad_ + yaw_offset_rad_;
    sample.pitch_rad = pitch_deg * k_deg_to_rad;
    sample.roll_rad = roll_deg * k_deg_to_rad;
    sample.accel_x = ax_mps2;
    sample.accel_y = ay_mps2;
    sample.accel_z = az_mps2;
    sample.frame_index = index;

    latest_ = sample;
    state_ = core::health_state::health_ok;

    if (out_mailbox_ != nullptr) {
        out_mailbox_->write(latest_);
    }
}

void imu_driver::consume_byte(uint8_t b, uint64_t byte_time_us) noexcept {
    if (frame_idx_ == 0u) {
        if (b == k_hdr0) {
            frame_buf_[0] = b;
            frame_idx_ = 1u;
            frame_start_us_ = byte_time_us;
        }
        return;
    }

    if (frame_idx_ == 1u) {
        if (b == k_hdr1) {
            frame_buf_[1] = b;
            frame_idx_ = 2u;
        } else if (b == k_hdr0) {
            frame_buf_[0] = b;
            frame_idx_ = 1u;
            frame_start_us_ = byte_time_us;
        } else {
            frame_idx_ = 0u;
        }
        return;
    }

    frame_buf_[frame_idx_++] = b;
    if (frame_idx_ == k_frame_len) {
        decode_frame(frame_start_us_);
        frame_idx_ = 0u;
    }
}

void imu_driver::step(uint64_t now_us) noexcept {
    if (uart_ == nullptr) {
        state_ = core::health_state::health_failed;
        return;
    }

    drop_count_ += uart_->overflow_count();

    timestamped_byte buf[k_read_chunk]{};
    for (;;) {
        const size_t n = uart_->read(buf, k_read_chunk, now_us);
        if (n == 0u) {
            break;
        }
        for (size_t i = 0u; i < n; ++i) {
            consume_byte(buf[i].byte, buf[i].time_us);
        }
    }

    if (latest_.timestamp_us > 0ULL && now_us >= latest_.timestamp_us &&
        (now_us - latest_.timestamp_us) > 50000ULL) {
        state_ = core::health_state::health_degraded;
    }
}

core::health_report imu_driver::health() const noexcept {
    core::health_report rep{};
    rep.dev_id = core::device_id::dev_imu;
    rep.state = state_;
    rep.last_sample_us = latest_.timestamp_us;
    rep.error_count = error_count_;
    rep.drop_count = drop_count_;
    return rep;
}

void imu_driver::safe() noexcept {
    frame_idx_ = 0u;
    latest_.status = core::sample_status::stale;
}

}  // namespace perabot::drivers
