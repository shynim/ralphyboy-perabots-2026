from pathlib import Path

ROOT = Path(".")

FILES: dict[str, str] = {
    "components/drivers/include/driver_io.h": """#pragma once

#include "capture.h"
#include "i2c.h"
#include "pcnt.h"
#include "pwm.h"
#include "uart.h"

namespace perabot::drivers {

using timestamped_byte = perabot::hal::timestamped_byte;
using byte_source = perabot::hal::byte_source;
using register_bus = perabot::hal::register_bus;
using pulse_counter = perabot::hal::pulse_counter;
using pwm_output = perabot::hal::pwm_output;
using edge_timer = perabot::hal::edge_timer;

}  // namespace perabot::drivers
""",
    "components/drivers/expander.cpp": """#include "expander.h"

#include "geometry.h"
#include "pins.h"
#include "timing.h"

namespace perabot::drivers {

namespace {

void dir_to_pins(core::dir_state dir, uint8_t pin1_mask, uint8_t pin2_mask, uint8_t& portb) noexcept {
    portb = static_cast<uint8_t>(portb & static_cast<uint8_t>(~(pin1_mask | pin2_mask)));
    if (dir == core::dir_state::dir_fwd) {
        portb = static_cast<uint8_t>(portb | pin1_mask);
    } else if (dir == core::dir_state::dir_rev) {
        portb = static_cast<uint8_t>(portb | pin2_mask);
    } else if (dir == core::dir_state::dir_brake) {
        portb = static_cast<uint8_t>(portb | pin1_mask | pin2_mask);
    }
}

}  // namespace

bool expander_driver::init(register_bus* bus,
                           uint8_t addr,
                           uint8_t iodira_mask,
                           uint8_t iodirb_mask) noexcept {
    if (bus == nullptr) {
        state_ = core::health_state::health_failed;
        return false;
    }
    bus_ = bus;
    addr_ = addr;
    iodira_mask_ = iodira_mask;
    iodirb_mask_ = iodirb_mask;

    shadow_porta_ = 0u;
    shadow_portb_ = 0u;

    if (!bus_->write_reg(addr_, k_olata, &shadow_porta_, 1u) ||
        !bus_->write_reg(addr_, k_olatb, &shadow_portb_, 1u) ||
        !bus_->write_reg(addr_, k_iodira, &iodira_mask_, 1u) ||
        !bus_->write_reg(addr_, k_iodirb, &iodirb_mask_, 1u)) {
        error_count_ += 1u;
        state_ = core::health_state::health_failed;
        return false;
    }

    last_ok_us_ = 0ULL;
    last_check_us_ = 0ULL;
    consecutive_failures_ = 0u;
    state_ = core::health_state::health_ok;
    return true;
}

bool expander_driver::flush_outputs() noexcept {
    if (bus_ == nullptr) {
        return false;
    }
    if (!bus_->write_reg(addr_, k_olata, &shadow_porta_, 1u) ||
        !bus_->write_reg(addr_, k_olatb, &shadow_portb_, 1u)) {
        error_count_ += 1u;
        consecutive_failures_ += 1u;
        return false;
    }
    consecutive_failures_ = 0u;
    return true;
}

bool expander_driver::verify_and_recover(uint64_t now_us) noexcept {
    if (bus_ == nullptr) {
        return false;
    }
    uint8_t read_iodira = 0u;
    uint8_t read_iodirb = 0u;
    uint8_t read_olata = 0u;
    uint8_t read_olatb = 0u;
    uint8_t read_gpiob = 0u;

    const bool ok = bus_->read_reg(addr_, k_iodira, &read_iodira, 1u) &&
                      bus_->read_reg(addr_, k_iodirb, &read_iodirb, 1u) &&
                      bus_->read_reg(addr_, k_olata, &read_olata, 1u) &&
                      bus_->read_reg(addr_, k_olatb, &read_olatb, 1u) &&
                      bus_->read_reg(addr_, k_gpiob, &read_gpiob, 1u);

    if (!ok) {
        error_count_ += 1u;
        consecutive_failures_ += 1u;
        if (consecutive_failures_ >= 3u) {
            safe();
            if (bus_->recover_bus()) {
                shadow_porta_ = 0u;
                shadow_portb_ = 0u;
                if (bus_->write_reg(addr_, k_olata, &shadow_porta_, 1u) &&
                    bus_->write_reg(addr_, k_olatb, &shadow_portb_, 1u) &&
                    bus_->write_reg(addr_, k_iodira, &iodira_mask_, 1u) &&
                    bus_->write_reg(addr_, k_iodirb, &iodirb_mask_, 1u)) {
                    consecutive_failures_ = 0u;
                    last_ok_us_ = now_us;
                    state_ = core::health_state::health_degraded;
                    return true;
                }
            }
            state_ = core::health_state::health_failed;
            return false;
        }
        state_ = core::health_state::health_degraded;
        return false;
    }

    last_port_b_ = read_gpiob;

    if (read_iodira != iodira_mask_ || read_iodirb != iodirb_mask_ ||
        read_olata != shadow_porta_ || read_olatb != shadow_portb_) {
        error_count_ += 1u;
        const uint8_t saved_a = shadow_porta_;
        const uint8_t saved_b = shadow_portb_;
        shadow_porta_ = 0u;
        shadow_portb_ = 0u;
        (void)bus_->write_reg(addr_, k_olata, &shadow_porta_, 1u);
        (void)bus_->write_reg(addr_, k_olatb, &shadow_portb_, 1u);
        (void)bus_->write_reg(addr_, k_iodira, &iodira_mask_, 1u);
        (void)bus_->write_reg(addr_, k_iodirb, &iodirb_mask_, 1u);
        shadow_porta_ = saved_a;
        shadow_portb_ = saved_b;
        if (!flush_outputs()) {
            state_ = core::health_state::health_failed;
            return false;
        }
        state_ = core::health_state::health_degraded;
    } else if (state_ != core::health_state::health_failed) {
        state_ = core::health_state::health_ok;
    }

    last_ok_us_ = now_us;
    return true;
}

bool expander_driver::set_trigger(uint8_t sonar_idx, bool high) noexcept {
    if (sonar_idx >= config::geometry::sonar_count) {
        return false;
    }
    const uint8_t mask = static_cast<uint8_t>(1u << sonar_idx);
    if (high) {
        shadow_porta_ = static_cast<uint8_t>(shadow_porta_ | mask);
    } else {
        shadow_porta_ = static_cast<uint8_t>(shadow_porta_ & static_cast<uint8_t>(~mask));
    }
    if (!flush_outputs()) {
        state_ = (consecutive_failures_ >= 3u) ? core::health_state::health_failed
                                               : core::health_state::health_degraded;
        return false;
    }
    return true;
}

bool expander_driver::set_stby(bool enabled) noexcept {
    if (enabled) {
        shadow_porta_ = static_cast<uint8_t>(shadow_porta_ | k_stby_mask);
    } else {
        shadow_porta_ = static_cast<uint8_t>(shadow_porta_ & static_cast<uint8_t>(~k_stby_mask));
    }
    if (!flush_outputs()) {
        state_ = (consecutive_failures_ >= 3u) ? core::health_state::health_failed
                                               : core::health_state::health_degraded;
        return false;
    }
    return true;
}

bool expander_driver::apply_direction(const core::dir_request& req,
                                      core::dir_applied& applied_out,
                                      uint64_t now_us) noexcept {
    dir_to_pins(req.left_dir, k_ain1_mask, k_ain2_mask, shadow_portb_);
    dir_to_pins(req.right_dir, k_bin1_mask, k_bin2_mask, shadow_portb_);

    const bool ok = flush_outputs();
    applied_out.req_id = req.req_id;
    applied_out.applied_time_us = now_us;
    applied_out.left_dir = req.left_dir;
    applied_out.right_dir = req.right_dir;
    applied_out.ok = ok;

    if (!ok) {
        state_ = (consecutive_failures_ >= 3u) ? core::health_state::health_failed
                                               : core::health_state::health_degraded;
        return false;
    }
    last_ok_us_ = now_us;
    return true;
}

void expander_driver::step(uint64_t now_us) noexcept {
    if (bus_ == nullptr) {
        state_ = core::health_state::health_failed;
        return;
    }
    if (last_check_us_ == 0ULL ||
        (now_us >= last_check_us_ && (now_us - last_check_us_) >= 100000ULL)) {
        last_check_us_ = now_us;
        (void)verify_and_recover(now_us);
    }
}

core::health_report expander_driver::health() const noexcept {
    core::health_report rep{};
    rep.dev_id = core::device_id::dev_expander;
    rep.state = state_;
    rep.last_sample_us = last_ok_us_;
    rep.error_count = error_count_;
    rep.drop_count = drop_count_;
    return rep;
}

void expander_driver::safe() noexcept {
    shadow_porta_ = static_cast<uint8_t>(shadow_porta_ & static_cast<uint8_t>(~k_stby_mask));
    shadow_portb_ = static_cast<uint8_t>(
        shadow_portb_ & static_cast<uint8_t>(~(k_ain1_mask | k_ain2_mask | k_bin1_mask | k_bin2_mask)));
    if (bus_ != nullptr) {
        (void)bus_->write_reg(addr_, k_olata, &shadow_porta_, 1u);
        (void)bus_->write_reg(addr_, k_olatb, &shadow_portb_, 1u);
    }
}

}  // namespace perabot::drivers
""",
    "components/drivers/imu.cpp": """#include "imu.h"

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
""",
    "components/drivers/lidar.cpp": """#include "lidar.h"

#include <cmath>
#include <cstring>

#include "crc.h"
#include "units.h"

namespace perabot::drivers {

namespace {

constexpr size_t k_read_chunk = 256u;
constexpr float k_deg_to_rad = 3.14159265358979323846f / 180.0f;
constexpr uint64_t k_rpm_pi_period_us = 20000ULL;
constexpr uint64_t k_no_pkt_timeout_us = 2000000ULL;
constexpr uint64_t k_stale_pkt_us = 300000ULL;

bool is_lidar_checksum_valid(const uint8_t* pkt, size_t len) noexcept {
    if (pkt == nullptr || len < 2u) {
        return false;
    }
    return core::lidar_checksum8(pkt) == pkt[len - 1u];
}

}  // namespace

bool lidar_driver::init(byte_source* uart,
                        pwm_output* motor_pwm,
                        core::triple_buffer<core::lidar_sector>* sector_out,
                        core::mailbox<core::obstacle_summary>* obs_out) noexcept {
    if (uart == nullptr) {
        state_ = core::health_state::health_failed;
        return false;
    }
    uart_ = uart;
    motor_pwm_ = motor_pwm;
    sector_out_ = sector_out;
    obs_out_ = obs_out;

    pkt_idx_ = 0u;
    work_sector_ = core::lidar_sector{};
    latest_sector_ = core::lidar_sector{};
    latest_obs_ = core::obstacle_summary{};

    measured_rpm_ = 0.0f;
    motor_duty01_ = 0.50f;
    rpm_integral_ = 0.0f;
    last_rpm_pi_us_ = 0ULL;
    last_good_pkt_us_ = 0ULL;
    last_step_us_ = 0ULL;
    good_packets_ = 0u;
    bad_packets_ = 0u;
    error_count_ = 0u;
    drop_count_ = 0u;
    stopped_for_safety_ = false;
    state_ = core::health_state::health_ok;

    if (motor_pwm_ != nullptr) {
        (void)motor_pwm_->set_duty(motor_duty01_);
    }
    return true;
}

void lidar_driver::set_angle_calib(float angle_offset_rad, float direction_sign) noexcept {
    angle_offset_rad_ = angle_offset_rad;
    direction_sign_ = (direction_sign < 0.0f) ? -1.0f : 1.0f;
}

void lidar_driver::publish_sector(uint64_t now_us) noexcept {
    if (work_sector_.point_count == 0u) {
        return;
    }
    work_sector_.end_time_us = now_us;
    work_sector_.rpm = measured_rpm_;
    latest_sector_ = work_sector_;

    if (sector_out_ != nullptr) {
        core::lidar_sector& dst = sector_out_->acquire_write();
        dst = latest_sector_;
        sector_out_->publish();
    }

    recompute_obstacle_summary(now_us);
    work_sector_ = core::lidar_sector{};
}

void lidar_driver::recompute_obstacle_summary(uint64_t now_us) noexcept {
    core::obstacle_summary obs{};
    obs.timestamp_us = now_us;
    obs.seq = latest_sector_.packet_count;
    obs.status = core::sample_status::ok;
    obs.min_front_range_m = 100.0f;
    bool any_front = false;

    for (size_t s = 0u; s < 8u; ++s) {
        obs.sector_min_range_m[s] = 100.0f;
        obs.sector_valid[s] = false;
    }

    for (uint16_t i = 0u; i < latest_sector_.point_count; ++i) {
        const uint8_t flg = latest_sector_.flags[i];
        const bool valid_point = (flg & 0x01u) != 0u;
        const float r = latest_sector_.range_m[i];
        if (!valid_point || r < 0.15f || r > 6.0f) {
            continue;
        }
        const float ang = core::wrap_angle_rad(latest_sector_.angle_rad[i]);
        float norm_ang = ang;
        if (norm_ang < 0.0f) {
            norm_ang += 6.2831853071795864769f;
        }
        const size_t bin = static_cast<size_t>(norm_ang / (6.2831853071795864769f / 8.0f)) % 8u;
        if (!obs.sector_valid[bin] || r < obs.sector_min_range_m[bin]) {
            obs.sector_min_range_m[bin] = r;
            obs.sector_valid[bin] = true;
        }

        if (std::fabs(ang) <= 0.39269908f) {
            if (!any_front || r < obs.min_front_range_m) {
                obs.min_front_range_m = r;
                any_front = true;
            }
        }
    }

    if (!any_front) {
        obs.min_front_range_m = 0.0f;
    }

    latest_obs_ = obs;
    if (obs_out_ != nullptr) {
        obs_out_->write(latest_obs_);
    }
}

void lidar_driver::decode_packet(uint64_t pkt_time_us) noexcept {
    if (!is_lidar_checksum_valid(pkt_buf_, k_pkt_len)) {
        bad_packets_ += 1u;
        error_count_ += 1u;
        state_ = core::health_state::health_degraded;
        return;
    }

    const uint8_t idx_raw = pkt_buf_[1];
    if (idx_raw < 0xA0u || idx_raw > 0xF9u) {
        bad_packets_ += 1u;
        error_count_ += 1u;
        state_ = core::health_state::health_degraded;
        return;
    }

    good_packets_ += 1u;
    last_good_pkt_us_ = pkt_time_us;
    stopped_for_safety_ = false;
    state_ = core::health_state::health_ok;

    const uint16_t speed_x64 = static_cast<uint16_t>(pkt_buf_[2]) |
                                (static_cast<uint16_t>(pkt_buf_[3]) << 8);
    measured_rpm_ = static_cast<float>(speed_x64) / 64.0f;

    const uint8_t base_idx = static_cast<uint8_t>(idx_raw - 0xA0u);
    if (work_sector_.point_count == 0u) {
        work_sector_.start_time_us = pkt_time_us;
    }

    if (work_sector_.packet_count < config::tuning::max_sector_packets) {
        work_sector_.packet_time_us[work_sector_.packet_count] = pkt_time_us;
        work_sector_.packet_count += 1u;
    }

    for (uint8_t k = 0u; k < 4u; ++k) {
        if (work_sector_.point_count >= config::tuning::max_sector_points) {
            break;
        }
        const size_t off = static_cast<size_t>(4u + k * 4u);
        const uint8_t b0 = pkt_buf_[off];
        const uint8_t b1 = pkt_buf_[off + 1u];
        const bool invalid_flag = (b1 & 0x80u) != 0u;
        const bool weak_flag = (b1 & 0x40u) != 0u;
        const uint16_t dist_mm = static_cast<uint16_t>(b0) |
                                 (static_cast<uint16_t>(b1 & 0x3Fu) << 8);
        const float range_m = static_cast<float>(dist_mm) * 0.001f;

        const float deg = static_cast<float>(static_cast<int>(base_idx) * 4 + static_cast<int>(k));
        const float angle_rad = core::wrap_angle_rad(
            direction_sign_ * (deg * k_deg_to_rad) + angle_offset_rad_);

        uint8_t flags = 0u;
        if (!invalid_flag && range_m >= 0.15f && range_m <= 6.0f) {
            flags = static_cast<uint8_t>(flags | 0x01u);
        }
        if (weak_flag) {
            flags = static_cast<uint8_t>(flags | 0x02u);
        }

        const uint16_t pt_idx = work_sector_.point_count;
        work_sector_.range_m[pt_idx] = range_m;
        work_sector_.angle_rad[pt_idx] = angle_rad;
        work_sector_.flags[pt_idx] = flags;
        work_sector_.point_count += 1u;
    }

    if (work_sector_.point_count >= 90u || work_sector_.packet_count >= 23u) {
        publish_sector(pkt_time_us);
    }
}

void lidar_driver::consume_byte(uint8_t b, uint64_t byte_time_us) noexcept {
    if (pkt_idx_ == 0u) {
        if (b == k_start_byte) {
            pkt_buf_[0] = b;
            pkt_idx_ = 1u;
            pkt_start_us_ = byte_time_us;
        }
        return;
    }

    pkt_buf_[pkt_idx_++] = b;
    if (pkt_idx_ == k_pkt_len) {
        if (is_lidar_checksum_valid(pkt_buf_, k_pkt_len)) {
            decode_packet(pkt_start_us_);
            pkt_idx_ = 0u;
        } else {
            bad_packets_ += 1u;
            error_count_ += 1u;
            state_ = core::health_state::health_degraded;
            size_t next_start = 0u;
            for (size_t i = 1u; i < k_pkt_len; ++i) {
                if (pkt_buf_[i] == k_start_byte) {
                    next_start = i;
                    break;
                }
            }
            if (next_start > 0u) {
                const size_t rem = k_pkt_len - next_start;
                std::memmove(pkt_buf_, &pkt_buf_[next_start], rem);
                pkt_idx_ = rem;
            } else {
                pkt_idx_ = 0u;
            }
        }
    }
}

void lidar_driver::update_rpm_pi(uint64_t now_us) noexcept {
    if (motor_pwm_ == nullptr || stopped_for_safety_) {
        return;
    }
    if (last_rpm_pi_us_ == 0ULL) {
        last_rpm_pi_us_ = now_us;
        return;
    }
    if (now_us < last_rpm_pi_us_ || (now_us - last_rpm_pi_us_) < k_rpm_pi_period_us) {
        return;
    }
    const float dt_s = static_cast<float>(now_us - last_rpm_pi_us_) * 1e-6f;
    last_rpm_pi_us_ = now_us;

    const float err = k_target_rpm - measured_rpm_;
    rpm_integral_ = core::clamp_float(rpm_integral_ + err * dt_s, -200.0f, 200.0f);
    const float raw_duty = 0.50f + k_rpm_kp * err + k_rpm_ki * rpm_integral_;
    motor_duty01_ = core::clamp_float(raw_duty, 0.0f, 1.0f);
    (void)motor_pwm_->set_duty(motor_duty01_);
}

void lidar_driver::step(uint64_t now_us) noexcept {
    last_step_us_ = now_us;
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

    if (work_sector_.point_count > 0u &&
        now_us >= work_sector_.start_time_us &&
        (now_us - work_sector_.start_time_us) >= 50000ULL) {
        publish_sector(now_us);
    }

    update_rpm_pi(now_us);

    if (last_good_pkt_us_ > 0ULL && now_us >= last_good_pkt_us_) {
        const uint64_t age_us = now_us - last_good_pkt_us_;
        if (age_us > k_no_pkt_timeout_us) {
            state_ = core::health_state::health_failed;
            stopped_for_safety_ = true;
            motor_duty01_ = 0.0f;
            if (motor_pwm_ != nullptr) {
                (void)motor_pwm_->set_duty(0.0f);
            }
        } else if (age_us > k_stale_pkt_us && state_ == core::health_state::health_ok) {
            state_ = core::health_state::health_degraded;
        }
    }
}

core::health_report lidar_driver::health() const noexcept {
    core::health_report rep{};
    rep.dev_id = core::device_id::dev_lidar;
    rep.state = state_;
    rep.last_sample_us = last_good_pkt_us_;
    rep.error_count = error_count_;
    rep.drop_count = drop_count_;
    return rep;
}

void lidar_driver::safe() noexcept {
    stopped_for_safety_ = true;
    motor_duty01_ = 0.0f;
    rpm_integral_ = 0.0f;
    if (motor_pwm_ != nullptr) {
        (void)motor_pwm_->set_duty(0.0f);
        motor_pwm_->force_low_immediate();
    }
}

}  // namespace perabot::drivers
""",
}


def main() -> None:
    for rel, content in FILES.items():
        p = ROOT / Path(rel)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(content, encoding="utf-8")
        print(f"Updated {rel}")
    print("\nAll 4 driver/IO files updated! You can now run `idf.py build` and `idf.py flash monitor` for the L0 test.")


if __name__ == "__main__":
    main()