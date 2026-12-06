#include "lidar.h"

#include <cmath>
#include <cstring>

#include "crc.h"
#include "units.h"

namespace perabot::drivers {

namespace {

constexpr size_t k_read_chunk = 64u;
constexpr float k_deg_to_rad = 3.14159265358979323846f / 180.0f;
constexpr uint64_t k_rpm_pi_period_us = 20000ULL;
constexpr uint64_t k_no_pkt_timeout_us = 2000000ULL;
constexpr uint64_t k_stale_pkt_us = 300000ULL;

bool is_lidar_checksum_valid(const uint8_t* pkt, size_t len) noexcept {
    if (pkt == nullptr || len < 2u) {
        return false;
    }
    const uint16_t received = static_cast<uint16_t>(
        static_cast<uint16_t>(pkt[len - 2u]) | (static_cast<uint16_t>(pkt[len - 1u]) << 8));
    return core::lidar_checksum15(pkt) == received;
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

void lidar_driver::set_motor_enabled(bool on) noexcept {
    if (on == motor_on_) return;
    motor_on_ = on;
    rpm_integral_ = 0.0f;
    last_rpm_pi_us_ = 0ULL;
    measured_rpm_ = 0.0f;
    if (on) {
        stopped_for_safety_ = false;
        last_good_pkt_us_ = 0ULL;
        state_ = core::health_state::health_ok;
        motor_duty01_ = 0.50f;
    } else {
        motor_duty01_ = 0.0f;
    }
    if (motor_pwm_ != nullptr) (void)motor_pwm_->set_duty(motor_duty01_);
}

void lidar_driver::update_rpm_pi(uint64_t now_us) noexcept {
    if (motor_pwm_ == nullptr || stopped_for_safety_ || !motor_on_) {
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

    if (motor_on_ && last_good_pkt_us_ > 0ULL && now_us >= last_good_pkt_us_) {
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
