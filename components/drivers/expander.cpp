#include "expander.h"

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

bool expander_driver::set_qtr_led(bool on) noexcept {
    constexpr uint8_t k_mask = config::pins::mcp_qtr_led_bit;
    shadow_porta_ = on ? static_cast<uint8_t>(shadow_porta_ | k_mask)
                       : static_cast<uint8_t>(shadow_porta_ & static_cast<uint8_t>(~k_mask));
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
    dir_to_pins(req.left_dir, k_left_in1_mask, k_left_in2_mask, shadow_portb_);
    dir_to_pins(req.right_dir, k_right_in1_mask, k_right_in2_mask, shadow_portb_);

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
        shadow_portb_ & static_cast<uint8_t>(~(k_left_in1_mask | k_left_in2_mask | k_right_in1_mask | k_right_in2_mask)));
    if (bus_ != nullptr) {
        (void)bus_->write_reg(addr_, k_olata, &shadow_porta_, 1u);
        (void)bus_->write_reg(addr_, k_olatb, &shadow_portb_, 1u);
    }
}

}  // namespace perabot::drivers
