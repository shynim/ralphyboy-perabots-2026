#include "line.h"

#include "timing.h"
#include "tuning.h"

namespace perabot::drivers {

namespace timing = config::timing;
namespace tuning = config::tuning;

bool line_driver::init(hal::rc_pins* pins, hal::edge_timer* const* channels, uint8_t count) noexcept {
    state_ = core::health_state::health_failed;
    pins_ = pins;
    count_ = (count > k_line_channels) ? k_line_channels : count;
    busy_ = false;
    fresh_ = false;
    latest_ = core::line_sample{};
    if (pins_ == nullptr || channels == nullptr || count_ == 0u) return false;
    for (uint8_t i = 0u; i < count_; ++i) {
        ch_[i] = channels[i];
        if (ch_[i] == nullptr) return false;
    }
    state_ = core::health_state::health_ok;
    return true;
}

void line_driver::step(uint64_t now_us) noexcept {
    if (state_ == core::health_state::health_failed) return;
    if (busy_) {
        if (now_us - release_us_ < tuning::qtr_max_pulse_us) return;
        finish(now_us);  // then straight into the next read if one is due
    }
    if (now_us - last_start_us_ < timing::qtr_read_period_us) return;
    last_start_us_ = now_us;
    // Armed before the charge: the pins read high while driven (input stays on), so the only fall is the discharge.
    for (uint8_t i = 0u; i < count_; ++i) ch_[i]->arm(now_us);
    release_us_ = pins_->charge_and_release(static_cast<uint32_t>(timing::qtr_charge_pulse_us));
    busy_ = true;
}

void line_driver::finish(uint64_t now_us) noexcept {
    busy_ = false;
    core::line_sample s{};
    s.timestamp_us = release_us_;
    s.seq = latest_.seq + 1u;
    s.status = core::sample_status::ok;
    for (uint8_t i = 0u; i < count_; ++i) {
        ch_[i]->disarm();  // first: no ISR write while polling
        uint64_t fall_us = 0ULL;
        uint32_t t_us = tuning::qtr_max_pulse_us;  // no fall = darker than the window
        if (ch_[i]->poll_fall_time(fall_us)) {
            const uint64_t d = (fall_us > release_us_) ? fall_us - release_us_ : 0ULL;
            if (d < t_us) t_us = static_cast<uint32_t>(d);
        }
        s.raw_us[i] = static_cast<uint16_t>(t_us);
    }
    if (fresh_) drop_count_ += 1u;  // the previous read was never taken
    latest_ = s;
    fresh_ = true;
    last_ok_us_ = now_us;
}

bool line_driver::take(core::line_sample& out) noexcept {
    if (!fresh_) return false;
    out = latest_;
    fresh_ = false;
    return true;
}

core::health_report line_driver::health() const noexcept {
    core::health_report rep{};
    rep.dev_id = core::device_id::dev_line;
    rep.state = state_;
    rep.last_sample_us = last_ok_us_;
    rep.error_count = error_count_;
    rep.drop_count = drop_count_;
    return rep;
}

void line_driver::safe() noexcept {
    for (uint8_t i = 0u; i < count_; ++i) {
        if (ch_[i] != nullptr) ch_[i]->disarm();
    }
    busy_ = false;
}

}  // namespace perabot::drivers
