#include "colour.h"

#include <cmath>

#include "tuning.h"

namespace perabot::drivers {

namespace {
// The trace: every lit phase starts from dark, so its rise and the next off phase's fall are both seen.
constexpr colour_led k_trace[colour_driver::k_trace_phases] = {
    colour_led::off, colour_led::red, colour_led::off, colour_led::green,
    colour_led::off, colour_led::blue, colour_led::off, colour_led::white};

constexpr uint16_t k_tail_ms = 100u;  // the settled value = mean of the last 100 ms of a phase

// First time from which every later reading stays within band of final.
uint16_t settle_time(const colour_phase_trace& tr, float final, float band) noexcept {
    size_t first_in = tr.count;
    for (size_t i = tr.count; i > 0u; --i) {
        if (std::fabs(static_cast<float>(tr.raw[i - 1u]) - final) > band) break;
        first_in = i - 1u;
    }
    return (first_in < tr.count) ? tr.t_ms[first_in] : 0xFFFFu;
}
}  // namespace

colour_settle colour_settle_of(const colour_phase_trace& tr) noexcept {
    colour_settle s{};
    if (tr.count < 4u) return s;
    const uint16_t t_end = tr.t_ms[tr.count - 1u];
    const uint16_t t_tail = (t_end > k_tail_ms) ? static_cast<uint16_t>(t_end - k_tail_ms) : 0u;
    float sum = 0.0f;
    float sum2 = 0.0f;
    uint32_t n = 0u;
    for (size_t i = 0u; i < tr.count; ++i) {
        if (tr.t_ms[i] < t_tail) continue;
        const float v = static_cast<float>(tr.raw[i]);
        sum += v;
        sum2 += v * v;
        ++n;
    }
    if (n < 2u) return s;
    const float mean = sum / static_cast<float>(n);
    const float var = sum2 / static_cast<float>(n) - mean * mean;
    s.sd_raw = (var > 0.0f) ? std::sqrt(var) : 0.0f;
    s.start_raw = tr.raw[0];
    s.final_raw = static_cast<uint16_t>(std::lround(mean));
    const float step = std::fabs(mean - static_cast<float>(tr.raw[0]));
    const float noise = 3.0f * s.sd_raw;
    s.t90_ms = settle_time(tr, mean, std::fmax(0.10f * step, noise));
    s.t98_ms = settle_time(tr, mean, std::fmax(0.02f * step, noise));
    s.ok = true;
    return s;
}

bool colour_driver::init(hal::AnalogIn* adc) noexcept {
    adc_ = adc;
    tracing_ = false;
    led_ = colour_led::off;
    done_ready_ = false;
    state_ = (adc_ != nullptr) ? core::health_state::health_ok : core::health_state::health_failed;
    return adc_ != nullptr;
}

void colour_driver::begin_phase(uint8_t index, uint64_t now_us) noexcept {
    cur_.led = k_trace[index];
    cur_.index = index;
    cur_.count = 0u;
    if (has_last_) {  // t = 0: the reading just before the LED switched, so the whole step is seen
        cur_.t_ms[0] = 0u;
        cur_.raw[0] = last_raw_;
        cur_.count = 1u;
    }
    led_ = cur_.led;
    phase_start_us_ = now_us;
}

void colour_driver::start_trace(uint64_t now_us, uint32_t phase_us) noexcept {
    if (adc_ == nullptr) return;
    phase_us_ = phase_us;
    done_ready_ = false;
    has_last_ = false;
    tracing_ = true;
    begin_phase(0u, now_us);
}

void colour_driver::step(uint64_t now_us) noexcept {
    if (!tracing_ || adc_ == nullptr) return;
    const uint64_t dt_us = now_us - phase_start_us_;
    uint16_t raw = 0u;
    if (adc_->read_raw(raw)) {
        last_ok_us_ = now_us;
        last_raw_ = raw;
        has_last_ = true;
        if (cur_.count < k_colour_trace_max) {
            cur_.t_ms[cur_.count] = static_cast<uint16_t>(dt_us / 1000ull);
            cur_.raw[cur_.count] = raw;
            ++cur_.count;
        }
    } else {
        ++error_count_;
    }
    if (dt_us < phase_us_) return;
    if (done_ready_) ++drop_count_;  // the last phase was not taken
    done_ = cur_;
    done_ready_ = true;
    const uint8_t next = static_cast<uint8_t>(cur_.index + 1u);
    if (next >= k_trace_phases) {
        tracing_ = false;
        led_ = colour_led::off;
        return;
    }
    begin_phase(next, now_us);
}

hal::rgb8 colour_driver::led() const noexcept {
    const uint8_t l = config::tuning::colour_led_level;
    switch (led_) {
        case colour_led::red: return hal::rgb8{l, 0u, 0u};
        case colour_led::green: return hal::rgb8{0u, l, 0u};
        case colour_led::blue: return hal::rgb8{0u, 0u, l};
        case colour_led::white: return hal::rgb8{l, l, l};
        default: return hal::rgb8{0u, 0u, 0u};
    }
}

bool colour_driver::take_phase(colour_phase_trace& out) noexcept {
    if (!done_ready_) return false;
    out = done_;
    done_ready_ = false;
    return true;
}

core::health_report colour_driver::health() const noexcept {
    core::health_report rep{};
    rep.dev_id = core::device_id::dev_colour;
    rep.state = state_;
    rep.last_sample_us = last_ok_us_;
    rep.error_count = error_count_;
    rep.drop_count = drop_count_;
    return rep;
}

void colour_driver::safe() noexcept {
    tracing_ = false;
    led_ = colour_led::off;
}

}  // namespace perabot::drivers
