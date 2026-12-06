#include "sonar.h"

#include <cstring>

#include "geometry.h"
#include "timing.h"
#include "tuning.h"
#include "units.h"

namespace perabot::drivers {

namespace {

constexpr uint64_t k_gap_min_us = config::timing::sonar_ping_gap_min_us;
constexpr uint64_t k_decide_after_us = config::timing::sonar_decide_after_us;
// Longest echo still inside the listening range: 0.60 m -> ~3498 us.
constexpr uint32_t k_max_echo_us =
    static_cast<uint32_t>(config::tuning::sonar_max_range_m / core::k_sonar_us_to_m);

static_assert(k_decide_after_us > k_max_echo_us, "decide time must cover the whole echo window");
static_assert(k_gap_min_us > k_decide_after_us, "a ping must be decided before the next one starts");

}  // namespace

bool sonar_array_driver::init(
    expander_driver* expander,
    edge_timer* echo_timers[config::geometry::sonar_count],
    core::mailbox<core::sonar_sample>* out_mailboxes) noexcept {
    if (expander == nullptr || echo_timers == nullptr) {
        return false;
    }
    expander_ = expander;

    std::memset(latest_, 0, sizeof(latest_));
    std::memset(seq_, 0, sizeof(seq_));
    std::memset(error_count_, 0, sizeof(error_count_));
    std::memset(drop_count_, 0, sizeof(drop_count_));
    std::memset(bad_streak_, 0, sizeof(bad_streak_));
    std::memset(debug_, 0, sizeof(debug_));

    for (size_t i = 0u; i < config::geometry::sonar_count; ++i) {
        timers_[i] = echo_timers[i];
        mailboxes_[i] = (out_mailboxes != nullptr) ? &out_mailboxes[i] : nullptr;
        latest_[i].sensor_id = static_cast<uint8_t>(i);
        latest_[i].status = core::sample_status::stale;
        state_[i] = (timers_[i] != nullptr) ? core::health_state::health_ok
                                            : core::health_state::health_failed;
        if (timers_[i] != nullptr) {
            timers_[i]->disarm();  // nothing listens until its own trigger
        }
    }

    // Trial 1 order: F, L, R, F, FL, FR (front twice per cycle).
    schedule_len_ = 6u;
    schedule_[0] = 0u;
    schedule_[1] = 3u;
    schedule_[2] = 4u;
    schedule_[3] = 0u;
    schedule_[4] = 1u;
    schedule_[5] = 2u;
    schedule_idx_ = 0u;
    last_slot_start_us_ = 0ULL;
    has_started_slots_ = false;
    ping_ = active_ping{};
    return true;
}

void sonar_array_driver::set_schedule(const uint8_t* slot_order, size_t slot_count) noexcept {
    if (slot_order == nullptr || slot_count == 0u) {
        return;
    }
    const size_t n = (slot_count > k_max_slots) ? k_max_slots : slot_count;
    size_t valid_n = 0u;
    for (size_t i = 0u; i < n; ++i) {
        if (slot_order[i] < config::geometry::sonar_count) {
            schedule_[valid_n++] = slot_order[i];
        }
    }
    if (valid_n > 0u) {
        schedule_len_ = valid_n;
        schedule_idx_ = 0u;
    }
}

void sonar_array_driver::publish(uint8_t sid, core::sample_status status, float range_m, uint64_t timestamp_us,
                                 uint32_t rise_delay_us, uint32_t gap_us) noexcept {
    core::sonar_sample s{};
    s.timestamp_us = timestamp_us;
    s.seq = ++seq_[sid];
    s.sensor_id = sid;
    s.status = status;
    s.no_echo = (status == core::sample_status::no_echo);
    s.stuck = (status == core::sample_status::stuck);
    s.range_m = (status == core::sample_status::ok) ? range_m : 0.0f;

    // Nothing within 30 cm is the normal case, so no_echo is healthy. Stuck/no-response pings count as faults.
    if (status == core::sample_status::stuck || status == core::sample_status::error) {
        error_count_[sid] += 1u;
        if (bad_streak_[sid] < 255u) {
            bad_streak_[sid] += 1u;
        }
        state_[sid] = (bad_streak_[sid] >= config::tuning::sonar_max_consecutive_bad)
                          ? core::health_state::health_failed
                          : core::health_state::health_degraded;
    } else if (status == core::sample_status::invalid) {
        state_[sid] = core::health_state::health_degraded;
    } else {
        bad_streak_[sid] = 0u;
        state_[sid] = core::health_state::health_ok;
    }

    latest_[sid] = s;
    debug_[sid] = ping_debug{rise_delay_us, gap_us};
    if (mailboxes_[sid] != nullptr) {
        mailboxes_[sid]->write(latest_[sid]);
    }
}

// Looks only at the pinged sensor's channel. slot_over: the next ping is about to start, decide now.
void sonar_array_driver::evaluate_ping(uint64_t now_us, bool slot_over) noexcept {
    const uint8_t sid = ping_.sensor_id;
    const uint64_t trig_us = ping_.trigger_time_us;
    uint64_t rise_us = 0ULL;
    uint64_t fall_us = 0ULL;
    bool is_high_now = false;

    // A pulse that rose before our trigger is not this ping's echo: ignore it.
    if (timers_[sid]->poll_last_pulse(rise_us, fall_us, is_high_now) && fall_us >= rise_us && rise_us >= trig_us) {
        const uint32_t width_us = static_cast<uint32_t>(fall_us - rise_us);
        const uint32_t rise_delay_us = static_cast<uint32_t>(rise_us - trig_us);
        // Echo time is the middle of the flight: when the sound hit the target.
        const uint64_t hit_us = fall_us - width_us / 2u;
        if (width_us > k_max_echo_us) {
            publish(sid, core::sample_status::no_echo, 0.0f, hit_us, rise_delay_us, ping_.gap_us);
        } else {
            const float range_m = core::pulse_us_to_range_m(width_us);
            const core::sample_status st = (range_m < config::tuning::sonar_min_range_m)
                                               ? core::sample_status::invalid
                                               : core::sample_status::ok;
            publish(sid, st, range_m, hit_us, rise_delay_us, ping_.gap_us);
        }
        ping_.finished_this_ping = true;
        return;
    }

    const bool window_over = now_us >= trig_us && (now_us - trig_us) >= k_decide_after_us;
    if (!window_over && !slot_over) {
        return;  // still listening
    }
    if (is_high_now) {
        // Echo pin still high past the window: nothing within range (a farther echo or the module's own timeout
        // ends it later, and that is ignored).
        publish(sid, core::sample_status::no_echo, 0.0f, trig_us, 0u, ping_.gap_us);
    } else {
        // Never went high: the module did not answer the trigger (power, wiring or trigger write lost).
        publish(sid, core::sample_status::error, 0.0f, trig_us, 0u, ping_.gap_us);
    }
    ping_.finished_this_ping = true;
}

void sonar_array_driver::step(uint64_t now_us) noexcept {
    if (expander_ == nullptr) {
        return;
    }

    if (ping_.armed && !ping_.finished_this_ping) {
        evaluate_ping(now_us, false);
    }

    // Gap is measured trigger to trigger, so a late SENSOR_IO wake can only make it longer, never shorter.
    const bool due_slot =
        !has_started_slots_ ||
        (now_us >= last_slot_start_us_ && (now_us - last_slot_start_us_) >= k_gap_min_us);
    if (!due_slot) {
        return;
    }

    if (ping_.armed) {
        if (!ping_.finished_this_ping) {
            evaluate_ping(now_us, true);
        }
        // Stop listening to this sensor: from here on its edges belong to nobody.
        timers_[ping_.sensor_id]->disarm();
        ping_.armed = false;
    }

    const uint32_t gap_us = has_started_slots_ ? static_cast<uint32_t>(now_us - last_slot_start_us_) : 0u;
    last_slot_start_us_ = now_us;
    has_started_slots_ = true;

    const uint8_t sid = schedule_[schedule_idx_];
    schedule_idx_ = (schedule_idx_ + 1u) % schedule_len_;

    if (timers_[sid] == nullptr) {
        state_[sid] = core::health_state::health_failed;
        return;
    }

    // Echo pin still high from this sensor's previous ping: the module would ignore a trigger now. Leave the
    // slot quiet (the gap still protects the next sensor) and report it.
    uint64_t rise_us = 0ULL;
    uint64_t fall_us = 0ULL;
    bool is_high_now = false;
    (void)timers_[sid]->poll_last_pulse(rise_us, fall_us, is_high_now);
    if (is_high_now) {
        publish(sid, core::sample_status::stuck, 0.0f, now_us, 0u, gap_us);
        return;
    }

    timers_[sid]->arm(now_us);
    const bool trig_ok = expander_->set_trigger(sid, true) && expander_->set_trigger(sid, false);
    if (!trig_ok) {
        (void)expander_->set_trigger(sid, false);
        timers_[sid]->disarm();
        publish(sid, core::sample_status::error, 0.0f, now_us, 0u, gap_us);
        return;
    }

    ping_.armed = true;
    ping_.finished_this_ping = false;
    ping_.sensor_id = sid;
    ping_.trigger_time_us = now_us;
    ping_.gap_us = gap_us;
}

core::sonar_sample sonar_array_driver::latest(uint8_t sensor_id) const noexcept {
    if (sensor_id >= config::geometry::sonar_count) {
        return core::sonar_sample{};
    }
    return latest_[sensor_id];
}

sonar_array_driver::ping_debug sonar_array_driver::debug_info(uint8_t sensor_id) const noexcept {
    if (sensor_id >= config::geometry::sonar_count) {
        return ping_debug{};
    }
    return debug_[sensor_id];
}

core::health_report sonar_array_driver::health(uint8_t sensor_id) const noexcept {
    core::health_report rep{};
    if (sensor_id >= config::geometry::sonar_count) {
        rep.state = core::health_state::health_failed;
        return rep;
    }
    static constexpr core::device_id k_devs[5]{
        core::device_id::dev_sonar_f,
        core::device_id::dev_sonar_fl,
        core::device_id::dev_sonar_fr,
        core::device_id::dev_sonar_l,
        core::device_id::dev_sonar_r,
    };
    rep.dev_id = k_devs[sensor_id];
    rep.state = state_[sensor_id];
    rep.last_sample_us = latest_[sensor_id].timestamp_us;
    rep.error_count = error_count_[sensor_id];
    rep.drop_count = drop_count_[sensor_id];
    return rep;
}

void sonar_array_driver::safe() noexcept {
    ping_.armed = false;
    for (size_t i = 0u; i < config::geometry::sonar_count; ++i) {
        if (timers_[i] != nullptr) {
            timers_[i]->disarm();
        }
        if (expander_ != nullptr) {
            (void)expander_->set_trigger(static_cast<uint8_t>(i), false);
        }
    }
}

}  // namespace perabot::drivers
