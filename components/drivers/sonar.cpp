#include "sonar.h"

#include <cstring>

#include "geometry.h"
#include "units.h"

namespace perabot::drivers {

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

    for (size_t i = 0u; i < config::geometry::sonar_count; ++i) {
        timers_[i] = echo_timers[i];
        mailboxes_[i] = (out_mailboxes != nullptr) ? &out_mailboxes[i] : nullptr;
        latest_[i].sensor_id = static_cast<uint8_t>(i);
        latest_[i].status = core::sample_status::stale;
        state_[i] = (timers_[i] != nullptr) ? core::health_state::health_ok
                                            : core::health_state::health_failed;
    }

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

void sonar_array_driver::step(uint64_t now_us) noexcept {
    if (expander_ == nullptr) {
        return;
    }

    if (ping_.armed && timers_[ping_.sensor_id] != nullptr) {
        uint64_t rise_us = 0ULL;
        uint64_t fall_us = 0ULL;
        bool is_high_now = false;
        const uint8_t sid = ping_.sensor_id;

        if (timers_[sid]->poll_last_pulse(rise_us, fall_us, is_high_now) &&
            !ping_.finished_this_ping &&
            fall_us >= rise_us && rise_us > 0ULL) {
            const uint32_t width_us = static_cast<uint32_t>(fall_us - rise_us);
            const float range_m = core::pulse_us_to_range_m(width_us);

            core::sonar_sample s{};
            s.timestamp_us = (fall_us >= width_us / 2u) ? (fall_us - width_us / 2u) : fall_us;
            s.seq = ++seq_[sid];
            s.sensor_id = sid;
            s.stuck = false;

            if (width_us > 25000u || range_m < 0.02f || range_m > 1.50f) {
                s.range_m = 0.0f;
                s.no_echo = true;
                s.status = core::sample_status::no_echo;
                state_[sid] = core::health_state::health_degraded;
            } else {
                s.range_m = range_m;
                s.no_echo = false;
                s.status = core::sample_status::ok;
                state_[sid] = core::health_state::health_ok;
            }

            latest_[sid] = s;
            ping_.finished_this_ping = true;
            if (mailboxes_[sid] != nullptr) {
                mailboxes_[sid]->write(latest_[sid]);
            }
        } else if (!ping_.finished_this_ping &&
                   now_us >= ping_.trigger_time_us &&
                   (now_us - ping_.trigger_time_us) >= k_no_echo_timeout_us) {
            core::sonar_sample s{};
            s.timestamp_us = now_us;
            s.seq = ++seq_[sid];
            s.sensor_id = sid;
            s.range_m = 0.0f;
            s.no_echo = true;
            s.stuck = is_high_now;
            s.status = is_high_now ? core::sample_status::stuck : core::sample_status::no_echo;
            if (is_high_now) {
                error_count_[sid] += 1u;
                state_[sid] = core::health_state::health_failed;
            } else {
                state_[sid] = core::health_state::health_degraded;
            }
            latest_[sid] = s;
            ping_.finished_this_ping = true;
            if (mailboxes_[sid] != nullptr) {
                mailboxes_[sid]->write(latest_[sid]);
            }
        }
    }

    const bool due_slot =
        !has_started_slots_ ||
        (now_us >= last_slot_start_us_ && (now_us - last_slot_start_us_) >= k_slot_period_us);

    if (!due_slot) {
        return;
    }

    if (ping_.armed) {
        const uint8_t prev_sid = ping_.sensor_id;
        uint64_t rise_us = 0ULL;
        uint64_t fall_us = 0ULL;
        bool is_high_now = false;
        if (timers_[prev_sid] != nullptr) {
            (void)timers_[prev_sid]->poll_last_pulse(rise_us, fall_us, is_high_now);
            timers_[prev_sid]->disarm();
        }
        if (is_high_now) {
            error_count_[prev_sid] += 1u;
            state_[prev_sid] = core::health_state::health_failed;
            latest_[prev_sid].timestamp_us = now_us;
            latest_[prev_sid].seq = ++seq_[prev_sid];
            latest_[prev_sid].stuck = true;
            latest_[prev_sid].status = core::sample_status::stuck;
            if (mailboxes_[prev_sid] != nullptr) {
                mailboxes_[prev_sid]->write(latest_[prev_sid]);
            }
        }
        ping_.armed = false;
    }

    last_slot_start_us_ = now_us;
    has_started_slots_ = true;

    const uint8_t sid = schedule_[schedule_idx_];
    schedule_idx_ = (schedule_idx_ + 1u) % schedule_len_;

    if (timers_[sid] == nullptr) {
        state_[sid] = core::health_state::health_failed;
        return;
    }

    timers_[sid]->arm(now_us);
    (void)expander_->set_trigger(sid, true);
    (void)expander_->set_trigger(sid, false);

    ping_.armed = true;
    ping_.finished_this_ping = false;
    ping_.sensor_id = sid;
    ping_.trigger_time_us = now_us;
}

core::sonar_sample sonar_array_driver::latest(uint8_t sensor_id) const noexcept {
    if (sensor_id >= config::geometry::sonar_count) {
        return core::sonar_sample{};
    }
    return latest_[sensor_id];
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
