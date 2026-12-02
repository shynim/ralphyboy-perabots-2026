#pragma once

#include <cstddef>
#include <cstdint>

#include "driver_io.h"
#include "expander.h"
#include "geometry.h"
#include "mailbox.h"
#include "types.h"

namespace perabot::drivers {

class sonar_array_driver {
public:
    static constexpr size_t k_max_slots = 8u;
    static constexpr uint64_t k_slot_period_us = 20000ULL;
    static constexpr uint64_t k_no_echo_timeout_us = 25000ULL;

    bool init(expander_driver* expander,
              edge_timer* echo_timers[config::geometry::sonar_count],
              core::mailbox<core::sonar_sample>* out_mailboxes = nullptr) noexcept;

    void set_schedule(const uint8_t* slot_order, size_t slot_count) noexcept;
    void step(uint64_t now_us) noexcept;

    core::sonar_sample latest(uint8_t sensor_id) const noexcept;
    core::health_report health(uint8_t sensor_id) const noexcept;
    void safe() noexcept;

private:
    struct active_ping {
        bool armed{false};
        bool finished_this_ping{false};
        uint8_t sensor_id{0u};
        uint64_t trigger_time_us{0ULL};
    };

    expander_driver* expander_{nullptr};
    edge_timer* timers_[config::geometry::sonar_count]{nullptr};
    core::mailbox<core::sonar_sample>* mailboxes_[config::geometry::sonar_count]{nullptr};

    uint8_t schedule_[k_max_slots]{0u, 3u, 4u, 0u, 1u, 2u};
    size_t schedule_len_{6u};
    size_t schedule_idx_{0u};
    uint64_t last_slot_start_us_{0ULL};
    bool has_started_slots_{false};

    active_ping ping_{};
    uint32_t seq_[config::geometry::sonar_count]{0u};
    core::sonar_sample latest_[config::geometry::sonar_count]{};
    uint32_t error_count_[config::geometry::sonar_count]{0u};
    uint32_t drop_count_[config::geometry::sonar_count]{0u};
    core::health_state state_[config::geometry::sonar_count]{};
};

}  // namespace perabot::drivers
