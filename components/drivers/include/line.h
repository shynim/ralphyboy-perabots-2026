#pragma once

#include <cstdint>

#include "capture.h"
#include "rc_pins.h"
#include "types.h"

namespace perabot::drivers {

inline constexpr uint8_t k_line_channels = 8u;

// QTR-8RC raw driver (SENSOR_IO). A read: arm every channel's fall-edge timer, charge all 8 pins together, release
// them; after qtr_max_pulse_us each channel's discharge time is its fall time - release (no fall = max: dark).
// Long time = little IR back = dark surface. The emitters (LEDON, MCP23017 A6) belong to the expander owner.
// Fills raw_us / status / seq of line_sample only; norm, pattern, offset are perception's (not written yet).
class line_driver {
public:
    bool init(hal::rc_pins* pins, hal::edge_timer* const* channels, uint8_t count) noexcept;
    void step(uint64_t now_us) noexcept;   // starts / finishes reads; never waits beyond the charge pulse
    bool take(core::line_sample& out) noexcept;  // a finished read since the last take
    const core::line_sample& latest() const noexcept { return latest_; }
    core::health_report health() const noexcept;
    void safe() noexcept;

private:
    void finish(uint64_t now_us) noexcept;

    hal::rc_pins* pins_{nullptr};
    hal::edge_timer* ch_[k_line_channels]{};
    uint8_t count_{0u};
    bool busy_{false};
    bool fresh_{false};
    uint64_t release_us_{0ULL};
    uint64_t last_start_us_{0ULL};
    core::line_sample latest_{};
    core::health_state state_{core::health_state::health_failed};
    uint64_t last_ok_us_{0ULL};
    uint32_t error_count_{0u};
    uint32_t drop_count_{0u};
};

}  // namespace perabot::drivers
