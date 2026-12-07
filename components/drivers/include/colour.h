#pragma once

#include <cstddef>
#include <cstdint>

#include "adc.h"
#include "rmt.h"
#include "types.h"

namespace perabot::drivers {

// What the colour sensor's WS2812 (chain index config::pins::rgb_idx_colour_sensor) shows.
enum class colour_led : uint8_t { off = 0, red, green, blue, white };

inline constexpr size_t k_colour_trace_max = 160u;  // samples per phase (500 ms at a 5 ms loop = 100)

// One LED phase of a trace: the LDR readings from the moment the LED switched.
struct colour_phase_trace {
    colour_led led;
    uint8_t index;   // 0.. within the trace
    uint16_t count;
    uint16_t t_ms[k_colour_trace_max];
    uint16_t raw[k_colour_trace_max];
};

// How a phase settled: from the first reading to the mean of its last 100 ms. t90 / t98 = from the switch until
// the reading stays within 10 % / 2 % of the step (or 3 noise sd, whichever is bigger).
struct colour_settle {
    bool ok;            // enough samples
    uint16_t start_raw;
    uint16_t final_raw;
    uint16_t t90_ms;
    uint16_t t98_ms;
    float sd_raw;       // noise over the last 100 ms
};

colour_settle colour_settle_of(const colour_phase_trace& tr) noexcept;

// LDR colour sensor: the LDR (ADC) beside one WS2812 under the robot. The chain is shared with the setup LEDs, so
// the driver never writes it: led() says what the sensor LED should show and the task that owns the chain writes it
// right after step(); step() reads the LDR on every call.
// Step 1a (7 Dec): trace mode only (off R off G off B off W), to measure how fast the LDR settles.
class colour_driver {
public:
    static constexpr uint8_t k_trace_phases = 8u;

    bool init(hal::AnalogIn* adc) noexcept;

    void start_trace(uint64_t now_us, uint32_t phase_us) noexcept;
    bool tracing() const noexcept { return tracing_; }

    void step(uint64_t now_us) noexcept;

    hal::rgb8 led() const noexcept;
    colour_led led_state() const noexcept { return led_; }

    // A finished trace phase, once (true = out filled). Taken before the next phase ends, or it is overwritten.
    bool take_phase(colour_phase_trace& out) noexcept;

    core::health_report health() const noexcept;
    void safe() noexcept;

private:
    void begin_phase(uint8_t index, uint64_t now_us) noexcept;

    hal::AnalogIn* adc_{nullptr};
    bool tracing_{false};
    colour_led led_{colour_led::off};
    uint32_t phase_us_{0u};
    uint64_t phase_start_us_{0ull};
    colour_phase_trace cur_{};
    colour_phase_trace done_{};
    bool done_ready_{false};
    uint16_t last_raw_{0u};
    bool has_last_{false};
    core::health_state state_{core::health_state::health_failed};
    uint64_t last_ok_us_{0ull};
    uint32_t error_count_{0u};
    uint32_t drop_count_{0u};
};

}  // namespace perabot::drivers
