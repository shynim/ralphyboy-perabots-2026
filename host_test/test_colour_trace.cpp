// Colour driver trace mode (Trial 2 step 1a): a simulated LDR that follows the LED with a first-order lag.
#include <cassert>
#include <cmath>
#include <cstdio>

#include "colour.h"

using namespace perabot;

namespace {
struct fake_ldr final : hal::AnalogIn {
    const drivers::colour_driver* drv = nullptr;
    float v = 300.0f;      // dark
    float tau_ms = 20.0f;  // LDR time constant
    bool init(int, int, int) override { return true; }
    bool read_raw(uint16_t& raw) override {
        float target = 300.0f;
        switch (drv->led_state()) {
            case drivers::colour_led::red: target = 2500.0f; break;
            case drivers::colour_led::green: target = 1800.0f; break;
            case drivers::colour_led::blue: target = 1200.0f; break;
            case drivers::colour_led::white: target = 3500.0f; break;
            default: break;
        }
        v += (target - v) * (1.0f - std::exp(-5.0f / tau_ms));  // one 5 ms step
        raw = static_cast<uint16_t>(std::lround(v));
        return true;
    }
    bool read_volts(float& out) override { out = 0.0f; return true; }
};
}  // namespace

int main() {
    drivers::colour_driver drv;
    fake_ldr ldr;
    ldr.drv = &drv;
    assert(drv.init(&ldr));
    assert(drv.led().r == 0u && drv.led().g == 0u && drv.led().b == 0u);

    uint64_t t_us = 1000000ull;
    drv.start_trace(t_us, 500000u);
    assert(drv.tracing());
    assert(drv.led_state() == drivers::colour_led::off);

    int phases = 0;
    drivers::colour_phase_trace tr{};
    while (drv.tracing() && t_us < 10000000ull) {
        t_us += 5000ull;
        drv.step(t_us);
        if (drv.take_phase(tr)) {
            const drivers::colour_settle s = drivers::colour_settle_of(tr);
            assert(s.ok);
            assert(tr.index == phases);
            std::printf("phase %u led %u: %u -> %u t90 %u t98 %u sd %.1f (n %u)\n", tr.index,
                        static_cast<unsigned>(tr.led), s.start_raw, s.final_raw, s.t90_ms, s.t98_ms, s.sd_raw,
                        tr.count);
            if (tr.index == 1u) {  // red rise from dark: tau 20 ms -> t90 ~46 ms, t98 ~78 ms
                assert(std::abs(static_cast<int>(s.final_raw) - 2500) < 10);
                assert(s.t90_ms >= 40u && s.t90_ms <= 55u);
                assert(s.t98_ms >= 70u && s.t98_ms <= 90u);
                assert(s.start_raw == 300u);
            }
            ++phases;
        }
    }
    assert(phases == drivers::colour_driver::k_trace_phases);
    assert(!drv.tracing());
    assert(drv.led_state() == drivers::colour_led::off);
    std::printf("test_colour_trace: all passed\n");
    return 0;
}
