// The WS2812 chain (driven from TELEM): self-test frames, one-shot setup animations and the run state on index 0.
#include <cmath>

#include "leds.h"

namespace perabot::app {

namespace {
hal::rgb8 scale(hal::rgb8 c, float f) {
    auto k = [&](uint8_t v) { return static_cast<uint8_t>(std::lround(static_cast<float>(v) * f)); };
    return hal::rgb8{k(c.r), k(c.g), k(c.b)};
}
}  // namespace

// The self-test frame at time t into it; false once it is over.
bool led_test_frame(uint64_t t, hal::rgb8* px) {
    const hal::rgb8 r{k_led_max, 0, 0}, g{0, k_led_max, 0}, b{0, 0, k_led_max}, w{k_led_max, k_led_max, k_led_max};
    if (t < 3000000ull) {  // which is which: index 0 red, 1 green, 2 blue
        px[0] = r;
        px[1] = g;
        px[2] = b;
        return true;
    }
    t -= 3000000ull;
    const hal::rgb8 seq[4] = {r, g, b, w};
    if (t < 4u * 600000ull) {  // each colour on every LED (a dead colour channel shows here)
        for (size_t i = 0u; i < k_leds; ++i) px[i] = seq[t / 600000ull];
        return true;
    }
    t -= 4u * 600000ull;
    if (t < 1500000ull) {  // white ramp up and down: smooth = the timing is right
        const float f = 1.0f - std::fabs(static_cast<float>(t) / 750000.0f - 1.0f);
        for (size_t i = 0u; i < k_leds; ++i) px[i] = scale(w, f);
        return true;
    }
    return false;
}

// One-shot animation frame on index 0, t after the event; false once it is over.
//  task 1/2/3/4: one 300 ms blink red / green / blue / magenta; confirm: two quick white blinks; refused: three quick red.
bool led_event_frame(led_event e, uint64_t t, hal::rgb8& px) {
    const hal::rgb8 off{0, 0, 0};
    switch (e) {
        case led_event::task1:
        case led_event::task2:
        case led_event::task3:
        case led_event::task4: {
            if (t >= 300000ull) return false;
            px = (e == led_event::task1) ? hal::rgb8{k_led_max, 0, 0}
                 : (e == led_event::task2) ? hal::rgb8{0, k_led_max, 0}
                 : (e == led_event::task3) ? hal::rgb8{0, 0, k_led_max}
                 : hal::rgb8{k_led_max, 0, k_led_max};
            return true;
        }
        case led_event::confirm:
        case led_event::refused: {
            const uint64_t blinks = (e == led_event::confirm) ? 2u : 3u;
            const uint64_t k_half_us = 100000ull;  // 100 ms on, 100 ms off
            if (t >= blinks * 2u * k_half_us) return false;
            const bool on = (t / k_half_us) % 2u == 0u;
            px = !on ? off : (e == led_event::confirm) ? hal::rgb8{k_led_max, k_led_max, k_led_max}
                                                         : hal::rgb8{k_led_max, 0, 0};
            return true;
        }
        default:
            return false;
    }
}

// The bench state on index 0 while a task runs (off at power-on / after a tap; index 1 is kept for later).
void led_state_frame(uint64_t now_us, hal::rgb8* px) {
    const auto ph = static_cast<bench_phase>(s_phase.load());
    const bool blink = (now_us / 250000ull) % 2u == 0u;
    hal::rgb8 c{0, 0, k_led_max};
    switch (ph) {
        case bench_phase::waiting: c = hal::rgb8{0, 0, 0}; break;
        case bench_phase::rest:
        case bench_phase::localise:
        case bench_phase::locating:
        case bench_phase::map: c = hal::rgb8{k_led_max, k_led_max, 0}; break;
        case bench_phase::recover: c = blink ? hal::rgb8{k_led_max, k_led_max / 3u, 0} : hal::rgb8{0, 0, 0}; break;
        case bench_phase::settle:
        case bench_phase::done: c = hal::rgb8{k_led_max, k_led_max, k_led_max}; break;
        case bench_phase::servo: c = hal::rgb8{k_led_max, 0, k_led_max}; break;
        case bench_phase::calib: {  // cyan: calibration bench; the colour modes show a surface / a result
            const uint32_t v = s_calib_led.load();
            c = (v == 0u) ? hal::rgb8{0, k_led_max, k_led_max}
                          : hal::rgb8{static_cast<uint8_t>(v >> 16), static_cast<uint8_t>(v >> 8), static_cast<uint8_t>(v)};
            break;
        }
        case bench_phase::maze:
        case bench_phase::maze_turn:
        case bench_phase::maze_read:
        case bench_phase::maze_back:
        case bench_phase::maze_drive: c = hal::rgb8{0, k_led_max, 0}; break;  // green: task 2
        case bench_phase::halted: c = blink ? hal::rgb8{k_led_max, 0, 0} : hal::rgb8{0, 0, 0}; break;
        default: c = hal::rgb8{0, k_led_max, 0}; break;  // exit, look, spin, plan, drive, door, aim, scan
    }
    px[0] = c;
}
}  // namespace perabot::app
