// The WS2812 chain (driven from TELEM): one-shot setup animations and the run state on index 0.
#include "leds.h"

namespace perabot::app {

// One-shot animation frame on index 0, t after the event; false once it is over.
//  task 1/2/3: one 300 ms blink red / green / blue (calibrations show on index 1, see led_state_frame);
//  confirm: two quick white blinks; refused: three quick red (the calib_ ones the same, drawn on index 1 by TELEM).
bool led_event_frame(led_event e, uint64_t t, hal::rgb8& px) {
    const hal::rgb8 off{0, 0, 0};
    switch (e) {
        case led_event::task1:
        case led_event::task2:
        case led_event::task3: {
            if (t >= 300000ull) return false;
            px = (e == led_event::task1) ? hal::rgb8{k_led_max, 0, 0}
                 : (e == led_event::task2) ? hal::rgb8{0, k_led_max, 0}
                 : hal::rgb8{0, 0, k_led_max};
            return true;
        }
        case led_event::confirm:
        case led_event::refused:
        case led_event::calib_confirm:
        case led_event::calib_refused: {
            const bool ok = e == led_event::confirm || e == led_event::calib_confirm;
            const uint64_t blinks = ok ? 2u : 3u;
            const uint64_t k_half_us = 100000ull;  // 100 ms on, 100 ms off
            if (t >= blinks * 2u * k_half_us) return false;
            const bool on = (t / k_half_us) % 2u == 0u;
            px = !on ? off : ok ? hal::rgb8{k_led_max, k_led_max, k_led_max} : hal::rgb8{k_led_max, 0, 0};
            return true;
        }
        default:
            return false;
    }
}

// Index 0 = tasks only: the bench state while a task runs (off at power-on / after a tap / in a calibration).
// Index 1 = calibrations only: the pick while idle and the one running (1 colour = cyan, 2 line = magenta, 3 arm = yellow), replaced
// by its status (s_calib_led: colour surface / result, line sweep amber) while set; off otherwise.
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
        case bench_phase::calib: c = hal::rgb8{0, 0, 0}; break;  // tasks only on index 0: calibrations on index 1
        case bench_phase::maze:
        case bench_phase::maze_turn:
        case bench_phase::maze_read:
        case bench_phase::maze_back:
        case bench_phase::maze_drive: c = hal::rgb8{0, k_led_max, 0}; break;  // green: task 2
        case bench_phase::line:
        case bench_phase::line_follow:
        case bench_phase::line_turn:
        case bench_phase::pick_move:
        case bench_phase::pick_arm: c = hal::rgb8{0, 0, k_led_max}; break;  // blue: task 3
        case bench_phase::halted: c = blink ? hal::rgb8{k_led_max, 0, 0} : hal::rgb8{0, 0, 0}; break;
        default: c = hal::rgb8{0, k_led_max, 0}; break;  // exit, look, spin, plan, drive, door, aim, scan
    }
    px[0] = c;
    const uint8_t sel = s_calib_sel.load();
    const bool show_sel = ph == bench_phase::waiting || ph == bench_phase::calib;
    const uint32_t v = s_calib_led.load();
    px[1] = !show_sel ? hal::rgb8{0, 0, 0}
            : (ph == bench_phase::calib && v != 0u)
                ? hal::rgb8{static_cast<uint8_t>(v >> 16), static_cast<uint8_t>(v >> 8), static_cast<uint8_t>(v)}
            : (sel == 1u) ? hal::rgb8{0, k_led_max, k_led_max}
            : (sel == 2u) ? hal::rgb8{k_led_max, 0, k_led_max}
            : (sel == 3u) ? hal::rgb8{k_led_max, k_led_max, 0}
                          : hal::rgb8{0, 0, 0};
}
}  // namespace perabot::app
