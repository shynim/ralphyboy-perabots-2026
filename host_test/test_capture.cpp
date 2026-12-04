// Host test: sonar echo width comes from hardware capture ticks, not ISR time.
// g++ -std=c++17 -O1 -Icomponents/perabot_hal/include -Icomponents/core/include -Icomponents/config/include
//     host_test/test_capture.cpp components/perabot_hal/capture.cpp -o host_test/test_capture.exe

#include <cassert>
#include <cstdio>

#include "capture.h"
#include "units.h"

using perabot::hal::EspCaptureTimer;

namespace {

constexpr uint32_t k_apb_hz = 80000000u;  // S3 capture timer runs at APB

void test_width_from_ticks_not_isr_time() {
    EspCaptureTimer cap;
    assert(cap.init_capture(0, 10, true));
    cap.set_test_resolution_hz(k_apb_hz);
    cap.arm(1000u);

    // Echo of exactly 1166 us (~0.20 m). The ISRs run late by different amounts (30 us, then 90 us):
    // with the old ISR-time method the width would be 1226 us (+1 cm); with ticks it stays exact.
    const uint32_t rise_ticks = 5000000u;
    cap.on_hw_edge(true, rise_ticks, 2030u);
    uint64_t rise = 0, fall = 0;
    bool high = false;
    assert(!cap.poll_last_pulse(rise, fall, high) && high);  // echo still high
    cap.on_hw_edge(false, rise_ticks + 1166u * 80u, 3286u);
    assert(cap.poll_last_pulse(rise, fall, high) && !high);
    assert(rise == 2030u);
    assert(fall - rise == 1166u);
    const float range_m = perabot::core::pulse_us_to_range_m(static_cast<uint32_t>(fall - rise));
    assert(range_m > 0.1999f && range_m < 0.2001f);
    assert(!cap.poll_last_pulse(rise, fall, high));  // consumed
}

void test_timer_wrap() {
    EspCaptureTimer cap;
    assert(cap.init_capture(0, 10, true));
    cap.set_test_resolution_hz(k_apb_hz);
    cap.arm(0u);
    const uint32_t rise_ticks = 0xFFFFFF00u;               // 256 ticks before the 32-bit wrap
    cap.on_hw_edge(true, rise_ticks, 100u);
    cap.on_hw_edge(false, rise_ticks + 23200u * 80u, 0u);  // wraps; 23.2 ms echo (~4 m)
    uint64_t rise = 0, fall = 0;
    bool high = true;
    assert(cap.poll_last_pulse(rise, fall, high));
    assert(fall - rise == 23200u);
}

void test_edges_ignored_when_disarmed_or_out_of_order() {
    EspCaptureTimer cap;
    assert(cap.init_capture(0, 10, true));
    cap.set_test_resolution_hz(k_apb_hz);
    uint64_t rise = 0, fall = 0;
    bool high = false;

    cap.on_hw_edge(true, 100u, 10u);  // not armed: only the line level is tracked
    cap.on_hw_edge(false, 900u, 20u);
    assert(!cap.poll_last_pulse(rise, fall, high));

    cap.arm(30u);
    cap.on_hw_edge(false, 1000u, 40u);  // fall with no rise (armed mid-pulse): ignored
    assert(!cap.poll_last_pulse(rise, fall, high));
    cap.on_hw_edge(true, 2000u, 50u);
    cap.on_hw_edge(false, 2000u + 80u * 580u, 0u);
    assert(cap.poll_last_pulse(rise, fall, high) && fall - rise == 580u);

    cap.disarm();
    cap.on_hw_edge(true, 9000u, 60u);
    cap.on_hw_edge(false, 9800u, 70u);
    assert(!cap.poll_last_pulse(rise, fall, high));
}

void test_one_mhz_resolution_still_works() {
    EspCaptureTimer cap;
    assert(cap.init_capture(0, 10, true));
    cap.set_test_resolution_hz(1000000u);
    cap.arm(0u);
    cap.on_hw_edge(true, 500u, 600u);
    cap.on_hw_edge(false, 500u + 2916u, 0u);
    uint64_t rise = 0, fall = 0;
    bool high = true;
    assert(cap.poll_last_pulse(rise, fall, high) && fall - rise == 2916u);
}

}  // namespace

int main() {
    test_width_from_ticks_not_isr_time();
    test_timer_wrap();
    test_edges_ignored_when_disarmed_or_out_of_order();
    test_one_mhz_resolution_still_works();
    std::puts("test_capture: all passed");
    return 0;
}
