// LED frames for the WS2812 chain (TELEM writes them). Index 0 = setup / state LED; pins.h indices not verified.
#pragma once

#include "app.h"

namespace perabot::app {

inline constexpr size_t k_leds = 3u;       // the 2 setup LEDs + the colour sensor's (writing a missing one is harmless)
inline constexpr uint8_t k_led_max = 40u;  // of 255: bright enough indoors, ~10 mA per LED
inline constexpr uint64_t k_led_test_us = 3000000ull + 4u * 600000ull + 1500000ull;

// The self-test frame at time t into it; false once it is over.
bool led_test_frame(uint64_t t, hal::rgb8* px);
// One-shot animation frame on index 0, t after the event; false once it is over.
bool led_event_frame(led_event e, uint64_t t, hal::rgb8& px);
// The bench state on index 0 while a task runs.
void led_state_frame(uint64_t now_us, hal::rgb8* px);

}  // namespace perabot::app
