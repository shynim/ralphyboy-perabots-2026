#pragma once

#include "capture.h"
#include "i2c.h"
#include "pcnt.h"
#include "pwm.h"
#include "uart.h"

namespace perabot::drivers {

using timestamped_byte = perabot::hal::timestamped_byte;
using byte_source = perabot::hal::byte_source;
using register_bus = perabot::hal::register_bus;
using pulse_counter = perabot::hal::pulse_counter;
using pwm_output = perabot::hal::pwm_output;
using edge_timer = perabot::hal::edge_timer;

}  // namespace perabot::drivers
