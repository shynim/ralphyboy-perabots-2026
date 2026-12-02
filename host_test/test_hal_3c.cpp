#include <cassert>
#include <cmath>
#include <cstdio>

#include "capture.h"
#include "pcnt.h"
#include "pins.h"
#include "pwm.h"
#include "rmt.h"
#include "units.h"

namespace {

void test_pcnt_and_pwm() {
    perabot::hal::EspPcntCounter pcnt_l;
    assert(!pcnt_l.init(-1, 38, 39, 1000U));
    assert(pcnt_l.init(perabot::config::pins::pcnt_unit_left,
                       perabot::config::pins::enc_left_a_gpio,
                       perabot::config::pins::enc_left_b_gpio,
                       1000U));
    pcnt_l.set_test_count(245);
    assert(pcnt_l.read_accumulated_count() == 245);
    pcnt_l.reset();
    assert(pcnt_l.read_accumulated_count() == 0);

    perabot::hal::EspPwmOutput pwm;
    assert(!pwm.init(-1, 2, 20000U, 12U, false));
    assert(pwm.init(perabot::config::pins::ledc_ch_motor_left,
                    perabot::config::pins::motor_pwm_left_gpio,
                    perabot::config::pins::motor_pwm_freq_hz,
                    perabot::config::pins::pwm_resolution_bits,
                    false));
    assert(pwm.set_duty(0.5f));
    assert(std::fabs(pwm.last_duty() - 0.5f) < 1e-5f);
    assert(!pwm.is_forced_low());

    pwm.force_low_immediate();
    assert(pwm.is_forced_low());
    assert(std::fabs(pwm.last_duty()) < 1e-5f);

    assert(pwm.set_duty(0.25f));
    assert(!pwm.is_forced_low());
    assert(std::fabs(pwm.last_duty() - 0.25f) < 1e-5f);
}

void test_capture_and_rmt() {
    perabot::hal::EspCaptureTimer echo_cap;
    assert(echo_cap.init_capture(0, perabot::config::pins::sonar_echo_front_gpio, true));
    echo_cap.arm(10000ULL);
    echo_cap.inject_test_pulse(10500ULL, 11500ULL, false);  // 1000 us -> 0.1715 m

    uint64_t rise = 0ULL;
    uint64_t fall = 0ULL;
    bool high_now = true;
    assert(echo_cap.poll_last_pulse(rise, fall, high_now));
    assert(rise == 10500ULL);
    assert(fall == 11500ULL);
    assert(!high_now);
    const float dist_m = perabot::core::pulse_us_to_range_m(static_cast<uint32_t>(fall - rise));
    assert(std::fabs(dist_m - 0.1715f) < 1e-5f);
    echo_cap.disarm();

    perabot::hal::EspCaptureTimer qtr_edge;
    assert(qtr_edge.init_edge_irq(perabot::config::pins::qtr_gpio[0], true));
    qtr_edge.arm(20000ULL);
    qtr_edge.inject_test_fall(21450ULL);
    uint64_t fall_qtr = 0ULL;
    assert(qtr_edge.poll_fall_time(fall_qtr));
    assert(fall_qtr == 21450ULL);

    perabot::hal::EspRmtPixels leds;
    assert(leds.init(perabot::config::pins::rgb_chain_din_gpio, perabot::config::pins::rgb_chain_count));
    const perabot::hal::rgb8 frame[2] = {
        perabot::hal::rgb8{20U, 10U, 5U},
        perabot::hal::rgb8{0U, 0U, 40U},
    };
    assert(leds.write_pixels(frame, 2U));
    assert(leds.last_pixel(0).r == 20U);
    assert(leds.last_pixel(1).b == 40U);
}

}  // namespace

int main() {
    test_pcnt_and_pwm();
    test_capture_and_rmt();
    std::printf("PASS: test_hal_3c\n");
    return 0;
}
