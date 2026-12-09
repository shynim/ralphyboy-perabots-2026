// The robot's HAL + driver objects and their bring-up (init_hardware). Objects owned by a single task (LiDAR, IMU,
// LEDs) live in that task's file.
#include "driver/gpio.h"
#include "esp_log.h"

#include "app.h"

namespace perabot::app {

namespace {
hal::EspPwmOutput s_pwm_left;
hal::EspPwmOutput s_pwm_right;
hal::EspPcntCounter s_pcnt_left;
hal::EspPcntCounter s_pcnt_right;
hal::EspCaptureTimer s_echo[k_sonars];
hal::EspRcPins s_qtr_pins;
hal::EspCaptureTimer s_qtr_edge[drivers::k_line_channels];
}  // namespace

hal::EspPwmOutput s_servo_grip;
hal::EspPwmOutput s_servo_lift;
hal::EspI2cBus s_i2c;
drivers::expander_driver s_expander;
drivers::motor_driver s_motors;
drivers::encoders_driver s_encoders;
drivers::sonar_array_driver s_sonars;  // SENSOR_IO only (init here)
drivers::line_driver s_line;           // SENSOR_IO only (init here)

bool init_hardware() {
    gpio_config_t abort_cfg{};
    abort_cfg.pin_bit_mask = 1ULL << pins::abort_btn_gpio;
    abort_cfg.mode = GPIO_MODE_INPUT;
    abort_cfg.pull_up_en = GPIO_PULLUP_ENABLE;
    abort_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    abort_cfg.intr_type = GPIO_INTR_DISABLE;
    const bool abort_ok = gpio_config(&abort_cfg) == ESP_OK;

    // Expander first, so STBY is written low before the PWM pins come alive.
    const bool i2c_ok = s_i2c.init(pins::i2c0_port, pins::i2c0_sda_gpio, pins::i2c0_scl_gpio, pins::i2c0_freq_hz,
                                   timing::i2c_timeout_ms);
    const bool exp_ok = i2c_ok && s_expander.init(&s_i2c, pins::mcp23017_addr);

    const bool pwm_ok = s_pwm_left.init(pins::ledc_ch_motor_left, pins::motor_pwm_left_gpio, pins::motor_pwm_freq_hz,
                                        pins::pwm_resolution_bits, false) &&
                        s_pwm_right.init(pins::ledc_ch_motor_right, pins::motor_pwm_right_gpio,
                                         pins::motor_pwm_freq_hz, pins::pwm_resolution_bits, false);
    // Duty 0 = no pulses, so the arm does not move at power-on. Not part of the init result: driving needs no arm.
    const bool servo_ok =
        s_servo_grip.init(pins::ledc_ch_servo_grip, pins::servo_grip_gpio, pins::servo_pwm_freq_hz,
                          pins::servo_pwm_resolution_bits, false) &&
        s_servo_lift.init(pins::ledc_ch_servo_lift, pins::servo_lift_gpio, pins::servo_pwm_freq_hz,
                          pins::servo_pwm_resolution_bits, false);
    if (!servo_ok) ESP_LOGE(k_tag, "servo PWM init failed");
    const bool pcnt_ok =
        s_pcnt_left.init(pins::pcnt_unit_left, pins::enc_left_a_gpio, pins::enc_left_b_gpio, k_glitch_filter_ns) &&
        s_pcnt_right.init(pins::pcnt_unit_right, pins::enc_right_a_gpio, pins::enc_right_b_gpio, k_glitch_filter_ns);

    // Echo pins in sonar id order (geometry::sonar_poses): F, FL, FR, L, R. As apps/l2_t1_io_sonars (PASSED 4 Dec).
    static constexpr int k_echo_gpio[k_sonars] = {pins::sonar_echo_front_gpio, pins::sonar_echo_fl_gpio,
                                                  pins::sonar_echo_fr_gpio, pins::sonar_echo_left_gpio,
                                                  pins::sonar_echo_right_gpio};
    bool echo_ok = true;
    perabot::hal::edge_timer* echo_ptrs[k_sonars]{};
    for (size_t i = 0u; i < k_sonars; ++i) {
        echo_ok = s_echo[i].init_capture(static_cast<int>(i), k_echo_gpio[i], true) && echo_ok;
        echo_ptrs[i] = &s_echo[i];
    }
    const bool sonar_ok = exp_ok && echo_ok && s_sonars.init(&s_expander, echo_ptrs, nullptr);

    // QTR-8RC: pins (charge / release) first, then a fall-edge IRQ per pin. Not part of the init result yet.
    bool qtr_ok = s_qtr_pins.init(pins::qtr_gpio, drivers::k_line_channels);
    perabot::hal::edge_timer* qtr_ptrs[drivers::k_line_channels]{};
    for (uint8_t i = 0u; i < drivers::k_line_channels; ++i) {
        qtr_ok = s_qtr_edge[i].init_edge_irq(pins::qtr_gpio[i], true) && qtr_ok;
        qtr_ptrs[i] = &s_qtr_edge[i];
    }
    qtr_ok = qtr_ok && s_line.init(&s_qtr_pins, qtr_ptrs, drivers::k_line_channels);
    if (!qtr_ok) ESP_LOGE(k_tag, "QTR line sensor init failed");

    const bool motors_ok = pwm_ok && s_motors.init(&s_pwm_left, &s_pwm_right, &s_dir_req, &s_dir_applied);
    const bool enc_ok = pcnt_ok && s_encoders.init(&s_pcnt_left, &s_pcnt_right, nullptr);
    if (motors_ok) {
        s_motors.set_rail_voltage(tuning::motor_rail_volts);
        s_motors.set_slew_limit(k_no_slew_duty_per_s);  // wheel_pi output goes straight to the motor
        s_motors.set_deadband(0.0f, 0.0f);              // stiction is in wheel_pi's ks feedforward
        s_motors.set_reverse_threshold(tuning::motor_reverse_volts);
    }

    ESP_LOGI(k_tag, "init: abort=%d i2c=%d expander=%d pwm=%d pcnt=%d motors=%d encoders=%d sonar=%d qtr=%d",
             abort_ok, i2c_ok, exp_ok, pwm_ok, pcnt_ok, motors_ok, enc_ok, sonar_ok, qtr_ok);
    return abort_ok && exp_ok && motors_ok && enc_ok && sonar_ok;
}
}  // namespace perabot::app
