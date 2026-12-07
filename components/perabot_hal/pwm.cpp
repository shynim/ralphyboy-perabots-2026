#include "pwm.h"

#include "units.h"

#if defined(ESP_PLATFORM)
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"
#endif

namespace perabot::hal {

namespace {
// LEDC has 4 timers: channels 0..2 own one each, 3 and up share timer 3 (the two 50 Hz servos).
[[maybe_unused]] constexpr int timer_for(int channel) { return (channel < 3) ? channel : 3; }
}  // namespace

bool EspPwmOutput::init(
    int channel_or_timer, int gpio, uint32_t freq_hz, uint8_t resolution_bits, bool active_low) {
    initialized_ = false;
    forced_low_ = false;
    last_duty_ = 0.0f;

    if (channel_or_timer < 0 || channel_or_timer > 7 || gpio < 0 || freq_hz == 0U ||
        resolution_bits == 0U || resolution_bits > 14U) {
        return false;
    }

    channel_ = channel_or_timer;
    gpio_ = gpio;
    res_bits_ = resolution_bits;
    freq_hz_ = freq_hz;
    active_low_ = active_low;

#if defined(ESP_PLATFORM)
    const int timer_idx = timer_for(channel_);
    ledc_timer_config_t timer_cfg{};
    timer_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    timer_cfg.duty_resolution = static_cast<ledc_timer_bit_t>(res_bits_);
    timer_cfg.timer_num = static_cast<ledc_timer_t>(timer_idx);
    timer_cfg.freq_hz = freq_hz;
    timer_cfg.clk_cfg = LEDC_AUTO_CLK;
    if (ledc_timer_config(&timer_cfg) != ESP_OK) {
        return false;
    }

    ledc_channel_config_t ch_cfg{};
    ch_cfg.gpio_num = gpio_;
    ch_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    ch_cfg.channel = static_cast<ledc_channel_t>(channel_);
    ch_cfg.intr_type = LEDC_INTR_DISABLE;
    ch_cfg.timer_sel = static_cast<ledc_timer_t>(timer_idx);
    ch_cfg.duty = 0U;
    ch_cfg.hpoint = 0;
    ch_cfg.flags.output_invert = active_low_ ? 1U : 0U;
    if (ledc_channel_config(&ch_cfg) != ESP_OK) {
        return false;
    }
#endif

    initialized_ = true;
    return true;
}

bool EspPwmOutput::set_duty(float duty01) {
    if (!initialized_) {
        return false;
    }
    const float clamped = core::clamp_float(duty01, 0.0f, 1.0f);
    const float eff = active_low_ ? (1.0f - clamped) : clamped;
    const uint32_t max_counts = (1U << res_bits_) - 1U;
    const uint32_t raw_duty = static_cast<uint32_t>(eff * static_cast<float>(max_counts) + 0.5f);
    (void)raw_duty;

#if defined(ESP_PLATFORM)
    if (forced_low_) {
        const int timer_idx = timer_for(channel_);
        ledc_timer_config_t timer_cfg{};
        timer_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
        timer_cfg.duty_resolution = static_cast<ledc_timer_bit_t>(res_bits_);
        timer_cfg.timer_num = static_cast<ledc_timer_t>(timer_idx);
        timer_cfg.freq_hz = freq_hz_;
        timer_cfg.clk_cfg = LEDC_AUTO_CLK;
        (void)ledc_timer_config(&timer_cfg);

        ledc_channel_config_t ch_cfg{};
        ch_cfg.gpio_num = gpio_;
        ch_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
        ch_cfg.channel = static_cast<ledc_channel_t>(channel_);
        ch_cfg.intr_type = LEDC_INTR_DISABLE;
        ch_cfg.timer_sel = static_cast<ledc_timer_t>(timer_idx);
        ch_cfg.duty = raw_duty;
        ch_cfg.hpoint = 0;
        ch_cfg.flags.output_invert = active_low_ ? 1U : 0U;
        if (ledc_channel_config(&ch_cfg) != ESP_OK) {
            return false;
        }
        forced_low_ = false;
    } else {
        if (ledc_set_duty(LEDC_LOW_SPEED_MODE, static_cast<ledc_channel_t>(channel_), raw_duty) != ESP_OK ||
            ledc_update_duty(LEDC_LOW_SPEED_MODE, static_cast<ledc_channel_t>(channel_)) != ESP_OK) {
            return false;
        }
    }
#endif

    forced_low_ = false;
    last_duty_ = clamped;
    return true;
}

void EspPwmOutput::force_low_immediate() {
    last_duty_ = 0.0f;
    forced_low_ = true;
#if defined(ESP_PLATFORM)
    if (gpio_ >= 0) {
        gpio_num_t g = static_cast<gpio_num_t>(gpio_);
        gpio_set_direction(g, GPIO_MODE_OUTPUT);
        gpio_set_level(g, active_low_ ? 1U : 0U);
    }
#endif
}

}  // namespace perabot::hal
