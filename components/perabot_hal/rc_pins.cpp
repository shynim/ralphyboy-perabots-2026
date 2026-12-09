#include "rc_pins.h"

#if defined(ESP_PLATFORM)
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "soc/gpio_reg.h"
#include "soc/soc.h"
#endif

namespace perabot::hal {

bool EspRcPins::init(const int* gpios, uint8_t count) {
    initialized_ = false;
    mask_lo_ = 0u;
    mask_hi_ = 0u;
    if (gpios == nullptr || count == 0u) return false;
    uint64_t mask = 0ULL;
    for (uint8_t i = 0u; i < count; ++i) {
        if (gpios[i] < 0 || gpios[i] > 48) return false;
        mask |= 1ULL << gpios[i];
    }
    mask_lo_ = static_cast<uint32_t>(mask);
    mask_hi_ = static_cast<uint32_t>(mask >> 32);
#if defined(ESP_PLATFORM)
    // Input stays enabled while driving, so taking the output away gives no false edge; no pulls (they would bias
    // the discharge). Output level preset high, output enable off = released.
    gpio_config_t cfg{};
    cfg.pin_bit_mask = mask;
    cfg.mode = GPIO_MODE_INPUT_OUTPUT;
    cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_DISABLE;
    if (gpio_config(&cfg) != ESP_OK) return false;
    if (mask_lo_ != 0u) {
        REG_WRITE(GPIO_OUT_W1TS_REG, mask_lo_);
        REG_WRITE(GPIO_ENABLE_W1TC_REG, mask_lo_);
    }
    if (mask_hi_ != 0u) {
        REG_WRITE(GPIO_OUT1_W1TS_REG, mask_hi_);
        REG_WRITE(GPIO_ENABLE1_W1TC_REG, mask_hi_);
    }
#endif
    initialized_ = true;
    return true;
}

uint64_t EspRcPins::charge_and_release(uint32_t charge_us) {
    if (!initialized_) return 0ULL;
#if defined(ESP_PLATFORM)
    // One register write each way: every channel starts its discharge at the same instant.
    if (mask_lo_ != 0u) {
        REG_WRITE(GPIO_OUT_W1TS_REG, mask_lo_);
        REG_WRITE(GPIO_ENABLE_W1TS_REG, mask_lo_);
    }
    if (mask_hi_ != 0u) {
        REG_WRITE(GPIO_OUT1_W1TS_REG, mask_hi_);
        REG_WRITE(GPIO_ENABLE1_W1TS_REG, mask_hi_);
    }
    esp_rom_delay_us(charge_us);
    if (mask_lo_ != 0u) REG_WRITE(GPIO_ENABLE_W1TC_REG, mask_lo_);
    if (mask_hi_ != 0u) REG_WRITE(GPIO_ENABLE1_W1TC_REG, mask_hi_);
    return static_cast<uint64_t>(esp_timer_get_time());
#else
    (void)charge_us;
    return test_release_us_;
#endif
}

}  // namespace perabot::hal
