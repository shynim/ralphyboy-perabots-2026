// L0 bench: MCP23017 expander. Init writes latches to 0 (STBY low), then toggles TRIG A0 and checks read-back.
#include <cstdio>
#include <cstdint>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "expander.h"
#include "i2c.h"
#include "pins.h"
#include "timing.h"

namespace {

uint64_t now_us() noexcept {
    const int64_t t = esp_timer_get_time();
    return (t > 0) ? static_cast<uint64_t>(t) : 0ULL;
}

}  // namespace

extern "C" void app_main(void) {
    namespace pins = perabot::config::pins;
    namespace timing = perabot::config::timing;

    vTaskDelay(pdMS_TO_TICKS(300));

    perabot::hal::EspI2cBus hal_i2c;
    const bool bus_ok = hal_i2c.init(
        pins::i2c0_port,
        pins::i2c0_sda_gpio,
        pins::i2c0_scl_gpio,
        pins::i2c0_freq_hz,
        timing::i2c_timeout_ms);

    perabot::drivers::expander_driver expander;
    const bool exp_ok = bus_ok && expander.init(&hal_i2c, pins::mcp23017_addr);

    if (exp_ok) {
        expander.safe();
    }

    uint32_t iter = 0u;
    bool trig_state = false;

    while (true) {
        const uint64_t t = now_us();
        if (exp_ok) {
            (void)expander.set_trigger(0u, trig_state);
            trig_state = !trig_state;
            expander.step(t);
        }

        const auto rep = expander.health();
        const bool stby_low =
            (expander.shadow_porta() & perabot::drivers::expander_driver::k_stby_mask) == 0u;

        std::printf(
            "L0 iter=%u bus_ok=%d exp_ok=%d state=%u stby_low=%d porta=0x%02X err=%u\n",
            static_cast<unsigned>(iter++),
            bus_ok ? 1 : 0,
            exp_ok ? 1 : 0,
            static_cast<unsigned>(rep.state),
            stby_low ? 1 : 0,
            static_cast<unsigned>(expander.shadow_porta()),
            static_cast<unsigned>(rep.error_count));

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}
