// #include <cstdio>
// #include <cstdint>

// #include "esp_timer.h"
// #include "freertos/FreeRTOS.h"
// #include "freertos/task.h"

// #include "expander.h"
// #include "i2c.h"
// #include "pins.h"
// #include "timing.h"

// namespace {

// uint64_t now_us() noexcept {
//     const int64_t t = esp_timer_get_time();
//     return (t > 0) ? static_cast<uint64_t>(t) : 0ULL;
// }

// }  // namespace

// extern "C" void app_main(void) {
//     namespace pins = perabot::config::pins;
//     namespace timing = perabot::config::timing;

//     vTaskDelay(pdMS_TO_TICKS(300));

//     perabot::hal::EspI2cBus hal_i2c;
//     const bool bus_ok = hal_i2c.init(
//         pins::i2c0_port,
//         pins::i2c0_sda_gpio,
//         pins::i2c0_scl_gpio,
//         pins::i2c0_freq_hz,
//         timing::i2c_timeout_ms);

//     perabot::drivers::expander_driver expander;
//     const bool exp_ok = bus_ok && expander.init(&hal_i2c, pins::mcp23017_addr);

//     if (exp_ok) {
//         expander.safe();
//     }

//     uint32_t iter = 0u;
//     bool trig_state = false;

//     while (true) {
//         const uint64_t t = now_us();
//         if (exp_ok) {
//             (void)expander.set_trigger(0u, trig_state);
//             trig_state = !trig_state;
//             expander.step(t);
//         }

//         const auto rep = expander.health();
//         const bool stby_low =
//             (expander.shadow_porta() & perabot::drivers::expander_driver::k_stby_mask) == 0u;

//         std::printf(
//             "L0 iter=%u bus_ok=%d exp_ok=%d state=%u stby_low=%d porta=0x%02X err=%u\n",
//             static_cast<unsigned>(iter++),
//             bus_ok ? 1 : 0,
//             exp_ok ? 1 : 0,
//             static_cast<unsigned>(rep.state),
//             stby_low ? 1 : 0,
//             static_cast<unsigned>(expander.shadow_porta()),
//             static_cast<unsigned>(rep.error_count));

//         vTaskDelay(pdMS_TO_TICKS(200));
//     }
// }

#include <cstdio>
#include <cstdint>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "imu.h"
#include "pins.h"
#include "timing.h"
#include "uart.h"

namespace {

uint64_t now_us() noexcept {
    const int64_t t = esp_timer_get_time();
    return (t > 0) ? static_cast<uint64_t>(t) : 0ULL;
}

}  // namespace

extern "C" void app_main(void) {
    namespace pins = perabot::config::pins;
    namespace timing = perabot::config::timing;

    // Allow BNO085 to finish booting with PS0=HIGH, PS1=LOW (UART-RVC mode)
    vTaskDelay(pdMS_TO_TICKS(500));

    perabot::hal::EspUartSource imu_uart;
    const bool uart_ok = imu_uart.init(
        pins::imu_uart_port,
        pins::imu_uart_rx_gpio,
        pins::imu_uart_tx_gpio,
        static_cast<int>(pins::imu_uart_baud),
        512u,
        false);

    perabot::drivers::imu_driver imu;
    const bool imu_ok = uart_ok && imu.init(&imu_uart, nullptr);
    if (imu_ok) {
        imu.set_calibration(0.0f, 0.0f, 1.0f);
    }

    uint32_t iter = 0u;
    uint64_t last_print_us = 0ULL;

    while (true) {
        const uint64_t t = now_us();
        if (imu_ok) {
            imu.step(t);
        }

        if (last_print_us == 0ULL || (t - last_print_us) >= 200000ULL) {
            last_print_us = t;
            const auto rep = imu.health();
            const auto sample = imu.latest();

            // Adjust member names if your core::imu_sample uses different field names
            // (for example: yaw_rad / pitch_rad / roll_rad vs yaw / pitch / roll).
            std::printf(
                "L1 iter=%u uart_ok=%d imu_ok=%d state=%u err=%u drop=%u "
                "yaw=%.3f pitch=%.3f roll=%.3f\n",
                static_cast<unsigned>(iter++),
                uart_ok ? 1 : 0,
                imu_ok ? 1 : 0,
                static_cast<unsigned>(rep.state),
                static_cast<unsigned>(rep.error_count),
                static_cast<unsigned>(rep.drop_count),
                static_cast<double>(sample.yaw_rad),
                static_cast<double>(sample.pitch_rad),
                static_cast<double>(sample.roll_rad));
        }

        // Poll every 10 ms so 115200-baud RVC packets are drained promptly
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
