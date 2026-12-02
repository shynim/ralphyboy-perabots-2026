#include <cstdio>
#include <cstdint>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "geometry.h"
#include "lidar.h"
#include "pins.h"
#include "pwm.h"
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
    namespace geom = perabot::config::geometry;

    static perabot::hal::EspUartSource lidar_uart;
    static perabot::hal::EspPwmOutput lidar_pwm;
    static perabot::drivers::lidar_driver lidar;
    static perabot::core::lidar_sector sec{};
    static perabot::core::obstacle_summary obs{};

    vTaskDelay(pdMS_TO_TICKS(300));

    const bool uart_ok = lidar_uart.init(
        pins::lidar_uart_port,
        pins::lidar_uart_rx_gpio,
        pins::lidar_uart_tx_gpio,
        static_cast<int>(pins::lidar_uart_baud),
        2048u,
        false);

    const bool pwm_ok = lidar_pwm.init(
        pins::ledc_ch_lidar_motor,
        pins::lidar_motor_pwm_gpio,
        pins::lidar_motor_pwm_freq_hz,
        10u,
        false);

    const bool lidar_ok = uart_ok && lidar.init(&lidar_uart, pwm_ok ? &lidar_pwm : nullptr, nullptr, nullptr);
    if (lidar_ok) {
        lidar.set_angle_calib(geom::lidar_pose.yaw_rad, geom::lidar_direction_sign);
    }

    uint32_t iter = 0u;
    uint64_t last_print_us = 0ULL;

    while (true) {
        const uint64_t t = now_us();
        if (lidar_ok) {
            lidar.step(t);
        }

        if (last_print_us == 0ULL || (t - last_print_us) >= 200000ULL) {
            last_print_us = t;
            const auto rep = lidar.health();
            sec = lidar.latest();
            obs = lidar.latest_obstacle_summary();
            std::printf(
                "LIDAR iter=%u uart=%d pwm=%d ok=%d st=%u rpm=%.1f duty=%.2f "
                "pts=%u front=%.2fm err=%u ovf=%u\n",
                static_cast<unsigned>(iter++),
                uart_ok ? 1 : 0,
                pwm_ok ? 1 : 0,
                lidar_ok ? 1 : 0,
                static_cast<unsigned>(rep.state),
                static_cast<double>(lidar.current_rpm()),
                static_cast<double>(lidar.motor_duty()),
                static_cast<unsigned>(sec.point_count),
                static_cast<double>(obs.min_front_range_m),
                static_cast<unsigned>(rep.error_count),
                static_cast<unsigned>(rep.drop_count));
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}