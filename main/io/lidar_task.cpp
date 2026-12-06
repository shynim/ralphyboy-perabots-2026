// LIDAR task (core 0, 5 ms): lidar_driver -> sectors (triple buffer); motor on only while CTRL says so.
#include <cmath>

#include "app.h"

namespace perabot::app {

namespace {
hal::EspUartSource s_lidar_uart;
hal::EspPwmOutput s_lidar_pwm;
drivers::lidar_driver s_lidar;
}  // namespace

void lidar_task(void*) {
    // UART initialised here so its interrupt is allocated on core 0.
    const bool ok = s_lidar_pwm.init(pins::ledc_ch_lidar_motor, pins::lidar_motor_pwm_gpio,
                                     pins::lidar_motor_pwm_freq_hz, pins::pwm_resolution_bits, false) &&
                    s_lidar_uart.init(pins::lidar_uart_port, pins::lidar_uart_rx_gpio, pins::lidar_uart_tx_gpio,
                                      static_cast<int>(pins::lidar_uart_baud), k_lidar_uart_rx_bytes, true) &&
                    s_lidar.init(&s_lidar_uart, &s_lidar_pwm, &s_sectors, nullptr);
    if (!ok) {
        s_lidar_pwm.force_low_immediate();
        (void)s_ch_lidar.push_text(s_clock.now_us(), "LIDAR init FAILED: task stopped");
        vTaskDelete(nullptr);
        return;
    }
    s_lidar.set_angle_calib(geometry::lidar_pose.yaw_rad, geometry::lidar_direction_sign);  // 6b-1
    s_lidar.set_motor_enabled(false);  // still at power-on: CTRL turns it on when task 1 is confirmed
    s_lidar_uart.flush();

    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    loop_window win{};
    win.window_start_us = prev_us;

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_lidar_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;

        s_lidar.set_motor_enabled(s_lidar_on.load());
        s_lidar.step(now_us);
        const uint32_t rpm_x10 = static_cast<uint32_t>(std::lround(s_lidar.current_rpm() * 10.0f));
        s_lidar_rpm_x10.store(rpm_x10);

        win.record(period_us, k_lidar_period_ms * 1000ull, k_lidar_late_us, s_clock.now_us() - now_us);
        if (win.due(now_us)) {
            win.extra = rpm_x10;
            push_health(s_ch_lidar, now_us, s_lidar.health());
            win.publish(now_us, s_ch_lidar);
        }
    }
}
}  // namespace perabot::app
