// L1 LiDAR bench test.
// LIDAR task: UART1 -> lidar_driver (framer, decoder, sectors, motor PI) -> triple buffer.
// TELEM task: triple buffer -> console (UART0).
//   k_radar_mode false: one readable summary per second, console baud unchanged.
//   k_radar_mode true : every point at 921600 baud, for tools/lidar_radar.py.

#include <atomic>
#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>

#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "clock.h"
#include "geometry.h"
#include "lidar.h"
#include "pins.h"
#include "pwm.h"
#include "timing.h"
#include "triple_buffer.h"
#include "types.h"
#include "uart.h"
#include "units.h"

namespace {

namespace pins = perabot::config::pins;
namespace timing = perabot::config::timing;
namespace geometry = perabot::config::geometry;
namespace core = perabot::core;
namespace hal = perabot::hal;
namespace drivers = perabot::drivers;

constexpr bool k_radar_mode = false;
constexpr const char* k_tag = "l1_lidar";
constexpr size_t k_uart_rx_bytes = 2048u;
constexpr uint32_t k_lidar_period_ms = 5u;
constexpr uint32_t k_telem_period_ms = 10u;
constexpr uint32_t k_telem_stack_bytes = 4096u;
constexpr uint64_t k_stats_period_us = 1000000ULL;

// Large objects are static so they do not sit on task stacks.
hal::EspSystemClock s_clock;
hal::EspUartSource s_uart;
hal::EspPwmOutput s_motor;
drivers::lidar_driver s_lidar;
core::triple_buffer<core::lidar_sector> s_sectors;

// Status copied out of the LIDAR task for printing.
std::atomic<uint32_t> s_bad_packets{0u};
std::atomic<float> s_rpm{0.0f};
std::atomic<float> s_duty{0.0f};
std::atomic<int> s_state{0};
std::atomic<uint32_t> s_stack_free{0u};

// Average distance within +/-3 degrees of one direction, collected between prints.
struct direction_average {
    int centre_deg;
    float sum_m;
    uint32_t count;

    void add(int deg, float range_m) {
        int diff = (deg - centre_deg) % 360;
        if (diff > 180) diff -= 360;
        if (diff < -180) diff += 360;
        if (diff >= -3 && diff <= 3) {
            sum_m += range_m;
            count += 1u;
        }
    }

    // Returns -1 when there was no valid point in that direction.
    float take() {
        const float mean = (count > 0u) ? sum_m / static_cast<float>(count) : -1.0f;
        sum_m = 0.0f;
        count = 0u;
        return mean;
    }
};

TickType_t ticks_at_least_one(uint32_t ms) {
    const TickType_t t = pdMS_TO_TICKS(ms);
    return (t > 0) ? t : 1;
}

void lidar_task(void*) {
    // Initialised here so the UART interrupt is allocated on core 0.
    const bool motor_ok = s_motor.init(pins::ledc_ch_lidar_motor, pins::lidar_motor_pwm_gpio,
                                       pins::lidar_motor_pwm_freq_hz, pins::pwm_resolution_bits, false);
    const bool uart_ok = s_uart.init(pins::lidar_uart_port, pins::lidar_uart_rx_gpio,
                                     pins::lidar_uart_tx_gpio,
                                     static_cast<int>(pins::lidar_uart_baud), k_uart_rx_bytes, false);
    if (!motor_ok || !uart_ok || !s_lidar.init(&s_uart, &s_motor, &s_sectors, nullptr)) {
        ESP_LOGE(k_tag, "init failed: motor=%d uart=%d", motor_ok ? 1 : 0, uart_ok ? 1 : 0);
        s_motor.force_low_immediate();
        vTaskDelete(nullptr);
        return;
    }
    s_lidar.set_angle_calib(geometry::lidar_pose.yaw_rad, geometry::lidar_direction_sign);
    s_uart.flush();

    for (;;) {
        s_lidar.step(s_clock.now_us());

        const core::health_report rep = s_lidar.health();
        s_bad_packets.store(rep.error_count);
        s_state.store(static_cast<int>(rep.state));
        s_rpm.store(s_lidar.current_rpm());
        s_duty.store(s_lidar.motor_duty());
        s_stack_free.store(static_cast<uint32_t>(uxTaskGetStackHighWaterMark(nullptr)));

        vTaskDelay(ticks_at_least_one(k_lidar_period_ms));
    }
}

void telem_task(void*) {
    uint64_t last_sector_us = 0ULL;
    uint64_t window_start_us = s_clock.now_us();
    uint32_t good_in_window = 0u;
    uint32_t bad_at_window_start = 0u;
    uint32_t valid_points = 0u;
    uint32_t total_points = 0u;
    direction_average front{0, 0.0f, 0u};
    direction_average left{90, 0.0f, 0u};
    direction_average back{180, 0.0f, 0u};
    direction_average right{-90, 0.0f, 0u};

    for (;;) {
        const core::lidar_sector* sec = nullptr;
        (void)s_sectors.acquire_read(sec);
        if (sec != nullptr && sec->point_count > 0u && sec->start_time_us > last_sector_us) {
            last_sector_us = sec->start_time_us;
            good_in_window += sec->packet_count;
            for (uint16_t i = 0u; i < sec->point_count; ++i) {
                const int deg = static_cast<int>(std::lround(sec->angle_rad[i] * core::k_rad_to_deg));
                const bool valid = (sec->flags[i] & 0x01u) != 0u;
                total_points += 1u;
                if (valid) {
                    valid_points += 1u;
                    front.add(deg, sec->range_m[i]);
                    left.add(deg, sec->range_m[i]);
                    back.add(deg, sec->range_m[i]);
                    right.add(deg, sec->range_m[i]);
                }
                if (k_radar_mode) {
                    // P,<angle deg, +ve = left>,<range mm>,<flags: 1 valid, 2 weak>
                    std::printf("P,%d,%d,%u\n", deg,
                                static_cast<int>(std::lround(sec->range_m[i] * 1000.0f)),
                                static_cast<unsigned>(sec->flags[i]));
                }
            }
        }

        const uint64_t now_us = s_clock.now_us();
        if (now_us - window_start_us >= k_stats_period_us) {
            const uint32_t bad_total = s_bad_packets.load();
            const uint32_t bad = bad_total - bad_at_window_start;
            const float seconds = static_cast<float>(now_us - window_start_us) * 1e-6f;
            const float front_m = front.take();
            const float left_m = left.take();
            const float back_m = back.take();
            const float right_m = right.take();
            if (k_radar_mode) {
                // S,<good packets>,<bad packets>,<seconds>,<rpm>,<duty %>,<health>,<LIDAR stack free bytes>
                std::printf("S,%" PRIu32 ",%" PRIu32 ",%.2f,%.1f,%.1f,%d,%" PRIu32 "\n",
                            good_in_window, bad, seconds, s_rpm.load(), s_duty.load() * 100.0f,
                            s_state.load(), s_stack_free.load());
            } else {
                const uint32_t packets = good_in_window + bad;
                const float good_pct = (packets > 0u)
                    ? 100.0f * static_cast<float>(good_in_window) / static_cast<float>(packets)
                    : 0.0f;
                const char* health = (s_state.load() == 0) ? "OK"
                    : (s_state.load() == 1) ? "DEGRADED" : "FAILED";
                std::printf("packets good=%" PRIu32 " bad=%" PRIu32 " (%.1f%% good) | rpm=%.1f duty=%.0f%% | "
                            "health=%s | stack free=%" PRIu32 " B\n",
                            good_in_window, bad, good_pct, s_rpm.load(), s_duty.load() * 100.0f,
                            health, s_stack_free.load());
                std::printf("points valid=%" PRIu32 "/%" PRIu32 " | front=%.3f left=%.3f back=%.3f right=%.3f m"
                            " (-1.000 = no reading)\n",
                            valid_points, total_points, front_m, left_m, back_m, right_m);
            }
            valid_points = 0u;
            total_points = 0u;
            window_start_us = now_us;
            bad_at_window_start = bad_total;
            good_in_window = 0u;
        }

        std::fflush(stdout);
        vTaskDelay(ticks_at_least_one(k_telem_period_ms));
    }
}

}  // namespace

extern "C" void app_main(void) {
    ESP_LOGI(k_tag, "LiDAR bench: RX GPIO%d, motor GPIO%d", pins::lidar_uart_rx_gpio,
             pins::lidar_motor_pwm_gpio);
    if (k_radar_mode) {
        ESP_LOGI(k_tag, "Console now switches to %u baud",
                 static_cast<unsigned>(pins::console_uart_baud));
        std::fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(100));
        (void)uart_set_baudrate(UART_NUM_0, pins::console_uart_baud);
    }

    (void)xTaskCreatePinnedToCore(lidar_task, "LIDAR", timing::stack_bytes_lidar, nullptr,
                                  timing::prio_lidar, nullptr, 0);
    (void)xTaskCreatePinnedToCore(telem_task, "TELEM", k_telem_stack_bytes, nullptr,
                                  timing::prio_telem, nullptr, 0);
}
