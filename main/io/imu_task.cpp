// IMU task (core 0, 5 ms): BNO085 UART-RVC -> s_imu_mbox.
#include "app.h"

namespace perabot::app {

namespace {
hal::EspUartSource s_imu_uart;
drivers::imu_driver s_imu;
}  // namespace

void imu_task(void*) {
    // UART initialised here so its interrupt is allocated on core 0.
    const bool ok = s_imu_uart.init(pins::imu_uart_port, pins::imu_uart_rx_gpio, pins::imu_uart_tx_gpio,
                                    static_cast<int>(pins::imu_uart_baud), k_imu_uart_rx_bytes, true) &&
                    s_imu.init(&s_imu_uart, &s_imu_mbox);
    if (!ok) {
        (void)s_ch_imu.push_text(s_clock.now_us(), "IMU init FAILED: task stopped");
        vTaskDelete(nullptr);
        return;
    }
    s_imu.set_calibration(0.0f, 0.0f, geometry::imu_yaw_sign);  // CCW positive
    s_imu_uart.flush();

    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    loop_window win{};
    win.window_start_us = prev_us;
    uint32_t last_seq = 0u;
    uint64_t last_sample_us = 0ull;

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_imu_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;

        s_imu.step(now_us);
        const core::imu_sample smp = s_imu.latest();
        if (smp.seq != last_seq && smp.timestamp_us > 0ull) {
            win.items += 1u;
            if (now_us >= smp.timestamp_us) win.age(now_us - smp.timestamp_us);
            if (last_sample_us > 0ull && smp.timestamp_us > last_sample_us) {
                const uint32_t gap_us = static_cast<uint32_t>(smp.timestamp_us - last_sample_us);
                if (gap_us > win.extra) win.extra = gap_us;
            }
            last_seq = smp.seq;
            last_sample_us = smp.timestamp_us;
        }

        win.record(period_us, k_imu_period_ms * 1000ull, k_imu_late_us, s_clock.now_us() - now_us);
        if (win.due(now_us)) {
            push_health(s_ch_imu, now_us, s_imu.health());
            win.publish(now_us, s_ch_imu);
        }
    }
}
}  // namespace perabot::app
