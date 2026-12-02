#include "uart.h"

#include "timing.h"

#if defined(ESP_PLATFORM)
#include "driver/uart.h"
#include "esp_err.h"
#endif

namespace perabot::hal {

EspUartSource::~EspUartSource() {
#if defined(ESP_PLATFORM)
    if (initialized_ && port_num_ >= 0) {
        uart_driver_delete(static_cast<uart_port_t>(port_num_));
    }
#endif
    initialized_ = false;
}

uint64_t EspUartSource::compute_byte_time_us(
    uint64_t now_us, size_t index, size_t total_count, float us_per_byte) {
    if (total_count == 0 || index >= total_count || us_per_byte <= 0.0f) {
        return now_us;
    }
    const size_t remaining_after = (total_count - 1U) - index;
    const float lag_f = static_cast<float>(remaining_after) * us_per_byte;
    const uint64_t lag_us = (lag_f > 0.0f) ? static_cast<uint64_t>(lag_f) : 0ULL;
    return (now_us >= lag_us) ? (now_us - lag_us) : 0ULL;
}

bool EspUartSource::init(
    int port_num, int rx_pin, int tx_pin, int baud, size_t rx_buf_bytes, bool isr_safe) {
    (void)tx_pin;
    (void)isr_safe;
    initialized_ = false;
    overflow_count_ = 0U;

    if (port_num < 0 || rx_pin < 0 || baud <= 0 || rx_buf_bytes < 64U) {
        return false;
    }

    port_num_ = port_num;
    us_per_byte_ = 10000000.0f / static_cast<float>(baud);  // 10 bit-times per byte -> ~86.8 us @ 115200
    if (baud == 115200) {
        us_per_byte_ = config::timing::lidar_byte_time_us;
    }

#if defined(ESP_PLATFORM)
    uart_config_t cfg{};
    cfg.baud_rate = baud;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.rx_flow_ctrl_thresh = 0;
    cfg.source_clk = UART_SCLK_DEFAULT;

    const uart_port_t p = static_cast<uart_port_t>(port_num_);
    if (uart_param_config(p, &cfg) != ESP_OK) {
        return false;
    }
    const int tx_io = (tx_pin >= 0) ? tx_pin : UART_PIN_NO_CHANGE;
    if (uart_set_pin(p, tx_io, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        return false;
    }
    int intr_flags = 0;
#if defined(CONFIG_UART_ISR_IN_IRAM)
    if (isr_safe) {
        intr_flags |= ESP_INTR_FLAG_IRAM;
    }
#endif
    if (uart_driver_install(p, static_cast<int>(rx_buf_bytes), 0, 0, nullptr, intr_flags) != ESP_OK) {
        return false;
    }
#endif

    initialized_ = true;
    return true;
}

size_t EspUartSource::read(timestamped_byte* dst, size_t max_items, uint64_t now_us) {
    if (!initialized_ || dst == nullptr || max_items == 0) {
        return 0U;
    }

#if defined(ESP_PLATFORM)
    uint8_t raw_tmp[256]{};
    const size_t chunk_cap = (max_items < sizeof(raw_tmp)) ? max_items : sizeof(raw_tmp);
    const uart_port_t p = static_cast<uart_port_t>(port_num_);

    const int n_read = uart_read_bytes(p, raw_tmp, chunk_cap, 0);
    if (n_read <= 0) {
        return 0U;
    }
    const size_t count = static_cast<size_t>(n_read);
    for (size_t i = 0; i < count; ++i) {
        dst[i].byte = raw_tmp[i];
        dst[i].time_us = compute_byte_time_us(now_us, i, count, us_per_byte_);
    }
    return count;
#else
    (void)now_us;
    return 0U;
#endif
}

void EspUartSource::flush() {
    if (!initialized_) {
        return;
    }
#if defined(ESP_PLATFORM)
    uart_flush_input(static_cast<uart_port_t>(port_num_));
#endif
}

}  // namespace perabot::hal
