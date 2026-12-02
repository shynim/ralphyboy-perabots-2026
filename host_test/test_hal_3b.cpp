#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "adc.h"
#include "i2c.h"
#include "pins.h"
#include "timing.h"
#include "uart.h"

namespace {

class FakeBus final : public perabot::hal::RegisterBus {
public:
    bool init(int port_num, int sda_pin, int scl_pin, uint32_t freq_hz, uint32_t timeout_ms) override {
        (void)port_num;
        (void)sda_pin;
        (void)scl_pin;
        (void)freq_hz;
        (void)timeout_ms;
        inited_ = true;
        return true;
    }

    bool write_reg(uint8_t addr, uint8_t reg, const uint8_t* data, size_t len) override {
        if (!inited_ || addr != perabot::config::pins::mcp23017_addr || len == 0 || len > 1) {
            return false;
        }
        regs_[reg] = data[0];
        return true;
    }

    bool read_reg(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) override {
        if (!inited_ || addr != perabot::config::pins::mcp23017_addr || data == nullptr || len == 0 || len > 1) {
            return false;
        }
        data[0] = regs_[reg];
        return true;
    }

    bool recover_bus() override {
        recovered_count_ += 1U;
        return inited_;
    }

    uint32_t recovered_count() const { return recovered_count_; }

private:
    bool inited_ = false;
    uint8_t regs_[256]{};
    uint32_t recovered_count_ = 0U;
};

void test_uart_timestamp_math_and_init() {
    const uint64_t t_end = 100000ULL;
    const uint64_t t0 = perabot::hal::EspUartSource::compute_byte_time_us(t_end, 0, 4, 86.8f);
    const uint64_t t3 = perabot::hal::EspUartSource::compute_byte_time_us(t_end, 3, 4, 86.8f);
    assert(t3 == 100000ULL);
    assert(t0 == (100000ULL - static_cast<uint64_t>(3.0f * 86.8f)));

    perabot::hal::EspUartSource uart;
    assert(!uart.init(-1, 19, -1, 115200, 2048, true));
    assert(uart.init(
        perabot::config::pins::lidar_uart_port,
        perabot::config::pins::lidar_uart_rx_gpio,
        perabot::config::pins::lidar_uart_tx_gpio,
        static_cast<int>(perabot::config::pins::lidar_uart_baud),
        2048U,
        true));
    assert(uart.overflow_count() == 0U);
    uart.flush();
}

void test_i2c_bus_and_adc() {
    FakeBus bus;
    assert(bus.init(
        perabot::config::pins::i2c0_port,
        perabot::config::pins::i2c0_sda_gpio,
        perabot::config::pins::i2c0_scl_gpio,
        perabot::config::pins::i2c0_freq_hz,
        perabot::config::timing::i2c_timeout_ms));

    const uint8_t iodira_zero = 0x00U;
    assert(bus.write_reg(perabot::config::pins::mcp23017_addr, 0x00U, &iodira_zero, 1U));
    uint8_t rb = 0xFFU;
    assert(bus.read_reg(perabot::config::pins::mcp23017_addr, 0x00U, &rb, 1U));
    assert(rb == 0x00U);
    assert(bus.recover_bus());
    assert(bus.recovered_count() == 1U);

    perabot::hal::EspAdcChannel adc;
    assert(!adc.init(2, 0, 1));
    assert(adc.init(
        perabot::config::pins::adc1_unit_idx,
        perabot::config::pins::colour_ldr_adc_channel,
        perabot::config::pins::colour_ldr_adc_gpio));
    uint16_t raw = 0U;
    float volts = 0.0f;
    assert(adc.read_raw(raw));
    assert(raw == 2048U);
    assert(adc.read_volts(volts));
    assert(std::fabs(volts - ((2048.0f / 4095.0f) * 3.3f)) < 1e-4f);
}

}  // namespace

int main() {
    test_uart_timestamp_math_and_init();
    test_i2c_bus_and_adc();
    std::printf("PASS: test_hal_3b\n");
    return 0;
}
