#pragma once

#include <cstddef>
#include <cstdint>

namespace perabot::hal {

struct timestamped_byte {
    uint64_t time_us;
    uint8_t byte;
};

class byte_source {
public:
    virtual ~byte_source() = default;
    virtual bool init(int port_num, int rx_pin, int tx_pin, int baud, size_t rx_buf_bytes, bool isr_safe) = 0;
    virtual size_t read(timestamped_byte* dst, size_t max_items, uint64_t now_us) = 0;
    virtual uint32_t overflow_count() const = 0;
    virtual void flush() = 0;
};

class EspUartSource final : public byte_source {
public:
    EspUartSource() = default;
    ~EspUartSource() override;

    EspUartSource(const EspUartSource&) = delete;
    EspUartSource& operator=(const EspUartSource&) = delete;

    bool init(int port_num, int rx_pin, int tx_pin, int baud, size_t rx_buf_bytes, bool isr_safe) override;
    size_t read(timestamped_byte* dst, size_t max_items, uint64_t now_us) override;
    uint32_t overflow_count() const override { return overflow_count_; }
    void flush() override;

    // Helper exposed for deterministic unit testing of byte timestamp back-calculation.
    static uint64_t compute_byte_time_us(uint64_t now_us, size_t index, size_t total_count, float us_per_byte);

private:
    bool initialized_ = false;
    int port_num_ = -1;
    float us_per_byte_ = 86.8f;
    uint32_t overflow_count_ = 0U;
};

}  // namespace perabot::hal
