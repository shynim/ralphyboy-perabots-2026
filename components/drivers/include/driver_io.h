#pragma once

#include <cstddef>
#include <cstdint>

namespace perabot::drivers {

struct timestamped_byte {
    uint64_t time_us{0ULL};
    uint8_t byte{0u};
};

class byte_source {
public:
    virtual ~byte_source() = default;
    virtual size_t read(timestamped_byte* dst, size_t max_items, uint64_t now_us) noexcept = 0;
    virtual uint32_t overflow_count() const noexcept = 0;
    virtual void flush() noexcept = 0;
};

class register_bus {
public:
    virtual ~register_bus() = default;
    virtual bool write_reg(uint8_t addr, uint8_t reg, const uint8_t* data, size_t len) noexcept = 0;
    virtual bool read_reg(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) noexcept = 0;
    virtual bool recover_bus() noexcept = 0;
};

class pulse_counter {
public:
    virtual ~pulse_counter() = default;
    virtual int64_t read_accumulated_count() noexcept = 0;
    virtual void reset() noexcept = 0;
};

class pwm_output {
public:
    virtual ~pwm_output() = default;
    virtual bool set_duty(float duty01) noexcept = 0;
    virtual void force_low_immediate() noexcept = 0;
};

class edge_timer {
public:
    virtual ~edge_timer() = default;
    virtual void arm(uint64_t arm_time_us) noexcept = 0;
    virtual void disarm() noexcept = 0;
    virtual bool poll_last_pulse(uint64_t& rise_us,
                                 uint64_t& fall_us,
                                 bool& is_high_now) noexcept = 0;
};

}  // namespace perabot::drivers
