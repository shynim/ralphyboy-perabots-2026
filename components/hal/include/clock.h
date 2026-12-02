#pragma once

#include <cstdint>

namespace perabot::hal {

class Clock {
public:
    virtual ~Clock() = default;
    virtual uint64_t now_us() const = 0;
};

class EspSystemClock final : public Clock {
public:
    uint64_t now_us() const override;
};

class TestClock final : public Clock {
public:
    explicit TestClock(uint64_t initial_us = 0ULL) : now_us_(initial_us) {}

    uint64_t now_us() const override { return now_us_; }
    void set_now_us(uint64_t t_us) { now_us_ = t_us; }
    void advance_us(uint64_t dt_us) { now_us_ += dt_us; }

private:
    uint64_t now_us_ = 0ULL;
};

}  // namespace perabot::hal
