#pragma once

#include <cstdint>

namespace perabot::hal {

class pulse_counter {
public:
    virtual ~pulse_counter() = default;
    virtual bool init(int unit_id, int pin_a, int pin_b, uint32_t glitch_filter_ns) = 0;
    virtual int64_t read_accumulated_count() = 0;
    virtual void reset() = 0;
};

class EspPcntCounter final : public pulse_counter {
public:
    EspPcntCounter() = default;
    ~EspPcntCounter() override;

    EspPcntCounter(const EspPcntCounter&) = delete;
    EspPcntCounter& operator=(const EspPcntCounter&) = delete;

    bool init(int unit_id, int pin_a, int pin_b, uint32_t glitch_filter_ns) override;
    int64_t read_accumulated_count() override;
    void reset() override;

    // For deterministic host testing of accumulated count deltas/resets.
    void set_test_count(int64_t count);

private:
    bool initialized_ = false;
    int unit_id_ = -1;
    int64_t accum_count_ = 0;
    void* unit_handle_ = nullptr;
    void* chan_a_handle_ = nullptr;
    void* chan_b_handle_ = nullptr;
};

}  // namespace perabot::hal
