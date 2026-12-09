#pragma once

#include <cstdint>

namespace perabot::hal {

struct edge_event {
    uint64_t rise_us;
    uint64_t fall_us;
    bool rising_valid;
    bool falling_valid;
};

class edge_timer {
public:
    virtual ~edge_timer() = default;
    virtual bool init_capture(int group_or_ch, int gpio, bool isr_safe) = 0;
    virtual bool init_edge_irq(int gpio, bool isr_safe) = 0;
    virtual void arm(uint64_t arm_time_us) = 0;
    virtual void disarm() = 0;
    virtual bool poll_last_pulse(uint64_t& rise_us, uint64_t& fall_us, bool& is_high_now) = 0;
    virtual bool poll_fall_time(uint64_t& fall_us) = 0;
};

class EspCaptureTimer final : public edge_timer {
public:
    EspCaptureTimer() = default;
    ~EspCaptureTimer() override;

    EspCaptureTimer(const EspCaptureTimer&) = delete;
    EspCaptureTimer& operator=(const EspCaptureTimer&) = delete;

    bool init_capture(int group_or_ch, int gpio, bool isr_safe) override;
    bool init_edge_irq(int gpio, bool isr_safe) override;
    void arm(uint64_t arm_time_us) override;
    void disarm() override;
    bool poll_last_pulse(uint64_t& rise_us, uint64_t& fall_us, bool& is_high_now) override;
    bool poll_fall_time(uint64_t& fall_us) override;

    // Helpers for deterministic host testing of capture/edge state transitions.
    void inject_test_pulse(uint64_t rise_us, uint64_t fall_us, bool is_high_now);
    void inject_test_fall(uint64_t fall_us);

    // Called from the MCPWM capture ISR (IRAM). ticks = hardware-latched capture timer value,
    // so the pulse width is exact no matter how late the ISR runs; isr_us only dates the pulse.
    void on_hw_edge(bool rising, uint32_t ticks, uint64_t isr_us) noexcept;
    // Called from the GPIO ISR in edge-IRQ mode (QTR): the fall time.
    void on_edge_fall(uint64_t isr_us) noexcept;
    uint32_t resolution_hz() const noexcept { return res_hz_; }
    void set_test_resolution_hz(uint32_t hz) noexcept;  // host tests only

private:
    void set_resolution(uint32_t hz) noexcept;

    uint32_t res_hz_ = 1000000u;
    uint64_t us_per_tick_q32_ = 1ull << 32;  // 1e6 / res_hz in Q32 fixed point: no division in the ISR
    uint32_t max_width_ticks_ = 100000u;     // 100 ms cap, keeps the Q32 product inside 64 bits
    uint32_t rise_ticks_ = 0u;
    bool initialized_ = false;
    bool armed_ = false;
    bool capture_mode_ = true;
    int gpio_ = -1;
    uint64_t arm_time_us_ = 0ULL;
    uint64_t rise_us_ = 0ULL;
    uint64_t fall_us_ = 0ULL;
    bool has_rise_ = false;
    bool has_fall_ = false;
    bool is_high_now_ = false;
    void* cap_chan_handle_ = nullptr;
};

}  // namespace perabot::hal
