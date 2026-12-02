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

private:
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
