#pragma once

#include <cstdint>

namespace perabot::hal {

class pwm_output {
public:
    virtual ~pwm_output() = default;
    virtual bool init(int channel_or_timer, int gpio, uint32_t freq_hz, uint8_t resolution_bits, bool active_low) = 0;
    virtual bool set_duty(float duty01) = 0;
    virtual void force_low_immediate() = 0;
};

class EspPwmOutput final : public pwm_output {
public:
    EspPwmOutput() = default;
    ~EspPwmOutput() override = default;

    EspPwmOutput(const EspPwmOutput&) = delete;
    EspPwmOutput& operator=(const EspPwmOutput&) = delete;

    bool init(int channel_or_timer, int gpio, uint32_t freq_hz, uint8_t resolution_bits, bool active_low) override;
    bool set_duty(float duty01) override;
    void force_low_immediate() override;

    float last_duty() const { return last_duty_; }
    bool is_forced_low() const { return forced_low_; }

private:
    bool initialized_ = false;
    int channel_ = 0;
    int gpio_ = -1;
    uint8_t res_bits_ = 12U;
    uint32_t freq_hz_ = 0U;
    bool active_low_ = false;
    bool forced_low_ = false;
    float last_duty_ = 0.0f;
};

}  // namespace perabot::hal
